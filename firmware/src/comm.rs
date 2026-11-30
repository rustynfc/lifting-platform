//! USB communication: receive frames, validate requests and pass them to the motor task,
//! send responses and events.

use embedded_io_async::{Read, Write};

use crate::framing::{self, FrameReader, FRAME_MAX, PAYLOAD_MAX};
use crate::proto::{
    self, DeviceMessage, DeviceMessage_, ErrorCode, Info, Request, Request_, Response, Response_, State,
    Status,
};
use crate::shared::*;

fn status_msg(s: Snapshot) -> Status {
    Status {
        state: s.state,
        position_um: steps_to_um(s.pos_steps),
        target_um: steps_to_um(s.target_steps),
        hold: s.hold,
        speed_steps_per_s: s.speed,
        ..Default::default()
    }
}

fn info_msg() -> Info {
    let v = |s: &str| s.parse::<u32>().unwrap_or(0);
    Info {
        protocol_version: PROTOCOL_VERSION,
        fw_major: v(env!("CARGO_PKG_VERSION_MAJOR")),
        fw_minor: v(env!("CARGO_PKG_VERSION_MINOR")),
        fw_patch: v(env!("CARGO_PKG_VERSION_PATCH")),
        max_position_um: MAX_POSITION_UM,
        steps_per_m: steps_per_m(),
        ..Default::default()
    }
}

fn response(seq: u32, error: ErrorCode, payload: Option<Response_::Payload>) -> DeviceMessage {
    DeviceMessage {
        msg: Some(DeviceMessage_::Msg::Response(Response { seq, error, payload, ..Default::default() })),
        ..Default::default()
    }
}

/// Validates a request, forwards a motor command if needed and builds the response.
async fn handle(req: Request) -> DeviceMessage {
    use Request_::Cmd;

    let seq = req.seq;
    let s = snapshot();

    let (error, cmd) = match req.cmd {
        None => (ErrorCode::BadRequest, None),
        Some(Cmd::GetInfo(_)) => {
            return response(seq, ErrorCode::Ok, Some(Response_::Payload::Info(info_msg())));
        }
        Some(Cmd::GetStatus(_)) => (ErrorCode::Ok, None),
        Some(Cmd::Home(_)) => (ErrorCode::Ok, Some(MotorCmd::Home)),
        Some(Cmd::Stop(_)) => (ErrorCode::Ok, Some(MotorCmd::Stop)),
        Some(Cmd::SetHold(h)) => (ErrorCode::Ok, Some(MotorCmd::SetHold(h.enabled))),
        Some(Cmd::SetSpeed(v)) => {
            if (SPEED_MIN..=SPEED_MAX).contains(&v.steps_per_s) {
                (ErrorCode::Ok, Some(MotorCmd::SetSpeed(v.steps_per_s)))
            } else {
                (ErrorCode::InvalidParam, None)
            }
        }
        Some(Cmd::MoveTo(m)) => {
            if s.state == State::Unhomed {
                (ErrorCode::NotHomed, None)
            } else if s.state == State::Homing {
                (ErrorCode::Busy, None)
            } else if !(0..=MAX_POSITION_UM).contains(&m.position_um) {
                (ErrorCode::OutOfRange, None)
            } else {
                (ErrorCode::Ok, Some(MotorCmd::MoveTo(um_to_steps(m.position_um))))
            }
        }
    };

    if let Some(c) = cmd {
        MOTOR_CMD.send(c).await;
        // Give the motor task a chance to pick up the command so that the
        // status sent along already shows the new state.
        embassy_futures::yield_now().await;
        embassy_futures::yield_now().await;
    }
    response(seq, error, Some(Response_::Payload::Status(status_msg(snapshot()))))
}

/// Receive task: bytes -> frame -> request -> response into the OUTBOX.
pub async fn rx_task(mut rx: impl Read) {
    let mut reader = FrameReader::new();
    let mut chunk = [0u8; 64];
    let mut payload = [0u8; PAYLOAD_MAX + 4];

    loop {
        let n = match rx.read(&mut chunk).await {
            Ok(n) => n,
            Err(_) => continue,
        };
        for &b in &chunk[..n] {
            let Some(frame) = reader.push(b) else { continue };
            // Broken frames (COBS/CRC/protobuf) are dropped; the host retries after a timeout.
            let Some(len) = framing::decode(frame, &mut payload) else { continue };
            let Some(req) = proto::decode_request(&payload[..len]) else { continue };
            let msg = handle(req).await;
            OUTBOX.send(msg).await;
        }
    }
}

/// Transmit task: OUTBOX -> frame -> USB.
pub async fn tx_task(mut tx: impl Write) {
    let mut frame = [0u8; FRAME_MAX];
    loop {
        let msg = OUTBOX.receive().await;
        let Some(n) = proto::encode_frame(&msg, &mut frame) else { continue };
        if tx.write_all(&frame[..n]).await.is_ok() {
            let _ = tx.flush().await;
        }
    }
}
