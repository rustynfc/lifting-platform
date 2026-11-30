//! Motor task: 28BYJ-48 in half-step mode via ULN2003A.
//!
//! The task owns the pins and the motion state. Commands arrive via `MOTOR_CMD`; a new
//! command interrupts a running move immediately (stop, new target, new homing run).
//! Finished operations are reported as events via `OUTBOX`.

use embassy_futures::select::{select, Either};
use embassy_time::{Duration, Timer};
use esp_hal::gpio::{Level, Output};

use crate::proto::{
    DeviceMessage, DeviceMessage_, Event, Event_, Homed, MoveDone, State, Stopped,
};
use crate::shared::*;

/// Half-step sequence for IN1..IN4.
const SEQ: [[bool; 4]; 8] = [
    [true, false, false, false],
    [true, true, false, false],
    [false, true, false, false],
    [false, true, true, false],
    [false, false, true, false],
    [false, false, true, true],
    [false, false, false, true],
    [true, false, false, true],
];

pub struct Coils {
    pins: [Output<'static>; 4],
    phase: u8,
}

impl Coils {
    pub fn new(pins: [Output<'static>; 4]) -> Self {
        let mut c = Self { pins, phase: 0 };
        c.off();
        c
    }

    fn apply(&mut self) {
        let pattern = SEQ[self.phase as usize];
        for (pin, on) in self.pins.iter_mut().zip(pattern) {
            pin.set_level(if on { Level::High } else { Level::Low });
        }
    }

    fn off(&mut self) {
        for pin in self.pins.iter_mut() {
            pin.set_low();
        }
    }

    /// One half-step; `dir` = +1 (up) or -1 (down).
    fn step(&mut self, dir: i8) {
        let d = (dir * DIR_UP) as i16;
        self.phase = ((self.phase as i16 + d).rem_euclid(8)) as u8;
        self.apply();
    }
}

enum Mode {
    Idle,
    Moving,
    Homing { remaining: u32 },
}

fn emit(kind: Event_::Kind) {
    let msg = DeviceMessage {
        msg: Some(DeviceMessage_::Msg::Event(Event { kind: Some(kind), ..Default::default() })),
        ..Default::default()
    };
    // Never block: if the host is not reading, events are dropped instead of stalling the motor.
    let _ = OUTBOX.try_send(msg);
}

fn period(speed: u32) -> Duration {
    Duration::from_micros(1_000_000 / speed.clamp(SPEED_MIN, SPEED_MAX) as u64)
}

pub async fn run(mut coils: Coils) {
    let mut s = Snapshot::INIT;
    let mut mode = Mode::Idle;

    loop {
        publish(s);

        let cmd = match mode {
            Mode::Idle => Some(MOTOR_CMD.receive().await),
            Mode::Moving | Mode::Homing { .. } => {
                let speed = match mode {
                    Mode::Homing { .. } => s.speed.min(SPEED_HOMING),
                    _ => s.speed,
                };
                match select(Timer::after(period(speed)), MOTOR_CMD.receive()).await {
                    Either::First(()) => None,
                    Either::Second(cmd) => Some(cmd),
                }
            }
        };

        match cmd {
            // ------------------------------------------------------ a step is due
            None => {
                // homing: one step down, count the remaining steps
                let mut homing_done = false;
                if let Mode::Homing { remaining } = &mut mode {
                    coils.step(-1);
                    *remaining = remaining.saturating_sub(1);
                    homing_done = *remaining == 0;
                }
                if homing_done {
                    s.pos_steps = 0;
                    s.target_steps = 0;
                    s.state = State::Idle;
                    mode = Mode::Idle;
                    if !s.hold {
                        coils.off();
                    }
                    emit(Event_::Kind::Homed(Homed::default()));
                }
                // move: one step towards the target
                if matches!(mode, Mode::Moving) {
                    let dir: i8 = if s.target_steps > s.pos_steps { 1 } else { -1 };
                    coils.step(dir);
                    s.pos_steps += dir as i32;
                    if s.pos_steps == s.target_steps {
                        s.state = State::Idle;
                        mode = Mode::Idle;
                        if !s.hold {
                            coils.off();
                        }
                        emit(Event_::Kind::MoveDone(MoveDone {
                            position_um: steps_to_um(s.pos_steps),
                            ..Default::default()
                        }));
                    }
                }
            }

            // ------------------------------------------------------ new command
            Some(MotorCmd::Home) => {
                let steps = um_to_steps(MAX_POSITION_UM + HOMING_EXTRA_UM) as u32;
                coils.apply();
                s.state = State::Homing;
                mode = Mode::Homing { remaining: steps };
            }
            Some(MotorCmd::MoveTo(target)) => {
                if s.state == State::Idle || s.state == State::Moving {
                    s.target_steps = target.clamp(0, um_to_steps(MAX_POSITION_UM));
                    if s.target_steps == s.pos_steps {
                        s.state = State::Idle;
                        mode = Mode::Idle;
                        emit(Event_::Kind::MoveDone(MoveDone {
                            position_um: steps_to_um(s.pos_steps),
                            ..Default::default()
                        }));
                    } else {
                        coils.apply();
                        s.state = State::Moving;
                        mode = Mode::Moving;
                    }
                }
            }
            Some(MotorCmd::Stop) => {
                let was_active = !matches!(mode, Mode::Idle);
                if matches!(mode, Mode::Homing { .. }) {
                    s.state = State::Unhomed; // homing aborted: position unknown
                } else if s.state == State::Moving {
                    s.state = State::Idle;
                }
                s.target_steps = s.pos_steps;
                mode = Mode::Idle;
                if !s.hold {
                    coils.off();
                }
                if was_active {
                    emit(Event_::Kind::Stopped(Stopped {
                        position_um: steps_to_um(s.pos_steps),
                        homed: s.state != State::Unhomed,
                        ..Default::default()
                    }));
                }
            }
            Some(MotorCmd::SetHold(on)) => {
                s.hold = on;
                if on {
                    coils.apply();
                } else if matches!(mode, Mode::Idle) {
                    coils.off();
                }
            }
            Some(MotorCmd::SetSpeed(v)) => {
                s.speed = v.clamp(SPEED_MIN, SPEED_MAX);
            }
        }
    }
}
