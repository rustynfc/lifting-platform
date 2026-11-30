//! Types generated from lifting_platform.proto (micropb, no heap) and frame encoding.
//!
//! micropb maps `package liftingplatform` to the module `liftingplatform_`, oneofs to
//! `<Message>_::<Oneof>` and proto enums to open newtypes (`State(i32)` with
//! constants such as `State::Idle`).

#[allow(clippy::all, non_snake_case, non_camel_case_types, non_upper_case_globals, dead_code, unused_imports)]
mod generated {
    include!(concat!(env!("OUT_DIR"), "/lifting_platform.rs"));
}

pub use generated::liftingplatform_::*;

use micropb::{MessageDecode, MessageEncode, PbEncoder};

use crate::framing::{self, FRAME_MAX, PAYLOAD_MAX};

/// Decodes the payload of a frame (already COBS-decoded and CRC-checked).
pub fn decode_request(payload: &[u8]) -> Option<Request> {
    let mut req = Request::default();
    req.decode_from_bytes(payload).ok()?;
    Some(req)
}

/// Encodes a message as a complete frame (CRC, COBS and trailing 0x00).
/// Returns the frame length in `out`.
pub fn encode_frame(msg: &DeviceMessage, out: &mut [u8; FRAME_MAX]) -> Option<usize> {
    let mut enc = PbEncoder::new(heapless::Vec::<u8, PAYLOAD_MAX>::new());
    msg.encode(&mut enc).ok()?;
    let payload = enc.into_writer();
    framing::encode(&payload, out)
}
