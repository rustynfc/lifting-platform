//! Framing layer: COBS + CRC-32, no heap.
//!
//! frame = COBS(payload || crc32_le(payload)) || 0x00
//!
//! COBS removes all zero bytes, so 0x00 only appears as the frame delimiter. After
//! disturbances (interrupted transfer, garbage) the receiver resynchronises at the next
//! zero byte. The CRC detects corrupted frames.

use crc::{Crc, CRC_32_ISO_HDLC};

/// Maximum length of the protobuf payload (the largest message is much smaller).
pub const PAYLOAD_MAX: usize = 96;
/// Maximum length of an encoded frame including the delimiter.
pub const FRAME_MAX: usize = PAYLOAD_MAX + 4 + (PAYLOAD_MAX + 4) / 254 + 2 + 1;

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// COBS encoding. `dst` must hold at least `src.len() + src.len() / 254 + 1` bytes.
pub fn cobs_encode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    if dst.len() < src.len() + src.len() / 254 + 1 {
        return None;
    }
    let mut code_idx = 0usize;
    let mut write = 1usize;
    let mut code: u8 = 1;
    for &b in src {
        if b == 0 {
            dst[code_idx] = code;
            code = 1;
            code_idx = write;
            write += 1;
        } else {
            dst[write] = b;
            write += 1;
            code += 1;
            if code == 0xFF {
                dst[code_idx] = code;
                code = 1;
                code_idx = write;
                write += 1;
            }
        }
    }
    dst[code_idx] = code;
    Some(write)
}

/// COBS decoding (input without the trailing 0x00).
pub fn cobs_decode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    let mut read = 0usize;
    let mut write = 0usize;
    while read < src.len() {
        let code = src[read];
        if code == 0 {
            return None;
        }
        read += 1;
        for _ in 1..code {
            if read >= src.len() || write >= dst.len() {
                return None;
            }
            let b = src[read];
            if b == 0 {
                return None;
            }
            dst[write] = b;
            write += 1;
            read += 1;
        }
        if code != 0xFF && read < src.len() {
            if write >= dst.len() {
                return None;
            }
            dst[write] = 0;
            write += 1;
        }
    }
    Some(write)
}

/// Payload -> complete frame in `out`. Returns the frame length.
pub fn encode(payload: &[u8], out: &mut [u8; FRAME_MAX]) -> Option<usize> {
    if payload.len() > PAYLOAD_MAX {
        return None;
    }
    let mut raw = [0u8; PAYLOAD_MAX + 4];
    raw[..payload.len()].copy_from_slice(payload);
    let crc = CRC32.checksum(payload).to_le_bytes();
    raw[payload.len()..payload.len() + 4].copy_from_slice(&crc);
    let n = cobs_encode(&raw[..payload.len() + 4], &mut out[..FRAME_MAX - 1])?;
    out[n] = 0;
    Some(n + 1)
}

/// Frame (without 0x00) -> payload in `buf`. Checks the CRC. Returns the payload length.
pub fn decode(frame: &[u8], buf: &mut [u8; PAYLOAD_MAX + 4]) -> Option<usize> {
    let n = cobs_decode(frame, buf)?;
    if n < 4 {
        return None;
    }
    let (payload, crc) = buf[..n].split_at(n - 4);
    let expected = u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]);
    if CRC32.checksum(payload) != expected {
        return None;
    }
    Some(n - 4)
}

/// Collects incoming bytes and yields complete frames (without the delimiter).
pub struct FrameReader {
    buf: [u8; FRAME_MAX],
    len: usize,
    overflow: bool,
}

impl FrameReader {
    pub const fn new() -> Self {
        Self { buf: [0; FRAME_MAX], len: 0, overflow: false }
    }

    /// Process one byte. At the end of a frame (0x00) the frame content is returned.
    /// Frames that are too long are discarded up to the next 0x00.
    pub fn push(&mut self, byte: u8) -> Option<&[u8]> {
        if byte == 0 {
            let ok = !self.overflow && self.len > 0;
            let n = self.len;
            self.len = 0;
            self.overflow = false;
            return if ok { Some(&self.buf[..n]) } else { None };
        }
        if self.len < self.buf.len() {
            self.buf[self.len] = byte;
            self.len += 1;
        } else {
            self.overflow = true;
        }
        None
    }
}
