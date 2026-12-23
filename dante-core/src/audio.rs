//! Media packets and the media clock.
//!
//! A packet is a 9-byte header (a type byte, PTP seconds, and samples inside
//! that second) followed by interleaved big-endian samples.

use crate::SAMPLE_RATE;

pub const HEADER_LEN: usize = 9;
/// Largest UDP payload without fragmentation.
pub const MAX_PAYLOAD: usize = 1472;

/// Media clock in samples since the PTP epoch.
pub fn ns_to_samples(ns: u64) -> u64 {
    let (s, r) = (ns / 1_000_000_000, ns % 1_000_000_000);
    s * SAMPLE_RATE as u64 + r * SAMPLE_RATE as u64 / 1_000_000_000
}

pub fn write_header(out: &mut [u8], ts: u64) {
    out[0] = 2;
    out[1..5].copy_from_slice(&((ts / SAMPLE_RATE as u64) as u32).to_be_bytes());
    out[5..9].copy_from_slice(&((ts % SAMPLE_RATE as u64) as u32).to_be_bytes());
}

/// Timestamp in samples (wrapping), and the audio bytes.
pub fn parse(packet: &[u8]) -> Option<(u32, &[u8])> {
    let secs = crate::wire::be32(packet, 1)?;
    let sub = crate::wire::be32(packet, 5)?;
    Some((secs.wrapping_mul(SAMPLE_RATE).wrapping_add(sub), &packet[HEADER_LEN..]))
}

/// Big-endian sample of 2, 3 or 4 bytes to a left-aligned 32-bit one.
#[inline(always)]
pub fn sample_from_bytes(b: &[u8]) -> i32 {
    let mut v = 0u32;
    for (i, x) in b.iter().take(4).enumerate() {
        v |= (*x as u32) << (24 - 8 * i);
    }
    v as i32
}

/// The reverse. 24 and 32 bits are bit-exact copies of the I2S data (Inferno
/// adds dither here); 16 bits are rounded.
#[inline(always)]
pub fn sample_to_bytes(s: i32, out: &mut [u8]) {
    let s = if out.len() == 2 { s.saturating_add(0x8000) } else { s };
    let b = s.to_be_bytes();
    let n = out.len();
    out.copy_from_slice(&b[..n]);
}

/// Where a received block goes in a circular buffer of `len` frames.
///
/// `ahead` = time (in samples) until the first frame is due. Returns how many
/// leading frames are too late, or None if the packet is entirely late or
/// further ahead than the buffer reaches. `guard`: frames next to the
/// playback position that must not be touched any more.
pub fn accept_window(ahead: i32, frames: usize, len: usize, guard: usize) -> Option<usize> {
    let (frames, len, guard) = (frames as i32, len as i32, guard as i32);
    if ahead > len - guard - frames {
        return None;
    }
    let skip = guard.saturating_sub(ahead).max(0);
    (skip < frames).then_some(skip as usize)
}

/// Peak level as sent in the heartbeat: 0.5 dB steps below full scale.
pub fn peak_code(peak: u32) -> u8 {
    if peak == 0 {
        return 255;
    }
    let db2 = -40.0 * libm::log10f(peak as f32 / i32::MAX as f32);
    libm::roundf(db2).clamp(0.0, 255.0) as u8
}
