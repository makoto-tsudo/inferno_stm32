//! Format of the settings kept in flash: channel names and subscriptions.
//!
//! Records are appended to a sector, so an erase is rare. The newest valid
//! record (highest sequence number) counts.

use crate::device::{Device, Name};
use crate::wire::{Writer, be16, be32};
use crate::{RX_CHANNELS, TX_CHANNELS};

pub const RECORD_LEN: usize = 512;
const MAGIC: u32 = 0x494E_4637;
const VERSION: u16 = 1;
const HEADER: usize = 16; // magic, crc, sequence, version, body length

fn crc32(b: &[u8]) -> u32 {
    let mut c = !0u32;
    for x in b {
        c ^= *x as u32;
        for _ in 0..8 {
            c = (c >> 1) ^ (0xEDB8_8320 & (c & 1).wrapping_neg());
        }
    }
    !c
}

pub fn encode(dev: &Device, seq: u32) -> [u8; RECORD_LEN] {
    let mut out = [0xFF; RECORD_LEN];
    let mut w = Writer::new(&mut out);
    w.u32(MAGIC);
    w.u32(0);
    w.u32(seq);
    w.u16s(&[VERSION, 0]);
    let mut name = |s: &str| {
        w.u8(s.len() as u8);
        w.bytes(s.as_bytes());
    };
    for n in dev.tx_names.iter().chain(&dev.rx_names) {
        name(n);
    }
    for ch in 0..RX_CHANNELS {
        let (c, h) = dev.subscription_names(ch).unwrap_or(("", ""));
        name(c);
        name(h);
    }
    // 8 names of at most 31 characters always fit.
    let len = w.finish().unwrap_or(HEADER);
    out[14..16].copy_from_slice(&((len - HEADER) as u16).to_be_bytes());
    let crc = crc32(&out[8..len]);
    out[4..8].copy_from_slice(&crc.to_be_bytes());
    out
}

/// Sequence number of a valid record.
pub fn check(rec: &[u8]) -> Option<u32> {
    if be32(rec, 0)? != MAGIC || be16(rec, 12)? != VERSION {
        return None;
    }
    let len = HEADER + be16(rec, 14)? as usize;
    (crc32(rec.get(8..len)?) == be32(rec, 4)?).then_some(be32(rec, 8)?)
}

pub fn is_blank(rec: &[u8]) -> bool {
    rec.iter().all(|b| *b == 0xFF)
}

/// Load a record accepted by [`check`].
pub fn apply(dev: &mut Device, rec: &[u8]) -> Option<()> {
    let mut at = HEADER;
    let mut next = || -> Option<Name> {
        let n = *rec.get(at)? as usize;
        let s = core::str::from_utf8(rec.get(at + 1..at + 1 + n)?).ok()?;
        at += 1 + n;
        Name::try_from(s).ok()
    };
    let mut names: [Name; TX_CHANNELS + RX_CHANNELS] = Default::default();
    for n in &mut names {
        *n = next()?;
    }
    let mut subs: [(Name, Name); RX_CHANNELS] = Default::default();
    for s in &mut subs {
        *s = (next()?, next()?);
    }
    let (tx, rx) = names.split_at(TX_CHANNELS);
    dev.tx_names.clone_from_slice(tx);
    dev.rx_names.clone_from_slice(rx);
    for (ch, (c, h)) in subs.iter().enumerate() {
        if !c.is_empty() && !h.is_empty() {
            dev.subscribe(ch, c, h);
        }
    }
    Some(())
}
