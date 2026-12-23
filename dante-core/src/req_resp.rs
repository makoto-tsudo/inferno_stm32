//! Header shared by the ARC, CMC and flow control protocols.

use crate::wire::{Writer, be16};

pub const HEADER_LEN: usize = 10;
pub const CODE_OK: u16 = 1;
/// "More items follow, ask for the next page".
pub const CODE_MORE: u16 = 0x8112;
pub const CODE_ERROR: u16 = 0xFFFF;

/// A received packet. Offsets inside the protocols count from the start of
/// the packet, so `packet` keeps the header.
#[derive(Clone, Copy)]
pub struct Packet<'a> {
    pub packet: &'a [u8],
    pub start_code: u16,
    pub seqnum: u16,
    pub opcode1: u16,
    pub opcode2: u16,
}

impl<'a> Packet<'a> {
    pub fn parse(packet: &'a [u8]) -> Option<Self> {
        if packet.len() < HEADER_LEN {
            return None;
        }
        Some(Self {
            packet,
            start_code: be16(packet, 0)?,
            seqnum: be16(packet, 4)?,
            opcode1: be16(packet, 6)?,
            opcode2: be16(packet, 8)?,
        })
    }
    pub fn content(&self) -> &'a [u8] {
        &self.packet[HEADER_LEN..]
    }
}

/// Start a packet. Call [`finish`] when the content is written.
pub fn begin(out: &mut [u8], start_code: u16, seqnum: u16, opcode1: u16) -> Writer<'_> {
    let mut w = Writer::new(out);
    w.u16s(&[start_code, 0, seqnum, opcode1, 0]);
    w
}

pub fn begin_reply<'a>(out: &'a mut [u8], req: &Packet) -> Writer<'a> {
    begin(out, req.start_code, req.seqnum, req.opcode1)
}

/// Fill in length and code. Returns the packet length.
pub fn finish(mut w: Writer, opcode2: u16) -> Option<usize> {
    let len = w.pos() as u16;
    w.patch_u16s(2, &[len]);
    w.patch_u16s(8, &[opcode2]);
    w.finish()
}
