//! Flow control (port 4455): receivers request audio from transmitters.

use heapless::Vec;

use crate::SAMPLE_RATE;
use crate::device::{Addr, Device, FlowError, FlowHandle, MAX_FLOW_SLOTS, Status};
use crate::req_resp::{CODE_OK, HEADER_LEN, Packet, begin, begin_reply, finish};
use crate::wire::{be16, be32, cstr};

const REQUEST: u16 = 0x0100;
const STOP: u16 = 0x0101;
const UPDATE: u16 = 0x0102;
/// Start code; also the version we advertise as "dbcp1".
pub const VERSION: u16 = 0x1102;

const ERR_NOT_FOUND: u16 = 0x0103;
const ERR_SAMPLE_RATE: u16 = 0x0301;
const ERR_BAD_REQUEST: u16 = 0x0302; // a guess, as in Inferno
const ERR_TOO_MANY_FLOWS: u16 = 0x0315;

fn channels(c: &[u8], at: usize, n: usize) -> Option<Vec<Option<u8>, MAX_FLOW_SLOTS>> {
    let mut v = Vec::new();
    for i in 0..n {
        let id = be16(c, at + 2 * i)?;
        // 255 is not a channel we have: refused later.
        v.push(id.checked_sub(1).map(|x| x.min(255) as u8)).ok()?;
    }
    Some(v)
}

enum Reply {
    Handle(FlowHandle),
    Code(u16),
}

fn request(dev: &mut Device, p: &Packet, now: u32) -> Option<Reply> {
    let c = p.content();
    let host = cstr(p.packet, be16(c, 0)? as usize)?;
    let rate = be32(c, 2)?;
    let bits = be32(c, 6)?;
    let n = be16(c, 12)? as usize;
    let socket = be16(c, 14)? as usize;
    let Some(chans) = channels(c, 16, n) else {
        return Some(Reply::Code(ERR_BAD_REQUEST));
    };
    let at = 16 + 2 * n + 6;
    let fpp = be16(c, at)?;
    let flow_name = cstr(p.packet, be16(c, at + 2)? as usize)?;
    let port = be16(p.packet, socket + 2)?;
    let ip = be32(p.packet, socket + 4)?.to_be_bytes();
    if rate != SAMPLE_RATE {
        return Some(Reply::Code(ERR_SAMPLE_RATE));
    }
    Some(match dev.add_tx_flow(host, flow_name, Addr { ip, port }, chans, fpp, bits, now) {
        Ok(h) => Reply::Handle(h),
        Err(FlowError::TooManyFlows) => Reply::Code(ERR_TOO_MANY_FLOWS),
        Err(FlowError::BadRequest) => Reply::Code(ERR_BAD_REQUEST),
    })
}

/// Serve a request. Returns the reply length, None for no reply.
pub fn handle(dev: &mut Device, req: &Packet, now: u32, out: &mut [u8]) -> Option<usize> {
    if req.opcode2 != 0 {
        return None;
    }
    let c = req.content();
    let reply = match req.opcode1 {
        REQUEST => request(dev, req, now)?,
        STOP => Reply::Code(if dev.remove_tx_flow(c.get(..6)?) { CODE_OK } else { ERR_NOT_FOUND }),
        UPDATE => {
            let chans = channels(c, 8, be16(c, 6)? as usize);
            Reply::Code(match chans.map(|v| dev.update_tx_flow(&c[..6], v, now)) {
                Some(Some(true)) => CODE_OK,
                Some(None) => ERR_NOT_FOUND,
                _ => ERR_BAD_REQUEST,
            })
        }
        _ => return None,
    };
    let mut w = begin_reply(out, req);
    match reply {
        Reply::Handle(h) => {
            w.bytes(&h);
            finish(w, CODE_OK)
        }
        Reply::Code(code) => finish(w, code),
    }
}

/// Request `dev.rx_flows[slot]` from its transmitter.
pub fn build_request(dev: &Device, slot: usize, seqnum: u16, out: &mut [u8]) -> Option<usize> {
    let f = dev.rx_flows[slot].as_ref()?;
    let n = f.tx_ids.len();
    let strings = HEADER_LEN + 0x26 + 2 * n;
    let host_len = dev.id.friendly_host.len() + 1;
    let mut flow_name = heapless::String::<8>::new();
    core::fmt::write(&mut flow_name, format_args!("{}_0", slot + 1)).ok()?;
    let socket = (strings + host_len + flow_name.len() + 1).next_multiple_of(8);

    let mut w = begin(out, VERSION, seqnum, REQUEST);
    w.u16(strings as u16);
    w.u32(SAMPLE_RATE);
    w.u32(f.bits as u32);
    w.u16s(&[1, n as u16, socket as u16]);
    w.u16s(&f.tx_ids);
    w.u16s(&[0x1c + 2 * n as u16, 0x0a00, 0x0002, f.fpp, (strings + host_len) as u16]);
    w.zeros(12);
    debug_assert_eq!(w.pos(), strings);
    w.cstr(&dev.id.friendly_host);
    w.cstr(&flow_name);
    w.align(8);
    w.u16s(&[0x0802, f.rx_port]);
    w.bytes(&dev.id.ip);
    finish(w, 0)
}

pub fn build_stop(handle: &FlowHandle, seqnum: u16, out: &mut [u8]) -> Option<usize> {
    let mut w = begin(out, VERSION, seqnum, STOP);
    w.bytes(handle);
    finish(w, 0)
}

/// Reply to a flow request. None: not the reply we are waiting for.
pub fn parse_request_reply(packet: &[u8], seqnum: u16) -> Option<Result<FlowHandle, Status>> {
    let p = Packet::parse(packet)?;
    if p.opcode1 != REQUEST || p.seqnum != seqnum {
        return None;
    }
    Some(match (p.opcode2, p.content().first_chunk::<6>()) {
        (CODE_OK, Some(h)) => Ok(*h),
        (ERR_TOO_MANY_FLOWS, _) => Err(Status::TooManyTxFlows),
        _ => Err(Status::TxFail),
    })
}
