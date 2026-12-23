//! CMC (port 8800): tells controllers who we are.

use crate::INFO_REQUEST_PORT;
use crate::device::Device;
use crate::req_resp::{CODE_OK, Packet, begin_reply, finish};

const REQUEST_DEVICE_ADVERTISEMENT: u16 = 0x1001;

/// Returns the reply length, None for no reply.
pub fn handle(dev: &Device, req: &Packet, out: &mut [u8]) -> Option<usize> {
    if req.opcode2 != 0 || req.opcode1 != REQUEST_DEVICE_ADVERTISEMENT {
        return None;
    }
    let mut w = begin_reply(out, req);
    w.u16(0); // process id
    w.bytes(&dev.id.device_id);
    w.u16s(&[1, 0]);
    w.bytes(&dev.id.ip);
    w.u16s(&[INFO_REQUEST_PORT, 0]);
    finish(w, CODE_OK)
}
