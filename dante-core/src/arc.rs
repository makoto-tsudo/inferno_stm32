//! ARC (port 4440): what Dante Controller uses to list and rename channels,
//! and to route audio.

use crate::device::{
    Device, MAX_RX_FLOWS, MAX_TX_FLOWS, BOARD_NAME, factory_channel_name,
};
use crate::req_resp::{CODE_ERROR, CODE_MORE, CODE_OK, HEADER_LEN, Packet, begin_reply, finish};
use crate::wire::{Writer, be16, cstr};
use crate::{BITS_PER_SAMPLE, PCM_TYPE, RX_CHANNELS, SAMPLE_RATE, TX_CHANNELS};

#[derive(Default, Debug)]
pub struct Outcome {
    /// Length of the reply; None for no reply.
    pub reply: Option<usize>,
    /// Transmit channel names changed: advertise them again.
    pub tx_renamed: bool,
    /// Settings changed: save them.
    pub save: bool,
}

/// Values repeated for every channel. Returns the offset.
fn channels_descriptor(w: &mut Writer) -> u16 {
    let at = w.pos() as u16;
    let bits = BITS_PER_SAMPLE as u16;
    w.u32(SAMPLE_RATE);
    w.u16s(&[0x0101, bits, 0x400, bits, bits, PCM_TYPE as u16]);
    at
}

/// A list reply: count of slots, count of items, a table of `item_len` bytes
/// per slot, and data the table points to.
fn list(
    req: &Packet,
    out: &mut [u8],
    slots: usize,
    item_len: usize,
    total: usize,
    prepare: impl FnOnce(&mut Writer) -> u16,
    mut item: impl FnMut(usize, u16, &mut Writer, usize) -> bool,
) -> Option<usize> {
    let start = be16(req.content(), 2).unwrap_or(0) as usize;
    let mut w = begin_reply(out, req);
    if start == 0 {
        return finish(w, CODE_ERROR);
    }
    w.u8(slots as u8);
    w.u8(0);
    let table = w.pos();
    w.zeros(slots * item_len);
    let shared = prepare(&mut w);
    let (mut n, mut more) = (0, false);
    for i in start - 1..total {
        if n == slots {
            more = true;
            break;
        }
        if item(i, shared, &mut w, table + n * item_len) {
            n += 1;
        }
    }
    w.patch(HEADER_LEN + 1, &[n as u8]);
    finish(w, if more { CODE_MORE } else { CODE_OK })
}

/// Fixed-size items of a request (count in the second byte).
fn items<'a>(req: &Packet<'a>, len: usize) -> impl Iterator<Item = &'a [u8]> + use<'a> {
    let c = req.content();
    let n = c.get(1).copied().unwrap_or(0) as usize;
    c.get(2..).unwrap_or(&[]).chunks_exact(len).take(n)
}

pub fn handle(dev: &mut Device, req: &Packet, out: &mut [u8]) -> Outcome {
    let mut r = Outcome::default();
    if req.opcode2 != 0 {
        return r;
    }
    let c = req.content();
    // Offsets count from the start of the packet and never point to the header.
    let text = |at: u16| if (at as usize) < HEADER_LEN { None } else { cstr(req.packet, at as usize) };
    let empty = |out: &mut [u8], code| finish(begin_reply(out, req), code);
    r.reply = match req.opcode1 {
        // Channel and flow counts
        0x1000 => {
            let mut w = begin_reply(out, req);
            w.u8(0);
            w.u8(1 << 4); // supports renaming of transmit channels
            w.u16s(&[
                TX_CHANNELS as u16,
                RX_CHANNELS as u16,
                4,
                TX_CHANNELS as u16, // channels per flow
                8,
                MAX_TX_FLOWS as u16,
                MAX_RX_FLOWS as u16,
                (TX_CHANNELS + RX_CHANNELS) as u16,
                1,
                1,
            ]);
            w.zeros(12);
            finish(w, CODE_OK)
        }
        // Device name
        0x1002 => {
            let mut w = begin_reply(out, req);
            w.cstr(&dev.id.friendly_host);
            finish(w, CODE_OK)
        }
        // Device names
        0x1003 => {
            let mut w = begin_reply(out, req);
            let at = w.pos();
            w.zeros(38);
            let friendly = w.cstr(&dev.id.friendly_host);
            let factory = w.cstr(&dev.id.factory_host);
            let board = w.cstr(BOARD_NAME);
            let revision = w.cstr(":705");
            w.patch_u16s(at + 6, &[board, revision, 0, friendly, factory, friendly]);
            w.patch_u16s(at + 30, &[0x2729, 0, 0x1102, 0]);
            finish(w, CODE_OK)
        }
        // Receive channels and their subscriptions
        0x3000 => list(req, out, RX_CHANNELS, 20, RX_CHANNELS, channels_descriptor, |ch, shared, w, at| {
            let (tx_name, tx_host) = match dev.subscription_names(ch) {
                Some((n, h)) => (w.cstr(n), w.cstr(h)),
                None => (0, 0),
            };
            let name = w.cstr(&dev.rx_names[ch]);
            let status = dev.subscription_status(ch).map_or(0, |s| s as u32);
            w.patch_u16s(at, &[ch as u16 + 1, 6, shared, tx_name, tx_host, name]);
            w.patch(at + 12, &status.to_be_bytes());
            true
        }),
        // Transmit channels
        0x2000 => list(req, out, TX_CHANNELS, 8, TX_CHANNELS, channels_descriptor, |ch, shared, w, at| {
            let name = w.cstr(&factory_channel_name(ch));
            w.patch_u16s(at, &[ch as u16 + 1, 7, shared, name]);
            true
        }),
        // Names given to transmit channels by the user
        0x2010 => list(
            req,
            out,
            TX_CHANNELS,
            6,
            TX_CHANNELS,
            |w| {
                w.u32(0);
                0
            },
            |ch, _, w, at| {
                let name = w.cstr(&dev.tx_names[ch]);
                w.patch_u16s(at, &[ch as u16 + 1, ch as u16 + 1, name]);
                true
            },
        ),
        // Rename transmit channels
        0x2013 => {
            for i in items(req, 6) {
                let (id, at) = (be16(i, 2).unwrap_or(0), be16(i, 4).unwrap_or(0));
                if let (1.., Some(name)) = (id, text(at)) {
                    r.tx_renamed |= dev.rename_tx(id as usize - 1, name);
                }
            }
            r.save = r.tx_renamed;
            let mut w = begin_reply(out, req);
            if r.tx_renamed {
                w.u16(0);
            }
            finish(w, if r.tx_renamed { CODE_OK } else { CODE_ERROR })
        }
        // Rename receive channels
        0x3001 => {
            for i in items(req, 4) {
                let (id, at) = (be16(i, 0).unwrap_or(0), be16(i, 2).unwrap_or(0));
                if let (1.., Some(name)) = (id, text(at))
                    && dev.rename_rx(id as usize - 1, name)
                {
                    dev.changed |= 1 << (id - 1);
                    r.save = true;
                }
            }
            empty(out, if r.save { CODE_OK } else { CODE_ERROR })
        }
        // Transmit flows
        0x2200 => list(req, out, MAX_TX_FLOWS, 2, MAX_TX_FLOWS, |_| 0, |i, _, w, at| {
            let Some(f) = &dev.tx_flows[i] else { return false };
            let mut local = heapless::String::<8>::new();
            let _ = core::fmt::write(&mut local, format_args!("{}_0", i + 1));
            let local = w.cstr(&local);
            let host = w.cstr(&f.host);
            let flow = w.cstr(&f.flow_name);
            w.align(4);
            let socket = w.pos() as u16;
            w.u16s(&[0x8002, f.dst.port]);
            w.bytes(&f.dst.ip);
            let names = w.pos() as u16;
            w.u16s(&[0xa00, 1, host, flow, 0x10, local]);
            w.zeros(8);
            let main = w.pos() as u16;
            w.u16s(&[i as u16 + 1, 0x11]);
            w.u32(SAMPLE_RATE);
            w.u16s(&[0, BITS_PER_SAMPLE as u16, 1, f.channels.len() as u16, socket]);
            for ch in &f.channels {
                w.u16(ch.map_or(0, |c| c as u16 + 1));
            }
            w.u16(names);
            w.patch_u16s(at, &[main]);
            true
        }),
        0x2320 => empty(out, 0x30),
        // Receive flows
        0x3200 => list(req, out, MAX_RX_FLOWS, 2, MAX_RX_FLOWS, |_| 0, |i, _, w, at| {
            let Some(f) = &dev.rx_flows[i] else { return false };
            w.align(4);
            let socket = w.pos() as u16;
            w.u16s(&[0x8002, f.rx_port]);
            w.bytes(&dev.id.ip);
            let latency = w.pos() as u16;
            w.u16s(&[9, 1, 0x800, 0]);
            w.u32((f.latency_samples as u64 * 1_000_000_000 / SAMPLE_RATE as u64) as u32);
            w.u32(0);
            let masks = w.pos() as u16;
            for slot in 0..f.tx_ids.len() {
                let bits = (0..RX_CHANNELS).filter(|ch| f.map[*ch] == Some(slot as u8));
                w.u16(bits.fold(0, |m, ch| m | 1 << ch));
            }
            w.align(4);
            let main = w.pos() as u16;
            w.u16s(&[i as u16 + 1, 1]);
            w.u32(SAMPLE_RATE);
            w.u16s(&[0, BITS_PER_SAMPLE as u16, 1, f.tx_ids.len() as u16, 1, socket]);
            for slot in 0..f.tx_ids.len() as u16 {
                w.u16(masks + 2 * slot);
            }
            w.u16(latency);
            w.patch_u16s(at, &[main]);
            true
        }),
        // Meaning unknown; Inferno found that zeros satisfy Dante Controller.
        0x1100 | 0x1102 => {
            let mut w = begin_reply(out, req);
            w.zeros(if req.opcode1 == 0x1100 { 110 } else { 94 });
            finish(w, CODE_OK)
        }
        // Without this, Dante Controller shows "clock domain mismatch".
        0x3300 => {
            let mut w = begin_reply(out, req);
            w.bytes(&[0x38, 0x00, 0x38, 0xfd, 0x38, 0xfe, 0x38, 0xff]);
            finish(w, CODE_OK)
        }
        // Subscribe, or unsubscribe if the names are missing
        0x3010 => {
            for i in items(req, 6) {
                let id = be16(i, 0).unwrap_or(0) as usize;
                let (ch_at, host_at) = (be16(i, 2).unwrap_or(0), be16(i, 4).unwrap_or(0));
                if id == 0 || id > RX_CHANNELS {
                    continue;
                }
                if ch_at == 0 || host_at == 0 {
                    dev.unsubscribe(id - 1);
                    r.save = true;
                } else if let (Some(ch), Some(host)) = (text(ch_at), text(host_at)) {
                    r.save |= dev.subscribe(id - 1, ch, host);
                }
            }
            empty(out, CODE_OK)
        }
        // Unsubscribe (used by network-audio-controller)
        0x3014 => match be16(c, 4) {
            Some(id @ 1..) if id as usize <= RX_CHANNELS => {
                dev.unsubscribe(id as usize - 1);
                r.save = true;
                empty(out, CODE_OK)
            }
            _ => empty(out, CODE_ERROR),
        },
        _ => None,
    };
    r
}

