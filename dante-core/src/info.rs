//! Information sent by multicast: device details, levels, clock state.

use crate::device::{BOARD_NAME, Device, MANUFACTURER, MODEL_NAME};
use crate::wire::{Writer, put_str};
use crate::{RX_CHANNELS, SAMPLE_RATE, TX_CHANNELS};

pub const INFO_GROUP: [u8; 4] = [224, 0, 0, 231];
pub const INFO_PORT: u16 = 8702;
pub const HEARTBEAT_GROUP: [u8; 4] = [224, 0, 0, 233];
pub const HEARTBEAT_PORT: u16 = 8708;

/// Clock state shown by Dante Controller.
#[derive(Clone, Copy)]
pub struct ClockState {
    pub freq_offset_ppb: i32,
    pub master: [u8; 8],
    pub locked: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Request {
    BoardInfo,
    ProductInfo,
    ClockStats,
    NetworkInfo,
    Unknown77,
}

pub fn parse_request(p: &[u8]) -> Option<Request> {
    let op = p.get(24..32)?;
    if op[0] != 0x07 || op[2] != 0 || op[4..7] != [0, 0, 0] {
        return None;
    }
    Some(match (op[3], op[7]) {
        (0x61, 0) => Request::BoardInfo,
        (0xc1, 0) => Request::ProductInfo,
        (0x21, _) => Request::ClockStats,
        (0x13, _) => Request::NetworkInfo,
        (0x77, _) => Request::Unknown77,
        _ => return None,
    })
}

fn begin<'a>(dev: &Device, seq: u16, start: u16, opcode: [u8; 8], out: &'a mut [u8]) -> Writer<'a> {
    let mut w = Writer::new(out);
    w.u16s(&[start, 0, seq, 0]);
    w.bytes(&dev.id.device_id);
    w.bytes(b"Audinate"); // devices with another vendor string are not listed
    w.bytes(&opcode);
    w
}

fn finish(mut w: Writer) -> Option<usize> {
    let len = w.pos() as u16;
    w.patch_u16s(2, &[len]);
    w.finish()
}

fn info(dev: &Device, seq: u16, op: u16, content: &[u8], out: &mut [u8]) -> Option<usize> {
    let [h, l] = op.to_be_bytes();
    let mut w = begin(dev, seq, 0xffff, [0x07, 0x2a, h, l, 0, 0, 0, 0], out);
    w.bytes(content);
    finish(w)
}

/// Reply to a request, sent to [`INFO_GROUP`].
pub fn reply(dev: &Device, req: Request, clock: Option<ClockState>, seq: u16, out: &mut [u8]) -> Option<usize> {
    match req {
        Request::BoardInfo => {
            let mut c = [0u8; 200];
            c[0..4].copy_from_slice(&[4, 1, 0, 6]); // firmware version
            c[0x23] = 2;
            c[4..8].copy_from_slice(&[4, 1, 0, 3]); // hardware version
            c[0x27] = 1;
            c[0x28] = 1; // boot version
            c[0x16] = 0x10; // has a manufacturer name
            c[0xbb] = 0x1f; // if 0, controllers ask once per second
            put_str(&mut c, 12, 8, BOARD_NAME);
            put_str(&mut c, 0x38, 16, BOARD_NAME);
            info(dev, seq, 0x0060, &c, out)
        }
        Request::ProductInfo => {
            let mut c = [0u8; 336];
            put_str(&mut c, 0, 8, MANUFACTURER);
            put_str(&mut c, 8, 8, BOARD_NAME);
            put_str(&mut c, 0x2c, 16, MANUFACTURER);
            put_str(&mut c, 0xac, 16, MODEL_NAME);
            let v = |s: &str| s.parse().unwrap_or(0);
            c[0x1c] = v(env!("CARGO_PKG_VERSION_MAJOR"));
            c[0x1d] = v(env!("CARGO_PKG_VERSION_MINOR"));
            c[0x1f] = v(env!("CARGO_PKG_VERSION_PATCH"));
            info(dev, seq, 0x00c0, &c, out)
        }
        Request::ClockStats => {
            let clk = clock?;
            let mut c = [0u8; 112];
            // 1 in the first word: PLL not locked
            c[..8].copy_from_slice(&[0, if clk.locked { 3 } else { 1 }, 0, 3, 0, 0, 0, 0x9f]);
            c[8..12].copy_from_slice(&clk.freq_offset_ppb.to_be_bytes());
            c[12..18].copy_from_slice(&dev.id.mac);
            c[20..28].copy_from_slice(&clk.master);
            c[28..36].copy_from_slice(&clk.master);
            info(dev, seq, 0x0020, &c, out)
        }
        Request::NetworkInfo => {
            let mut c = [0u8; 66];
            let mut w = Writer::new(&mut c);
            w.u16s(&[1, 0, 0, 100, 1]); // 100 Mbit/s
            w.bytes(&dev.id.mac);
            w.bytes(&dev.id.ip);
            w.bytes(&dev.id.netmask);
            w.bytes(&dev.id.gateway);
            w.bytes(&dev.id.gateway); // DNS server
            w.bytes(&[0, 0x18, 0, 0x30]);
            w.finish()?;
            info(dev, seq, 0x0011, &c[..64], out)
        }
        Request::Unknown77 => info(dev, seq, 0x0078, &[0, 0, 0, 3, 0, 0, 0, 0], out),
    }
}

/// Receive channels in `mask` changed (name or subscription).
pub fn channels_changed(dev: &Device, mask: u8, seq: u16, out: &mut [u8]) -> Option<usize> {
    info(dev, seq, 0x0102, &[0, 1, mask], out)
}

/// Once per second, to [`HEARTBEAT_GROUP`]. Peaks are `audio::peak_code`s.
pub fn heartbeat(
    dev: &mut Device,
    clock: Option<ClockState>,
    tx_peaks: [u8; TX_CHANNELS],
    rx_peaks: [u8; RX_CHANNELS],
    seq: u16,
    out: &mut [u8],
) -> Option<usize> {
    let mut w = begin(dev, seq, 0xfffe, [0, 8, 0, 1, 0x10, 0, 0, 0], out);
    if let Some(clk) = clock {
        w.u16s(&[16, 0x8001, 4, 4, seq, 0]);
        w.u32(clk.freq_offset_ppb as u32);

        let n = (TX_CHANNELS + RX_CHANNELS) as u16;
        w.u16s(&[24 + n, 0x8002, 4, 12 + n, seq, 0]);
        w.u16s(&[TX_CHANNELS as u16, 0, RX_CHANNELS as u16, 0, 24, 0]);
        w.bytes(&tx_peaks);
        w.bytes(&rx_peaks);
        w.align(4);

        let n = dev.rx_flows.len() as u16;
        w.u16s(&[24 + 4 * n, 0x8003, 4, 12 + 4 * n, seq, 0, n, 0, 24, 0]);
        w.u32(SAMPLE_RATE);
        for f in &mut dev.rx_flows {
            w.u32(f.as_mut().map_or(0, |f| core::mem::take(&mut f.peak_latency)));
        }
    }
    finish(w)
}
