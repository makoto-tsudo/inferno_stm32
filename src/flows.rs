//! Audio over the network. One task and socket per flow.

use core::cell::RefCell;
use core::future::pending;
use core::sync::atomic::Ordering;

use dante_core::audio::{self as media, HEADER_LEN, MAX_PAYLOAD};
use dante_core::device::{Addr, Device, MAX_RX_FLOWS, MAX_TX_FLOWS};
use dante_core::SAMPLE_RATE;
use defmt::unwrap;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_net::{Buf, Stack};
use embassy_net::udp::{UdpMetadata, UdpSocket};
use embassy_net::wire::{IpAddr, Ipv4Addr, SocketAddr};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};

use crate::{audio, now_ms};

/// Sent by a receiver to keep the flow alive.
const KEEPALIVE: [u8; 2] = [0x13, 0x37];
const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(250);

/// Tells a receive task the port its flow uses.
pub static RX_PORT: [Signal<CriticalSectionRawMutex, u16>; MAX_RX_FLOWS] = [const { Signal::new() }; MAX_RX_FLOWS];

/// Sockets used by the tasks here.
pub const SOCKETS: usize = MAX_TX_FLOWS + MAX_RX_FLOWS;

pub fn endpoint(a: Addr) -> SocketAddr {
    SocketAddr::from((Ipv4Addr::from(a.ip), a.port))
}

pub fn addr(e: SocketAddr) -> Addr {
    let IpAddr::V4(ip) = e.addr;
    Addr { ip: ip.octets(), port: e.port }
}

/// The next packet of a flow, or how long to wait for it.
fn next_packet(dev: &RefCell<Device>, slot: usize, buf: &mut [u8]) -> Result<(usize, Addr), Duration> {
    const IDLE: Duration = Duration::from_millis(5);
    let mut dev = dev.borrow_mut();
    let flow = dev.tx_flows[slot].as_mut().ok_or(IDLE)?;
    let now = audio::media_now().ok_or(IDLE)?;
    let fpp = flow.fpp as u64;
    // Start on a multiple of the packet size, also after a clock step and
    // after a pause in which too much piled up.
    let ts = match flow.next_ts {
        Some(ts) if ts <= now + 2 * fpp && ts + 1024 > now => ts,
        _ => now - now % fpp,
    };
    if now < ts + fpp {
        flow.next_ts = Some(ts);
        // One sample more than needed, rather than one too few.
        return Err(Duration::from_micros((ts + fpp - now + 1) * 1_000_000 / SAMPLE_RATE as u64));
    }
    flow.next_ts = Some(ts + fpp);
    let bytes = flow.bytes_per_sample as usize;
    let stride = bytes * flow.channels.len();
    let len = HEADER_LEN + stride * fpp as usize;
    let buf = &mut buf[..len]; // checked when the flow was added
    buf.fill(0);
    media::write_header(buf, ts);
    audio::capture(ts, fpp as usize, |i, frame| {
        let out = &mut buf[HEADER_LEN + i * stride..][..stride];
        for (out, ch) in out.chunks_exact_mut(bytes).zip(&flow.channels) {
            if let Some(ch) = ch {
                media::sample_to_bytes(frame[*ch as usize], out);
            }
        }
    });
    Ok((len, flow.dst))
}

#[embassy_executor::task(pool_size = MAX_TX_FLOWS)]
pub async fn tx_task(stack: Stack<'static>, dev: &'static RefCell<Device>, slot: usize) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    unwrap!(socket.bind(14_300 + slot as u16, 0));
    let mut packet = [0; MAX_PAYLOAD];
    loop {
        let wait = match next_packet(dev, slot, &mut packet) {
            Ok((len, dst)) => {
                let _ = socket.send_slice(&packet[..len], endpoint(dst)).await;
                Duration::from_ticks(0)
            }
            Err(wait) => wait,
        };
        // Poll the socket even when there is no time to wait.
        if let Either::First(Ok((_, from))) = select(socket.recv(), Timer::after(wait)).await {
            dev.borrow_mut().tx_keepalive(addr(from.remote_addr), now_ms());
        }
    }
}

fn on_audio(dev: &RefCell<Device>, slot: usize, port: u16, from: Addr, packet: &[u8]) -> bool {
    let mut dev = dev.borrow_mut();
    let Some(flow) = dev.rx_flows[slot].as_ref().filter(|f| f.rx_port == port && f.server.ip == from.ip) else {
        return false;
    };
    let Some((ts, data)) = media::parse(packet) else { return true };
    let Some(now) = audio::media_now() else {
        // Not synchronised yet, so it can not be played. But the flow works:
        // without this it would be requested again and again.
        dev.on_media(slot, 0, now_ms());
        return true;
    };
    let now = now as u32;
    let bytes = flow.bits as usize / 8;
    let stride = bytes * flow.tx_ids.len();
    let played = audio::play(ts.wrapping_add(flow.latency_samples), now, data.len() / stride, &flow.map, |i, slot| {
        media::sample_from_bytes(&data[i * stride + slot * bytes..][..bytes])
    });
    if !played {
        audio::MISSED.fetch_add(1, Ordering::Relaxed);
    }
    dev.on_media(slot, now.wrapping_sub(ts) as i32, now_ms());
    true
}

/// The next packet. Waits for ever while the socket is not bound.
async fn receive(socket: &UdpSocket<'_>) -> (Buf, UdpMetadata) {
    match socket.recv().await {
        Ok(r) => r,
        Err(_) => pending().await,
    }
}

#[embassy_executor::task(pool_size = MAX_RX_FLOWS)]
pub async fn rx_task(stack: Stack<'static>, dev: &'static RefCell<Device>, slot: usize) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    let mut port = 0;
    let mut peer: Option<Addr> = None;
    let mut next_keepalive = Instant::now();
    loop {
        match select3(RX_PORT[slot].wait(), receive(&socket), Timer::at(next_keepalive)).await {
            Either3::First(new) => {
                socket.close();
                port = new;
                peer = None;
                if let Err(e) = socket.bind(port, 0) {
                    defmt::error!("receive port {}: {}", port, e);
                }
            }
            Either3::Second((packet, from)) => {
                let from = addr(from.remote_addr);
                if on_audio(dev, slot, port, from, &packet) {
                    peer = Some(from);
                }
            }
            Either3::Third(()) => {
                next_keepalive = Instant::now() + KEEPALIVE_INTERVAL;
                let active = dev.borrow().rx_flows[slot].as_ref().is_some_and(|f| f.rx_port == port);
                if let (Some(peer), true) = (peer, active) {
                    // Not worth waiting for: audio is more urgent.
                    let send = socket.send_slice(&KEEPALIVE, endpoint(peer));
                    let _ = select(send, Timer::after_millis(1)).await;
                }
            }
        }
    }
}
