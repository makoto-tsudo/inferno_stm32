//! Control protocols: requests from Dante Controller and other devices,
//! mDNS, and requesting the flows we subscribe to.

use core::cell::RefCell;

use dante_core::device::{Action, Device, FlowHandle, Name, Status};
use dante_core::info::{self, HEARTBEAT_GROUP, HEARTBEAT_PORT, INFO_GROUP, INFO_PORT};
use dante_core::req_resp::Packet;
use dante_core::{
    ARC_PORT, CMC_PORT, FLOW_CONTROL_PORT, INFO_REQUEST_PORT, MDNS_PORT, TX_CHANNELS, arc, cmc, flow_ctl, mdns,
};
use defmt::{info, unwrap, warn};
use embassy_futures::join::join3;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpAddress, IpEndpoint, Stack};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Ticker, Timer, with_timeout};

use crate::{audio, flows, now_ms, ptp, storage};

const MAX_PACKET: usize = 1472;

/// Local receive channels to resolve.
static QUERIES: Channel<CriticalSectionRawMutex, usize, 2> = Channel::new();
/// Transmit channels that were renamed, with the old name.
static RENAMED: Channel<CriticalSectionRawMutex, (usize, Name), TX_CHANNELS> = Channel::new();

fn group(ip: [u8; 4], port: u16) -> IpEndpoint {
    IpEndpoint::new(IpAddress::v4(ip[0], ip[1], ip[2], ip[3]), port)
}

/// Answer requests on `port`, one after the other.
async fn serve(stack: Stack<'static>, port: u16, mut handle: impl FnMut(&Packet, &mut [u8]) -> Option<usize>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 8];
    let mut rx_buf = [0; 2048];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0; 2048];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    unwrap!(socket.bind(port));
    let mut out = [0; MAX_PACKET];
    loop {
        let (reply, to) = socket
            .recv_from_with(|data, meta| (Packet::parse(data).and_then(|p| handle(&p, &mut out)), meta.endpoint))
            .await;
        if let Some(n) = reply {
            let _ = socket.send_to(&out[..n], to).await;
        }
    }
}

fn handle_arc(dev: &RefCell<Device>, req: &Packet, out: &mut [u8]) -> Option<usize> {
    let mut dev = dev.borrow_mut();
    let before = dev.tx_names.clone();
    let r = arc::handle(&mut dev, req, out);
    for (ch, old) in before.into_iter().enumerate() {
        if old != dev.tx_names[ch] {
            let _ = RENAMED.try_send((ch, old));
        }
    }
    if r.save {
        storage::SAVE.signal(());
    }
    r.reply
}

#[embassy_executor::task]
pub async fn servers_task(stack: Stack<'static>, dev: &'static RefCell<Device>) {
    join3(
        serve(stack, ARC_PORT, |req, out| handle_arc(dev, req, out)),
        serve(stack, CMC_PORT, |req, out| cmc::handle(&dev.borrow(), req, out)),
        serve(stack, FLOW_CONTROL_PORT, |req, out| flow_ctl::handle(&mut dev.borrow_mut(), req, now_ms(), out)),
    )
    .await;
}

/// Device information, change notices and the heartbeat.
#[embassy_executor::task]
pub async fn info_task(stack: Stack<'static>, dev: &'static RefCell<Device>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 8];
    let mut rx_buf = [0; 1024];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0; 1024];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    unwrap!(socket.bind(INFO_REQUEST_PORT));
    let mut request = [0; 256];
    let mut out = [0; 512];
    let mut tick = Ticker::every(Duration::from_millis(100));
    let (mut seq, mut ticks) = (0u16, 0u32);
    loop {
        let mut to = group(INFO_GROUP, INFO_PORT);
        let len = match select(socket.recv_from(&mut request), tick.next()).await {
            Either::First(Ok((n, _))) => {
                info::parse_request(&request[..n]).and_then(|r| info::reply(&dev.borrow(), r, ptp::state(), seq, &mut out))
            }
            Either::First(Err(_)) => None, // too long
            Either::Second(()) => {
                ticks = ticks.wrapping_add(1);
                let mut dev = dev.borrow_mut();
                if ticks.is_multiple_of(10) {
                    to = group(HEARTBEAT_GROUP, HEARTBEAT_PORT);
                    let (tx, rx) = audio::take_peaks();
                    info::heartbeat(&mut dev, ptp::state(), tx, rx, seq, &mut out)
                } else {
                    match core::mem::take(&mut dev.changed) {
                        0 => None,
                        mask => info::channels_changed(&dev, mask, seq, &mut out),
                    }
                }
            }
        };
        if let Some(n) = len {
            seq = seq.wrapping_add(1);
            let _ = socket.send_to(&out[..n], to).await;
        }
    }
}

#[embassy_executor::task]
pub async fn mdns_task(stack: Stack<'static>, dev: &'static RefCell<Device>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 16];
    let mut rx_buf = [0; 8192];
    let mut tx_meta = [PacketMetadata::EMPTY; 8];
    let mut tx_buf = [0; 4096];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    socket.set_hop_limit(Some(255));
    unwrap!(socket.bind(MDNS_PORT));
    let everyone = group(mdns::GROUP, MDNS_PORT);
    let mut packet = [0; MAX_PACKET];
    let mut out = [0; 1024];
    let mut announce_left = 3u8;
    let mut announce_at = Instant::now();
    const ALL: u16 = (1 << mdns::SERVICES) - 1;

    loop {
        // Which services to advertise, with which ID, and to whom
        let (mask, id, to) =
            match select4(socket.recv_from(&mut packet), QUERIES.receive(), RENAMED.receive(), Timer::at(announce_at))
                .await
            {
                Either4::First(Ok((n, meta))) => {
                    let from = flows::addr(meta.endpoint);
                    let mut dev = dev.borrow_mut();
                    match mdns::parse_query(&dev, &packet[..n]) {
                        // Plain DNS clients use another port and want their ID back.
                        Some(q) if from.port != MDNS_PORT => (q.services, q.id, meta.endpoint),
                        Some(q) if q.unicast => (q.services, 0, meta.endpoint),
                        Some(q) => (q.services, 0, everyone),
                        None => {
                            mdns::handle_response(&mut dev, &packet[..n], from.ip, now_ms());
                            continue;
                        }
                    }
                }
                Either4::First(Err(_)) => continue, // too long
                Either4::Second(ch) => {
                    let n = mdns::build_query(&dev.borrow(), ch, &mut out);
                    if let Some(n) = n {
                        let _ = socket.send_to(&out[..n], everyone).await;
                    }
                    continue;
                }
                Either4::Third((ch, old)) => {
                    let n = mdns::build_goodbye(&dev.borrow(), ch, &old, &mut out);
                    if let Some(n) = n {
                        let _ = socket.send_to(&out[..n], everyone).await;
                    }
                    let service = mdns::Service::Friendly(ch);
                    let bit = mdns::services().position(|s| s == service).unwrap_or(0);
                    (1 << bit, 0, everyone)
                }
                Either4::Fourth(()) => {
                    announce_left = announce_left.saturating_sub(1);
                    announce_at =
                        if announce_left > 0 { Instant::now() + Duration::from_secs(1) } else { Instant::MAX };
                    (ALL, 0, everyone)
                }
            };
        for (_, s) in mdns::services().enumerate().filter(|(i, _)| mask >> i & 1 == 1) {
            let n = mdns::build_response(&dev.borrow(), s, id, &mut out);
            if let Some(n) = n {
                let _ = socket.send_to(&out[..n], to).await;
            }
        }
    }
}

/// Send a flow request and wait for the answer.
async fn request(
    socket: &mut UdpSocket<'_>,
    dev: &RefCell<Device>,
    slot: usize,
    seq: u16,
) -> Result<FlowHandle, Status> {
    let mut buf = [0; 256];
    let to = {
        let dev = dev.borrow();
        let flow = dev.rx_flows[slot].as_ref().ok_or(Status::TxFail)?;
        (flow.server, flow_ctl::build_request(&dev, slot, seq, &mut buf).ok_or(Status::TxFail)?)
    };
    let (server, n) = to;
    let exchange = async {
        let _ = socket.send_to(&buf[..n], flows::endpoint(server)).await;
        let mut reply = [0; 256];
        loop {
            if let Ok((n, meta)) = socket.recv_from(&mut reply).await
                && flows::addr(meta.endpoint).ip == server.ip
                && let Some(r) = flow_ctl::parse_request_reply(&reply[..n], seq)
            {
                return r;
            }
        }
    };
    with_timeout(Duration::from_secs(3), exchange).await.unwrap_or(Err(Status::TxFail))
}

/// Carries out what [`Device::poll`] decides.
#[embassy_executor::task]
pub async fn subscriber_task(stack: Stack<'static>, dev: &'static RefCell<Device>) -> ! {
    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buf = [0; 512];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0; 1024];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    unwrap!(socket.bind(14_310));
    let (mut seq, mut flow_count) = (0u16, 0u16);
    loop {
        let action = {
            let mut dev = dev.borrow_mut();
            dev.expire_tx_flows(now_ms());
            dev.poll(now_ms())
        };
        seq = seq.wrapping_add(1);
        match action {
            None => Timer::after_millis(50).await,
            Some(Action::Query(ch)) => QUERIES.send(ch).await,
            Some(Action::Request(slot)) => {
                // A new port for each flow, so that packets of an old one
                // are not taken for the new one.
                flow_count = (flow_count + 1) % 1024;
                let port = 14_336 + flow_count;
                if let Some(f) = dev.borrow_mut().rx_flows[slot].as_mut() {
                    f.rx_port = port;
                }
                flows::RX_PORT[slot].signal(port);
                let r = request(&mut socket, dev, slot, seq).await;
                match &r {
                    Ok(_) => info!("receiving flow {} on port {}", slot + 1, port),
                    Err(s) => warn!("flow request failed: status {:#x}", *s as u32),
                }
                dev.borrow_mut().on_flow_reply(slot, r, now_ms());
            }
            Some(Action::Stop { server, handle }) => {
                info!("stopping a flow");
                let mut buf = [0; 32];
                if let Some(n) = flow_ctl::build_stop(&handle, seq, &mut buf) {
                    // If it gets lost, the flow ends without our keepalives.
                    let send = socket.send_to(&buf[..n], flows::endpoint(server));
                    let _ = with_timeout(Duration::from_millis(100), send).await;
                }
            }
        }
    }
}
