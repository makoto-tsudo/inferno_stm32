use dante_core::device::*;
use dante_core::req_resp::{CODE_ERROR, CODE_OK, Packet};
use dante_core::wire::{be16, be32, cstr};
use dante_core::*;

const IP: [u8; 4] = [192, 168, 1, 50];
const PEER: Addr = Addr { ip: [192, 168, 1, 9], port: 5000 };

fn device() -> Device {
    named("inferno-h7")
}

fn named(host: &str) -> Device {
    Device::new(Identity {
        friendly_host: Name::try_from(host).unwrap(),
        factory_host: Name::try_from(host).unwrap(),
        mac: [2, 0, 0, 1, 2, 3],
        device_id: [2, 0, 0, 1, 2, 3, 0, 0],
        ip: IP,
        netmask: [255, 255, 255, 0],
        gateway: [192, 168, 1, 1],
    })
}

fn request(op: u16, content: &[u8]) -> Vec<u8> {
    let mut p = Vec::new();
    for v in [0x27ff, 10 + content.len() as u16, 0x1234, op, 0] {
        p.extend(v.to_be_bytes());
    }
    p.extend(content);
    p
}

fn arc(dev: &mut Device, op: u16, content: &[u8]) -> (Vec<u8>, arc::Outcome) {
    let req = request(op, content);
    let mut out = [0; 1400];
    let r = arc::handle(dev, &Packet::parse(&req).unwrap(), &mut out);
    let n = r.reply.expect("reply");
    assert_eq!(be16(&out, 2).unwrap() as usize, n);
    assert_eq!(be16(&out, 4), Some(0x1234));
    assert_eq!(be16(&out, 6), Some(op));
    (out[..n].to_vec(), r)
}

fn subscribe_request(ch: u16, channel: &str, host: &str) -> Vec<u8> {
    let (a, b) = (18u16, 18 + channel.len() as u16 + 1);
    let mut c = vec![0, 1];
    for v in [ch, a, b] {
        c.extend(v.to_be_bytes());
    }
    c.extend(channel.bytes().chain([0]).chain(host.bytes()).chain([0]));
    c
}

const FIRST_PAGE: &[u8] = &[0, 1, 0, 1, 0, 0];

#[test]
fn arc_lists_channels() {
    let mut dev = device();
    let (r, _) = arc(&mut dev, 0x3000, FIRST_PAGE);
    assert_eq!(be16(&r, 8), Some(CODE_OK));
    assert_eq!(&r[10..12], &[2, 2]);
    // second receive channel, not subscribed
    let item = 12 + 20;
    assert_eq!(be16(&r, item), Some(2));
    let common = be16(&r, item + 4).unwrap() as usize;
    assert_eq!(be32(&r, common), Some(48000));
    assert_eq!(be16(&r, item + 6), Some(0));
    assert_eq!(cstr(&r, be16(&r, item + 10).unwrap() as usize), Some("RX 2"));

    let (r, _) = arc(&mut dev, 0x2000, FIRST_PAGE);
    assert_eq!(cstr(&r, be16(&r, 12 + 8 + 6).unwrap() as usize), Some("02"));
    let (r, _) = arc(&mut dev, 0x2010, FIRST_PAGE);
    assert_eq!(cstr(&r, be16(&r, 12 + 4).unwrap() as usize), Some("TX 1"));
}

#[test]
fn arc_device_names_and_counts() {
    let mut dev = device();
    let (r, _) = arc(&mut dev, 0x1003, &[]);
    let at = |i: usize| cstr(&r, be16(&r, 10 + 2 * i).unwrap() as usize).unwrap();
    assert_eq!((at(3), at(4), at(6), at(7)), ("Inferno-STM32", ":705", "inferno-h7", "inferno-h7"));
    let (r, _) = arc(&mut dev, 0x1000, &[]);
    assert_eq!((be16(&r, 12), be16(&r, 14)), (Some(2), Some(2)));
    assert_eq!(r.len(), 10 + 34);
}

#[test]
fn arc_subscribes_and_unsubscribes() {
    let mut dev = device();
    let (_, o) = arc(&mut dev, 0x3010, &subscribe_request(2, "Mic", "stage"));
    assert!(o.save);
    assert_eq!(dev.subscription_names(1), Some(("Mic", "stage")));
    assert_eq!(dev.changed, 2);
    let (r, _) = arc(&mut dev, 0x3000, FIRST_PAGE);
    let item = 12 + 20;
    assert_eq!(cstr(&r, be16(&r, item + 6).unwrap() as usize), Some("Mic"));
    assert_eq!(cstr(&r, be16(&r, item + 8).unwrap() as usize), Some("stage"));
    assert_eq!(be32(&r, item + 12), Some(1));
    arc(&mut dev, 0x3010, &[0, 1, 0, 2, 0, 0, 0, 0]);
    assert_eq!(dev.subscription_names(1), None);
}

#[test]
fn arc_renames() {
    let mut dev = device();
    let rename = |id: u8, name: &str| {
        let mut c = vec![0, 1, 0, 0, 0, id, 0, 18];
        c.extend(name.bytes().chain([0]));
        c
    };
    assert!(arc(&mut dev, 0x2013, &rename(1, "Main L")).1.tx_renamed);
    assert_eq!(dev.tx_names[0], "Main L");
    // taken by the other channel, reserved, unusable, no such channel
    for (id, name) in [(2, "main l"), (2, "01"), (2, "a@b"), (9, "x")] {
        let (r, o) = arc(&mut dev, 0x2013, &rename(id, name));
        assert!(!o.tx_renamed && be16(&r, 8) == Some(CODE_ERROR), "{name}");
    }
    let (_, o) = arc(&mut dev, 0x3001, &[0, 1, 0, 1, 0, 16, b'A', 0]);
    assert!(o.save);
    assert_eq!(dev.rx_names[0], "A");
}

/// Transmitter and receiver side of this crate talking to each other.
#[test]
fn whole_routing_between_two_devices() {
    let mut tx = named("sender");
    tx.id.ip = PEER.ip;
    let mut rx = device();
    rx.subscribe(0, "tx 1", "SENDER");
    rx.subscribe(1, "02", "sender");
    let mut buf = [0; 1400];
    let mut now = 100;
    for ch in 0..2 {
        assert_eq!(rx.poll(now), Some(Action::Query(ch)));
        let n = mdns::build_query(&rx, ch, &mut buf).unwrap();
        let asked = mdns::parse_query(&tx, &buf[..n]).unwrap();
        assert!(!asked.unicast);
        let hits: Vec<_> =
            mdns::services().enumerate().filter(|(i, _)| asked.services >> i & 1 == 1).map(|x| x.1).collect();
        assert_eq!(hits, [[mdns::Service::Friendly(0)], [mdns::Service::Factory(1)]][ch]);
        let n = mdns::build_response(&tx, hits[0], 0, &mut buf).unwrap();
        mdns::handle_response(&mut rx, &buf[..n], [1, 1, 1, 1], now);
    }
    // Both channels in one flow
    assert_eq!(rx.poll(now), Some(Action::Request(0)));
    assert_eq!(rx.poll(now), None);
    rx.rx_flows[0].as_mut().unwrap().rx_port = 14336;
    let f = rx.rx_flows[0].as_ref().unwrap();
    assert_eq!((f.server.ip, f.server.port, f.fpp, f.latency_samples), (PEER.ip, 4455, 32, 480));
    assert_eq!(f.map, [Some(0), Some(1)]);

    let n = flow_ctl::build_request(&rx, 0, 7, &mut buf).unwrap();
    let req = buf[..n].to_vec();
    let n = flow_ctl::handle(&mut tx, &Packet::parse(&req).unwrap(), now, &mut buf).unwrap();
    let t = tx.tx_flows[0].as_ref().unwrap();
    assert_eq!(t.dst, Addr { ip: IP, port: 14336 });
    assert_eq!((t.host.as_str(), t.flow_name.as_str()), ("inferno-h7", "1_0"));
    assert_eq!((&t.channels[..], t.fpp, t.bytes_per_sample), (&[Some(0), Some(1)][..], 32, 3));
    assert!(flow_ctl::parse_request_reply(&buf[..n], 8).is_none());
    let handle = flow_ctl::parse_request_reply(&buf[..n], 7).unwrap();
    rx.on_flow_reply(0, handle, now);
    assert_eq!(rx.subscription_status(0), Some(Status::InProgress));
    rx.on_media(0, 50, now);
    assert_eq!(rx.subscription_status(1), Some(Status::ReceivingUnicast));
    // Both sides list the flow
    assert_eq!(arc(&mut rx, 0x3200, FIRST_PAGE).0[11], 1);
    assert_eq!(arc(&mut tx, 0x2200, FIRST_PAGE).0[11], 1);

    // Dropping one channel keeps the flow, dropping both stops it
    rx.unsubscribe(0);
    assert_eq!(rx.poll(now), None);
    rx.unsubscribe(1);
    let Some(Action::Stop { handle, .. }) = rx.poll(now) else { panic!() };
    let n = flow_ctl::build_stop(&handle, 9, &mut buf).unwrap();
    let req = buf[..n].to_vec();
    let p = Packet::parse(&req).unwrap();
    flow_ctl::handle(&mut tx, &p, now, &mut buf).unwrap();
    assert_eq!(be16(&buf, 8), Some(CODE_OK));
    assert!(tx.tx_flows[0].is_none());
    now += 1;
    flow_ctl::handle(&mut tx, &p, now, &mut buf).unwrap();
    assert_eq!(be16(&buf, 8), Some(0x0103));
}

const INFO: ChannelInfo = ChannelInfo {
    id: 1,
    channels_per_flow: 8,
    bits: 24,
    sample_rate: Some(48000),
    fpp_max: 64,
    latency_ns: 1_000_000,
};

#[test]
fn silent_flow_is_requested_again() {
    let mut d = device();
    d.subscribe(0, "a", "b");
    d.on_answer(0, Some(PEER), None, 0);
    d.on_answer(0, None, Some(INFO), 0);
    // SRV and TXT may come separately; no other channel is being resolved
    assert_eq!(d.poll(0), Some(Action::Request(0)));
    d.on_flow_reply(0, Ok([1; 6]), 0);
    d.on_media(0, 0, 10);
    assert_eq!(d.poll(5_000), None, "still starting");
    assert_eq!(d.poll(6_100), Some(Action::Stop { server: PEER, handle: [1; 6] }));
    assert_eq!(d.subscription_status(0), Some(Status::Unresolved));
    assert_eq!(d.poll(6_100), Some(Action::Query(0)));
}

/// The millisecond clock wraps after 49.7 days, and comparisons reach half of
/// that. A lost flow has to be noticed however long it was running.
#[test]
fn silent_flow_is_noticed_after_weeks() {
    const DAY: u64 = 86_400_000;
    for days in [1, 25, 49, 50, 75] {
        let mut d = device();
        d.subscribe(0, "a", "b");
        d.on_answer(0, Some(PEER), Some(INFO), 0);
        assert_eq!(d.poll(0), Some(Action::Request(0)));
        d.on_flow_reply(0, Ok([1; 6]), 0);
        for t in (0..=days * DAY).step_by(1_000) {
            d.on_media(0, 0, t as u32);
        }
        let end = (days * DAY) as u32;
        assert_eq!(d.poll(end.wrapping_add(1_900)), None, "{days} days");
        let stop = Some(Action::Stop { server: PEER, handle: [1; 6] });
        assert_eq!(d.poll(end.wrapping_add(2_100)), stop, "{days} days");
    }
}

#[test]
fn refused_flow_is_retried_later() {
    let mut d = device();
    d.subscribe(0, "a", "b");
    d.on_answer(0, Some(PEER), Some(INFO), 0);
    assert_eq!(d.poll(0), Some(Action::Request(0)));
    d.on_flow_reply(0, Err(Status::TooManyTxFlows), 100);
    assert_eq!(d.subscription_status(0), Some(Status::TooManyTxFlows));
    assert_eq!(d.poll(8_000), None);
    assert_eq!(d.poll(9_100), Some(Action::Query(0)));
}

#[test]
fn wrong_sample_rate_is_not_requested() {
    let mut d = device();
    d.subscribe(0, "a", "b");
    d.on_answer(0, Some(PEER), Some(ChannelInfo { sample_rate: Some(96000), ..INFO }), 0);
    assert_eq!(d.poll(0), None);
    assert_eq!(d.subscription_status(0), Some(Status::TxFail));
}

#[test]
fn tx_flow_limits_and_expiry() {
    let mut d = device();
    let ch = || heapless::Vec::from_slice(&[Some(0), None]).unwrap();
    let mut add = |port, fpp, now| {
        d.add_tx_flow("h", "f", Addr { port, ..PEER }, ch(), fpp, 24, now).map(|_| ())
    };
    assert_eq!(add(1, 300, 0), Err(FlowError::BadRequest));
    for p in 1..=4 {
        assert_eq!(add(p, 32, 0), Ok(()));
    }
    assert_eq!(add(4, 32, 0), Ok(()), "same receiver port replaces");
    assert_eq!(add(5, 32, 0), Err(FlowError::TooManyFlows));
    d.tx_keepalive(Addr { port: 2, ..PEER }, 3_000);
    d.expire_tx_flows(4_500);
    assert_eq!(d.tx_flows.iter().flatten().map(|f| f.dst.port).collect::<Vec<_>>(), [2]);
}

/// On the 32-bit target, sizes computed from these would overflow and panic.
#[test]
fn tx_flow_refuses_absurd_formats() {
    let mut d = device();
    for (fpp, bits) in [(16, u32::MAX), (u16::MAX, 32), (u16::MAX, u32::MAX), (0, 24), (16, 0)] {
        let ch = heapless::Vec::from_slice(&[Some(0); MAX_FLOW_SLOTS]).unwrap();
        assert_eq!(d.add_tx_flow("h", "f", PEER, ch, fpp, bits, 0), Err(FlowError::BadRequest));
    }
}

/// A name that moved to another channel is still valid.
#[test]
fn goodbye_only_for_unused_names() {
    let mut d = device();
    let old = d.tx_names.clone();
    assert!(d.rename_tx(1, "X") && d.rename_tx(0, "TX 2"));
    let mut out = [0; 1024];
    assert!(mdns::build_goodbye(&d, 0, &old[0], &mut out).is_some());
    assert_eq!(mdns::build_goodbye(&d, 1, &old[1], &mut out), None);
}

/// A channel given its own factory name is advertised once, and the factory
/// name survives the next rename.
#[test]
fn factory_name_as_friendly_name() {
    use mdns::Service::{Factory, Friendly};
    let mut d = device();
    let mut out = [0; 1024];
    assert!(d.rename_tx(0, "01"));
    let old = d.tx_names[0].clone();
    assert!(mdns::build_response(&d, Factory(0), 0, &mut out).is_some());
    assert_eq!(mdns::build_response(&d, Friendly(0), 0, &mut out), None);
    assert!(d.rename_tx(0, "Mic"));
    assert_eq!(mdns::build_goodbye(&d, 0, &old, &mut out), None);
    assert!(mdns::build_response(&d, Friendly(0), 0, &mut out).is_some());
}

#[test]
fn settings_round_trip() {
    let mut a = device();
    assert!(a.rename_tx(1, "Aux"));
    let long = "x".repeat(31);
    for ch in 0..2 {
        assert!(a.subscribe(ch, &long, &long));
        assert!(a.rename_rx(ch, &long));
    }
    let mut rec = store::encode(&a, 7);
    assert_eq!(store::check(&rec), Some(7));
    let mut b = device();
    store::apply(&mut b, &rec).unwrap();
    assert_eq!(b.tx_names, a.tx_names);
    assert_eq!(b.rx_names, a.rx_names);
    assert_eq!(b.subscription_names(1), Some((long.as_str(), long.as_str())));
    rec[40] ^= 1;
    assert_eq!(store::check(&rec), None);
    assert!(store::is_blank(&[0xFF; 512]) && store::check(&[0xFF; 512]).is_none());
}

#[test]
fn audio_formats() {
    let mut p = [0u8; 9 + 6];
    audio::write_header(&mut p, 48_000 * 3 + 5);
    assert_eq!(p[..9], [2, 0, 0, 0, 3, 0, 0, 0, 5]);
    for (i, s) in [0x1234_5600, i32::MIN].into_iter().enumerate() {
        audio::sample_to_bytes(s, &mut p[9 + 3 * i..][..3]);
        assert_eq!(audio::sample_from_bytes(&p[9 + 3 * i..][..3]), s);
    }
    let (ts, data) = audio::parse(&p).unwrap();
    assert_eq!((ts, data.len()), (144_005, 6));
    let mut s = [0; 2];
    audio::sample_to_bytes(i32::MAX, &mut s);
    assert_eq!(s, [0x7F, 0xFF]);
    assert!(audio::parse(&p[..8]).is_none());
    // The receive clock wraps consistently with the 64-bit one
    let secs = 1_800_000_000u64;
    audio::write_header(&mut p, secs * 48_000 + 7);
    assert_eq!(audio::parse(&p).unwrap().0, (secs * 48_000 + 7) as u32);
    assert_eq!(audio::ns_to_samples(secs * 1_000_000_000 + 999_999_999), secs * 48_000 + 47_999);
    assert_eq!((audio::peak_code(0), audio::peak_code(i32::MAX as u32), audio::peak_code(1 << 30)), (255, 0, 12));
}

#[test]
fn receive_window() {
    let w = |ahead| audio::accept_window(ahead, 32, 2048, 8);
    assert_eq!(w(480), Some(0));
    assert_eq!(w(8), Some(0));
    assert_eq!(w(0), Some(8));
    assert_eq!(w(-23), Some(31));
    assert_eq!(w(-24), None);
    assert_eq!(w(2008), Some(0));
    assert_eq!(w(2009), None);
    // Hostile timestamps
    assert_eq!(w(i32::MAX), None);
    assert_eq!(w(i32::MIN), None);
}

#[test]
fn servo_settles() {
    // Crystal 40 ppm off, 300 us initial error, PLL quantisation included
    let mut s = servo::Servo::new();
    let (mut err, dt) = (300.0f64, 0.1);
    for i in 0..1200 {
        let ppm = s.update(err, dt);
        let vco = servo::PLL_REF_HZ * (servo::PLL_N as f64 + servo::fracn(ppm) as f64 / 8192.0);
        err += ((vco / servo::PLL_VCO_HZ - 1.0) * 1e6 + 40.0) * dt;
        assert!(err.abs() < 400.0, "step {i}: {err}");
    }
    assert!(err.abs() < 3.0, "{err}");
}

#[test]
fn info_messages() {
    let mut d = device();
    let mut out = [0; 600];
    let clk = Some(info::ClockState { freq_offset_ppb: -5, master: [9; 8], locked: true });
    let mut req = [0u8; 32];
    for (code, want, op) in [
        (0x61, info::Request::BoardInfo, 0x60),
        (0xc1, info::Request::ProductInfo, 0xc0),
        (0x21, info::Request::ClockStats, 0x20),
        (0x13, info::Request::NetworkInfo, 0x11),
    ] {
        req[24..28].copy_from_slice(&[7, 0x2a, 0, code]);
        assert_eq!(info::parse_request(&req), Some(want));
        let n = info::reply(&d, want, clk, 1, &mut out).unwrap();
        assert_eq!(be16(&out, 2), Some(n as u16));
        assert_eq!((&out[16..24], out[27]), (&b"Audinate"[..], op));
    }
    let n = info::heartbeat(&mut d, clk, [1, 2], [3, 4], 1, &mut out).unwrap();
    // Walk the blocks: each starts with the length after its first word
    let (mut at, mut ids) = (32, vec![]);
    while at < n {
        ids.push(be16(&out, at + 2).unwrap());
        at += be16(&out, at).unwrap() as usize;
    }
    assert_eq!((at, ids), (n, vec![0x8001, 0x8002, 0x8003]));
}

/// Nothing received from the network may cause a panic.
#[test]
fn survives_garbage() {
    let mut x = 0x2545_F491u32;
    let mut rnd = move || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x
    };
    let mut d = device();
    d.subscribe(0, "a", "b");
    let mut buf = [0u8; 1400];
    let mut seeds = vec![request(0x3010, &subscribe_request(1, "a", "b")), request(0x3000, FIRST_PAGE)];
    d.on_answer(0, Some(PEER), Some(INFO), 0);
    d.poll(0);
    let n = flow_ctl::build_request(&d, 0, 1, &mut buf).unwrap();
    seeds.push(buf[..n].to_vec());
    let n = mdns::build_response(&d, mdns::Service::Friendly(0), 0, &mut buf).unwrap();
    seeds.push(buf[..n].to_vec());
    d.subscribe(1, "TX 1", "inferno-h7");
    let n = mdns::build_query(&d, 1, &mut buf).unwrap();
    seeds.push(buf[..n].to_vec());
    for op in [0x2013u16, 0x3001, 0x3014, 0x2200, 0x3200, 0x0101, 0x0102] {
        seeds.push(request(op, &[1; 24]));
    }
    let mut out = [0; 1400];
    for i in 0..300_000 {
        let mut p = seeds[i % seeds.len()].clone();
        for _ in 0..1 + rnd() % 4 {
            let at = rnd() as usize % p.len();
            p[at] = if rnd() % 2 == 0 { rnd() as u8 } else { [0, 1, 0xC0, 0xFF][rnd() as usize % 4] };
        }
        p.truncate(p.len().saturating_sub((rnd() as usize % 4) * (rnd() as usize % 8)));
        let now = i as u32;
        if let Some(r) = Packet::parse(&p) {
            arc::handle(&mut d, &r, &mut out);
            flow_ctl::handle(&mut d, &r, now, &mut out);
            cmc::handle(&d, &r, &mut out);
        }
        flow_ctl::parse_request_reply(&p, 1);
        mdns::parse_query(&d, &p);
        mdns::handle_response(&mut d, &p, IP, now);
        info::parse_request(&p);
        if let Some(Action::Request(s)) = d.poll(now) {
            flow_ctl::build_request(&d, s, 0, &mut out).unwrap();
            d.on_flow_reply(s, Err(Status::TxFail), now);
        }
    }
}
