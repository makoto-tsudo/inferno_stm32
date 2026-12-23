//! mDNS: advertises this device and its transmit channels, and finds the
//! transmitters our receive channels subscribe to.

use crate::device::{
    Addr, BOARD_NAME, ChannelInfo, Device, FPP_MAX, FPP_MIN, LATENCY_NS, MANUFACTURER, MODEL_NUMBER, Name,
    factory_channel_name,
};
use crate::wire::{Writer, be16, be32};
use crate::{
    ARC_PORT, BITS_PER_SAMPLE, CMC_PORT, FLOW_CONTROL_PORT, PCM_TYPE, RX_CHANNELS, SAMPLE_RATE, TX_CHANNELS,
    flow_ctl,
};

pub const GROUP: [u8; 4] = [224, 0, 0, 251];

const A: u16 = 1;
const PTR: u16 = 12;
const TXT: u16 = 16;
const SRV: u16 = 33;
const ANY: u16 = 255;
const IN: u16 = 1;
/// Top bit of the class: "reply by unicast" in a question, "drop what you
/// have cached" in an answer.
const TOP: u16 = 0x8000;

const HEADER: usize = 12;
const HOST_TTL: u32 = 120;

/// Something we advertise.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Service {
    Arc,
    Cmc,
    /// Transmit channel under its factory name ("01").
    Factory(usize),
    /// Transmit channel under the name given by the user.
    Friendly(usize),
    /// Only the address of the host.
    Host,
}

pub const SERVICES: usize = 3 + 2 * TX_CHANNELS;

pub fn services() -> impl Iterator<Item = Service> {
    [Service::Arc, Service::Cmc, Service::Host]
        .into_iter()
        .chain((0..TX_CHANNELS).flat_map(|c| [Service::Factory(c), Service::Friendly(c)]))
}

impl Service {
    fn kind(self) -> &'static str {
        match self {
            Service::Arc => "_netaudio-arc",
            Service::Cmc => "_netaudio-cmc",
            _ => "_netaudio-chan",
        }
    }
    fn instance(self, dev: &Device) -> Label {
        match self {
            Service::Factory(c) => channel_label(&factory_channel_name(c), &dev.id.friendly_host),
            Service::Friendly(c) => channel_label(&dev.tx_names[c], &dev.id.friendly_host),
            _ => label(&dev.id.friendly_host),
        }
    }
}

/// A DNS label has at most 63 bytes, which "name@host" just fits.
type Label = heapless::String<63>;

fn label(s: &str) -> Label {
    let mut l = Label::new();
    let _ = l.push_str(s);
    l
}

fn channel_label(channel: &str, host: &str) -> Label {
    let mut l = label(channel);
    let _ = l.push('@');
    let _ = l.push_str(host);
    l
}

// --- names ---

/// Labels of the name at `at`. Compression is followed a limited number of
/// times, so a loop in a malicious packet ends.
struct Labels<'a> {
    packet: &'a [u8],
    at: usize,
    jumps: u8,
}

impl<'a> Iterator for Labels<'a> {
    /// Err: malformed.
    type Item = Result<&'a [u8], ()>;
    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let Some(&n) = self.packet.get(self.at) else {
                return Some(Err(()));
            };
            match n {
                0 => return None,
                1..=63 => {
                    let from = self.at + 1;
                    self.at = from + n as usize;
                    return Some(self.packet.get(from..self.at).ok_or(()));
                }
                0xC0.. if self.jumps > 0 => {
                    self.jumps -= 1;
                    self.at = be16(self.packet, self.at).map_or(usize::MAX, |p| (p & 0x3FFF) as usize);
                }
                _ => return Some(Err(())),
            }
        }
    }
}

fn labels(packet: &[u8], at: usize) -> Labels<'_> {
    Labels { packet, at, jumps: 16 }
}

fn name_is(packet: &[u8], at: usize, name: &[&str]) -> bool {
    let mut want = name.iter();
    for l in labels(packet, at) {
        match (l, want.next()) {
            (Ok(l), Some(w)) if l.eq_ignore_ascii_case(w.as_bytes()) => {}
            _ => return false,
        }
    }
    want.next().is_none()
}

fn same_name(packet: &[u8], a: usize, b: usize) -> bool {
    let (mut a, mut b) = (labels(packet, a), labels(packet, b));
    loop {
        match (a.next(), b.next()) {
            (None, None) => return true,
            (Some(Ok(x)), Some(Ok(y))) if x.eq_ignore_ascii_case(y) => {}
            _ => return false,
        }
    }
}

/// Position after the name at `at`.
fn skip_name(packet: &[u8], mut at: usize) -> Option<usize> {
    loop {
        match *packet.get(at)? {
            0 => return Some(at + 1),
            n @ 1..=63 => at += 1 + n as usize,
            0xC0.. => return Some(at + 2),
            _ => return None,
        }
    }
}

fn write_name(w: &mut Writer, name: &[&str]) {
    for l in name {
        w.u8(l.len() as u8);
        w.bytes(l.as_bytes());
    }
    w.u8(0);
}

// --- answering queries ---

pub struct Asked {
    /// Bit n: the n-th of [`services`] was asked for.
    pub services: u16,
    /// The asker wants the reply sent to it alone.
    pub unicast: bool,
    pub id: u16,
}

/// Which of our services a packet asks for. None if it is not a query.
pub fn parse_query(dev: &Device, packet: &[u8]) -> Option<Asked> {
    if be16(packet, 2)? & 0xF800 != 0 {
        return None;
    }
    let mut asked = Asked { services: 0, unicast: true, id: be16(packet, 0)? };
    let mut at = HEADER;
    for _ in 0..be16(packet, 4)? {
        let after = skip_name(packet, at)?;
        let (qtype, class) = (be16(packet, after)?, be16(packet, after + 2)?);
        for (i, s) in services().enumerate() {
            let hit = if s == Service::Host {
                matches!(qtype, A | ANY) && name_is(packet, at, &[&dev.id.friendly_host, "local"])
            } else {
                let is_type = matches!(qtype, PTR | ANY) && name_is(packet, at, &[s.kind(), "_udp", "local"]);
                is_type || name_is(packet, at, &[&s.instance(dev), s.kind(), "_udp", "local"])
            };
            if hit {
                asked.services |= 1 << i;
                asked.unicast &= class & TOP != 0;
            }
        }
        at = after + 4;
    }
    Some(asked)
}

/// Record without its data. Returns where the data length goes.
fn begin_record(w: &mut Writer, name: &[&str], rtype: u16, class: u16, ttl: u32) -> usize {
    write_name(w, name);
    w.u16s(&[rtype, class]);
    w.u32(ttl);
    w.u16(0);
    w.pos()
}

fn end_record(w: &mut Writer, start: usize) {
    let len = (w.pos() - start) as u16;
    w.patch_u16s(start - 2, &[len]);
}

fn txt(w: &mut Writer, args: core::fmt::Arguments) {
    let mut s = heapless::String::<80>::new();
    let _ = core::fmt::write(&mut s, args);
    w.u8(s.len() as u8);
    w.bytes(s.as_bytes());
}

/// The response that advertises `service`. `id` is 0 except in a reply to a
/// plain DNS client. None if there is nothing to add: the user gave a channel
/// its factory name, which is advertised anyway.
pub fn build_response(dev: &Device, service: Service, id: u16, out: &mut [u8]) -> Option<usize> {
    if let Service::Friendly(c) = service
        && dev.tx_names[c] == factory_channel_name(c)
    {
        return None;
    }
    let ttl = if service == Service::Arc { 4500 } else { HOST_TTL };
    build(dev, service, &service.instance(dev), ttl, id, out)
}

/// Withdraw a channel name that is no longer valid. None if it still is:
/// another channel has it now, or it is the factory name.
pub fn build_goodbye(dev: &Device, ch: usize, old_name: &Name, out: &mut [u8]) -> Option<usize> {
    if *old_name == factory_channel_name(ch) || dev.tx_names.iter().any(|n| n.eq_ignore_ascii_case(old_name)) {
        return None;
    }
    let instance = channel_label(old_name, &dev.id.friendly_host);
    build(dev, Service::Friendly(ch), &instance, 0, 0, out)
}

fn build(dev: &Device, service: Service, instance: &str, ttl: u32, id: u16, out: &mut [u8]) -> Option<usize> {
    let host: &[&str] = &[&dev.id.friendly_host, "local"];
    let mut w = Writer::new(out);
    if service == Service::Host {
        w.u16s(&[id, 0x8400, 0, 1, 0, 0]);
    } else {
        w.u16s(&[id, 0x8400, 0, 3, 0, 1]);
        let kind: &[&str] = &[service.kind(), "_udp", "local"];
        let name: &[&str] = &[instance, service.kind(), "_udp", "local"];
        let port = match service {
            Service::Arc => ARC_PORT,
            Service::Cmc => CMC_PORT,
            _ => FLOW_CONTROL_PORT,
        };
        let r = begin_record(&mut w, kind, PTR, IN, ttl);
        write_name(&mut w, name);
        end_record(&mut w, r);
        let r = begin_record(&mut w, name, SRV, IN | TOP, ttl);
        w.u16s(&[0, 0, port]);
        write_name(&mut w, host);
        end_record(&mut w, r);
        let r = begin_record(&mut w, name, TXT, IN | TOP, ttl);
        write_txt(&mut w, dev, service);
        end_record(&mut w, r);
    }
    let r = begin_record(&mut w, host, A, IN | TOP, HOST_TTL);
    w.bytes(&dev.id.ip);
    end_record(&mut w, r);
    w.finish()
}

fn write_txt(w: &mut Writer, dev: &Device, service: Service) {
    let maker = |w: &mut Writer| {
        txt(w, format_args!("mf={MANUFACTURER}"));
        txt(w, format_args!("model={MODEL_NUMBER}"));
    };
    match service {
        Service::Host => {}
        Service::Arc => {
            txt(w, format_args!("arcp_vers=2.7.41"));
            txt(w, format_args!("arcp_min=0.2.4"));
            txt(w, format_args!("router_vers=4.0.2"));
            txt(w, format_args!("router_info={BOARD_NAME}"));
            maker(w);
        }
        Service::Cmc => {
            txt(w, format_args!("id={:016x}", u64::from_be_bytes(dev.id.device_id)));
            txt(w, format_args!("process=0"));
            txt(w, format_args!("cmcp_vers=1.2.0"));
            txt(w, format_args!("cmcp_min=1.0.0"));
            txt(w, format_args!("server_vers=4.0.2"));
            txt(w, format_args!("channels=0x6000004d"));
            maker(w);
        }
        Service::Factory(ch) | Service::Friendly(ch) => {
            txt(w, format_args!("txtvers=2"));
            txt(w, format_args!("dbcp1=0x{:x}", flow_ctl::VERSION));
            txt(w, format_args!("dbcp=0x1004"));
            txt(w, format_args!("id={}", ch + 1));
            txt(w, format_args!("rate={SAMPLE_RATE}"));
            txt(w, format_args!("pcm={} {PCM_TYPE:x}", BITS_PER_SAMPLE / 8));
            txt(w, format_args!("enc={BITS_PER_SAMPLE}"));
            txt(w, format_args!("en={BITS_PER_SAMPLE}"));
            txt(w, format_args!("latency_ns={LATENCY_NS}"));
            txt(w, format_args!("fpp={FPP_MAX},{FPP_MIN}"));
            txt(w, format_args!("nchan={TX_CHANNELS}"));
            if matches!(service, Service::Factory(_)) {
                txt(w, format_args!("default"));
            }
        }
    }
}

// --- finding transmitters ---

/// Ask for the source of local receive channel `ch`.
pub fn build_query(dev: &Device, ch: usize, out: &mut [u8]) -> Option<usize> {
    let (channel, host) = dev.subscription_names(ch)?;
    let instance = channel_label(channel, host);
    let mut w = Writer::new(out);
    w.u16s(&[0, 0, 2, 0, 0, 0]);
    for qtype in [SRV, TXT] {
        write_name(&mut w, &[&instance, "_netaudio-chan", "_udp", "local"]);
        w.u16s(&[qtype, IN]);
    }
    w.finish()
}

struct Record {
    name: usize,
    rtype: u16,
    ttl: u32,
    data: usize,
    len: usize,
}

fn records(packet: &[u8]) -> impl Iterator<Item = Record> + '_ {
    let count = |i| be16(packet, i).unwrap_or(0) as usize;
    let mut at = Some(HEADER);
    for _ in 0..count(4) {
        at = at.and_then(|a| skip_name(packet, a)).map(|a| a + 4);
    }
    let total = count(6) + count(8) + count(10);
    (0..total).map_while(move |_| {
        let name = at?;
        let h = skip_name(packet, name)?;
        let (data, len) = (h + 10, be16(packet, h + 8)? as usize);
        packet.get(data..data + len)?;
        at = Some(data + len);
        Some(Record { name, rtype: be16(packet, h)?, ttl: be32(packet, h + 4)?, data, len })
    })
}

/// Take what a response says about the channels we are looking for.
pub fn handle_response(dev: &mut Device, packet: &[u8], from: [u8; 4], now: u32) {
    if be16(packet, 2).is_none_or(|f| f & 0xF800 != 0x8000) {
        return;
    }
    for ch in 0..RX_CHANNELS {
        if !dev.wants_answer(ch) {
            continue;
        }
        let Some((channel, host)) = dev.subscription_names(ch) else { continue };
        let instance = channel_label(channel, host);
        let name = [instance.as_str(), "_netaudio-chan", "_udp", "local"];
        let (mut server, mut info) = (None, None);
        for r in records(packet).filter(|r| r.ttl != 0 && name_is(packet, r.name, &name)) {
            match r.rtype {
                SRV if r.len > 6 => {
                    let target = r.data + 6;
                    // Without an address in the packet, the sender is the
                    // best guess: devices answer for themselves.
                    let ip = records(packet)
                        .find(|a| a.rtype == A && a.len == 4 && same_name(packet, a.name, target))
                        .and_then(|a| packet[a.data..].first_chunk::<4>().copied())
                        .unwrap_or(from);
                    server = be16(packet, r.data + 4).map(|port| Addr { ip, port });
                }
                TXT => info = parse_txt(&packet[r.data..r.data + r.len]),
                _ => {}
            }
        }
        if server.is_some() || info.is_some() {
            dev.on_answer(ch, server, info, now);
        }
    }
}

fn number(s: &str) -> Option<u32> {
    match s.strip_prefix("0x") {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

fn parse_txt(mut data: &[u8]) -> Option<ChannelInfo> {
    let (mut id, mut nchan, mut enc, mut en, mut rate, mut fpp, mut latency) = Default::default();
    while let Some((&n, rest)) = data.split_first() {
        let entry = rest.get(..n as usize)?;
        data = &rest[n as usize..];
        let Some((k, v)) = core::str::from_utf8(entry).ok().and_then(|s| s.split_once('=')) else {
            continue;
        };
        match k {
            "id" => id = number(v),
            "nchan" => nchan = number(v),
            "enc" => enc = number(v),
            "en" => en = number(v),
            "rate" => rate = number(v),
            "latency_ns" => latency = number(v),
            // "largest,smallest"
            "fpp" => fpp = v.split(',').next().and_then(number),
            _ => {}
        }
    }
    Some(ChannelInfo {
        id: id?.try_into().ok()?,
        channels_per_flow: nchan?.try_into().ok()?,
        bits: enc.or(en)?.try_into().ok()?,
        sample_rate: rate,
        fpp_max: fpp?.try_into().ok()?,
        latency_ns: latency.unwrap_or(0),
    })
}
