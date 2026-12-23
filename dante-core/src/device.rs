//! State of the device: names, subscriptions, and flows in both directions.
//!
//! Nothing here does I/O. The firmware asks [`Device::poll`] what to do next
//! and reports the results. Times are milliseconds since boot (wrapping).

use heapless::{String, Vec};

use crate::audio::{HEADER_LEN, MAX_PAYLOAD};
use crate::{RX_CHANNELS, SAMPLE_RATE, TX_CHANNELS};

/// Longer host names are ignored by Dante Controller.
pub type Name = String<31>;

pub const MAX_TX_FLOWS: usize = 4;
/// Every flow serves at least one channel, so this many always suffice.
pub const MAX_RX_FLOWS: usize = RX_CHANNELS;
/// Channel slots accepted in a flow somebody requests from us.
pub const MAX_FLOW_SLOTS: usize = 8;

/// Samples per packet we advertise as transmitter.
pub const FPP_MIN: u16 = 16;
pub const FPP_MAX: u16 = 32;
/// Largest value accepted in a request.
pub const FPP_LIMIT: u16 = 256;

/// Latency we apply as receiver at least, and ask of our receivers.
pub const LATENCY_NS: u32 = 10_000_000;
/// Most the I2S ring buffer of the firmware can hold back.
pub const MAX_LATENCY_NS: u32 = 40_000_000;

const TX_KEEPALIVE_MS: u32 = 4_000;
const RX_SILENT_MS: u32 = 2_000;
const RX_START_MS: u32 = 6_000;
/// How long a resolved channel waits for others from the same device, so
/// they can share a flow.
const GROUP_MS: u32 = 300;
const RETRY_MS: u32 = 9_000;

/// `now` is at or after `t`.
fn reached(now: u32, t: u32) -> bool {
    now.wrapping_sub(t) as i32 >= 0
}

pub struct Identity {
    pub friendly_host: Name,
    pub factory_host: Name,
    pub mac: [u8; 6],
    pub device_id: [u8; 8],
    pub ip: [u8; 4],
    pub netmask: [u8; 4],
    pub gateway: [u8; 4],
}

pub const BOARD_NAME: &str = "Inferno-STM32";
pub const MANUFACTURER: &str = "Inferno-AoIP";
pub const MODEL_NAME: &str = "Inferno STM32H7";
pub const MODEL_NUMBER: &str = "_000000000000000b";

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u32)]
pub enum Status {
    Unresolved = 1,
    InProgress = 8,
    TooManyTxFlows = 0x14,
    TxFail = 0x15,
    ReceivingUnicast = 0x0101_0009,
}

/// What a transmitter advertises about a channel, from its TXT record.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ChannelInfo {
    pub id: u16,
    pub channels_per_flow: u16,
    pub bits: u8,
    pub sample_rate: Option<u32>,
    pub fpp_max: u16,
    pub latency_ns: u32,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Addr {
    pub ip: [u8; 4],
    pub port: u16,
}

struct Subscription {
    channel: Name,
    host: Name,
    status: Status,
    /// From the SRV and TXT records, which may come in separate packets.
    server: Option<Addr>,
    info: Option<ChannelInfo>,
    /// When both were known.
    resolved_at: u32,
    next_query: Option<u32>,
    queries: u8,
}

impl Subscription {
    fn forget(&mut self, status: Status, retry_at: Option<u32>) {
        self.status = status;
        self.server = None;
        self.info = None;
        self.next_query = retry_at;
        self.queries = 0;
    }
}

pub type FlowHandle = [u8; 6];

/// Audio coming in from one transmitter.
pub struct RxFlow {
    pub server: Addr,
    /// Transmitter's channel IDs, in packet order.
    pub tx_ids: Vec<u16, RX_CHANNELS>,
    /// For each local channel, its position in the packet.
    pub map: [Option<u8>; RX_CHANNELS],
    pub bits: u8,
    pub fpp: u16,
    pub latency_samples: u32,
    /// Filled by the firmware before it sends the request.
    pub rx_port: u16,
    /// None while the request is under way.
    pub handle: Option<FlowHandle>,
    pub started: u32,
    pub last_packet: Option<u32>,
    /// Worst latency since the last heartbeat, in samples.
    pub peak_latency: u32,
}

/// Audio going out to one receiver.
#[derive(Clone)]
pub struct TxFlow {
    pub host: Name,
    pub flow_name: Name,
    pub dst: Addr,
    pub channels: Vec<Option<u8>, MAX_FLOW_SLOTS>,
    pub fpp: u16,
    pub bytes_per_sample: u8,
    /// Timestamp of the next packet; None until the transmitter starts it.
    pub next_ts: Option<u64>,
    pub last_keepalive: u32,
    cookie: u16,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Action {
    /// Send an mDNS query for the source of this local channel.
    Query(usize),
    /// Request `rx_flows[slot]` from its server.
    Request(usize),
    /// Tell the server to stop this flow. The slot is already free.
    Stop { server: Addr, handle: FlowHandle },
}

#[derive(Debug, PartialEq, Eq)]
pub enum FlowError {
    TooManyFlows,
    BadRequest,
}

pub struct Device {
    pub id: Identity,
    pub tx_names: [Name; TX_CHANNELS],
    pub rx_names: [Name; RX_CHANNELS],
    subs: [Option<Subscription>; RX_CHANNELS],
    pub rx_flows: [Option<RxFlow>; MAX_RX_FLOWS],
    pub tx_flows: [Option<TxFlow>; MAX_TX_FLOWS],
    next_cookie: u16,
    /// Local receive channels whose status changed (bit mask). The firmware
    /// takes it and notifies the controllers.
    pub changed: u8,
}

fn default_name(prefix: &str, ch: usize) -> Name {
    let mut n = Name::new();
    let _ = core::fmt::write(&mut n, format_args!("{prefix} {}", ch + 1));
    n
}

/// Name of a transmit channel that never changes: "01", "02", ...
pub fn factory_channel_name(ch: usize) -> Name {
    let mut n = Name::new();
    let _ = core::fmt::write(&mut n, format_args!("{:02}", ch + 1));
    n
}

impl Device {
    pub fn new(id: Identity) -> Self {
        Self {
            id,
            tx_names: core::array::from_fn(|i| default_name("TX", i)),
            rx_names: core::array::from_fn(|i| default_name("RX", i)),
            subs: Default::default(),
            rx_flows: Default::default(),
            tx_flows: Default::default(),
            next_cookie: 1,
            changed: 0,
        }
    }

    // --- names ---

    /// An empty name restores the default. False if the name is not usable:
    /// "@" and "." have a meaning in the advertised names, which must differ.
    pub fn rename_tx(&mut self, ch: usize, name: &str) -> bool {
        let name = if name.is_empty() { Some(default_name("TX", ch)) } else { Name::try_from(name).ok() };
        let Some(name) = name.filter(|n| valid_channel_name(n)) else {
            return false;
        };
        let taken = (0..TX_CHANNELS).any(|i| {
            i != ch && (self.tx_names[i].eq_ignore_ascii_case(&name) || factory_channel_name(i) == name)
        });
        if ch >= TX_CHANNELS || taken {
            return false;
        }
        self.tx_names[ch] = name;
        true
    }

    pub fn rename_rx(&mut self, ch: usize, name: &str) -> bool {
        let name = if name.is_empty() { Some(default_name("RX", ch)) } else { Name::try_from(name).ok() };
        match (self.rx_names.get_mut(ch), name) {
            (Some(slot), Some(name)) => {
                *slot = name;
                true
            }
            _ => false,
        }
    }

    // --- subscriptions ---

    pub fn subscribe(&mut self, ch: usize, channel: &str, host: &str) -> bool {
        let (Ok(channel), Ok(host)) = (Name::try_from(channel), Name::try_from(host)) else {
            return false;
        };
        if ch >= RX_CHANNELS || channel.is_empty() || host.is_empty() {
            return false;
        }
        self.detach(ch);
        self.subs[ch] = Some(Subscription {
            channel,
            host,
            status: Status::Unresolved,
            server: None,
            info: None,
            resolved_at: 0,
            next_query: None,
            queries: 0,
        });
        self.changed |= 1 << ch;
        true
    }

    pub fn unsubscribe(&mut self, ch: usize) {
        if ch < RX_CHANNELS && self.subs[ch].is_some() {
            self.detach(ch);
            self.subs[ch] = None;
            self.changed |= 1 << ch;
        }
    }

    /// (transmit channel, transmitter host)
    pub fn subscription_names(&self, ch: usize) -> Option<(&str, &str)> {
        self.subs[ch].as_ref().map(|s| (s.channel.as_str(), s.host.as_str()))
    }

    pub fn subscription_status(&self, ch: usize) -> Option<Status> {
        self.subs[ch].as_ref().map(|s| s.status)
    }

    /// Whether answers from mDNS are of interest for this channel.
    pub fn wants_answer(&self, ch: usize) -> bool {
        self.subs[ch].as_ref().is_some_and(|s| s.server.is_none() || s.info.is_none())
    }

    pub fn on_answer(&mut self, ch: usize, server: Option<Addr>, info: Option<ChannelInfo>, now: u32) {
        if !self.wants_answer(ch) {
            return;
        }
        let Some(s) = self.subs[ch].as_mut() else { return };
        s.server = server.or(s.server);
        s.info = info.or(s.info);
        if s.server.is_some() && s.info.is_some() {
            s.resolved_at = now;
        }
    }

    fn detach(&mut self, ch: usize) {
        for f in self.rx_flows.iter_mut().flatten() {
            f.map[ch] = None;
        }
    }

    fn attached(&self, ch: usize) -> bool {
        self.rx_flows.iter().flatten().any(|f| f.map[ch].is_some())
    }

    fn set_status(&mut self, ch: usize, status: Status) {
        if let Some(s) = self.subs[ch].as_mut()
            && s.status != status
        {
            s.status = status;
            self.changed |= 1 << ch;
        }
    }

    /// The next thing to do, if any. Call again until it returns None.
    pub fn poll(&mut self, now: u32) -> Option<Action> {
        if let Some(a) = self.poll_flows(now) {
            return Some(a);
        }
        for ch in 0..RX_CHANNELS {
            if !self.wants_answer(ch) || self.attached(ch) {
                continue;
            }
            let Some(s) = self.subs[ch].as_mut() else { continue };
            if s.next_query.is_none_or(|t| reached(now, t)) {
                s.queries = s.queries.saturating_add(1);
                s.next_query = Some(now.wrapping_add(if s.queries < 4 { 1_000 } else { RETRY_MS }));
                return Some(Action::Query(ch));
            }
        }
        self.new_flow(now).map(Action::Request)
    }

    fn poll_flows(&mut self, now: u32) -> Option<Action> {
        for slot in 0..MAX_RX_FLOWS {
            let Some(f) = &self.rx_flows[slot] else { continue };
            let Some(handle) = f.handle else { continue };
            let unused = f.map.iter().all(Option::is_none);
            let silent = f.last_packet.is_none_or(|t| reached(now, t.wrapping_add(RX_SILENT_MS)))
                && reached(now, f.started.wrapping_add(RX_START_MS));
            if !(unused || silent) {
                continue;
            }
            let (server, map) = (f.server, f.map);
            self.rx_flows[slot] = None;
            for ch in (0..RX_CHANNELS).filter(|c| map[*c].is_some()) {
                self.set_status(ch, Status::Unresolved);
                if let Some(s) = self.subs[ch].as_mut() {
                    s.forget(Status::Unresolved, None);
                }
            }
            return Some(Action::Stop { server, handle });
        }
        None
    }

    fn new_flow(&mut self, now: u32) -> Option<usize> {
        let slot = self.rx_flows.iter().position(Option::is_none)?;
        let ready = |d: &Self, ch: usize| {
            let s = d.subs[ch].as_ref()?;
            let r = (s.server?, s.info?);
            (!d.attached(ch)).then_some((r.0, r.1, s.resolved_at))
        };
        let first = (0..RX_CHANNELS).find(|ch| ready(self, *ch).is_some())?;
        let (server, info, since) = ready(self, first)?;
        let resolving = (0..RX_CHANNELS).any(|ch| self.wants_answer(ch));
        if resolving && !reached(now, since.wrapping_add(GROUP_MS)) {
            return None;
        }
        let rate_ok = info.sample_rate.is_none_or(|r| r == SAMPLE_RATE);
        let usable = rate_ok
            && matches!(info.bits, 16 | 24 | 32)
            && info.id != 0
            && info.fpp_max != 0
            && info.latency_ns <= MAX_LATENCY_NS;
        if !usable {
            self.fail(first, Status::TxFail, now);
            return None;
        }
        let slots = (info.channels_per_flow as usize).clamp(1, RX_CHANNELS);
        let mut tx_ids: Vec<u16, RX_CHANNELS> = Vec::new();
        let mut map = [None; RX_CHANNELS];
        let mut latency = LATENCY_NS;
        for (ch, m) in map.iter_mut().enumerate() {
            let Some((srv, i, _)) = ready(self, ch) else { continue };
            if srv != server || i.bits != info.bits || i.latency_ns > MAX_LATENCY_NS {
                continue;
            }
            // Two local channels may take the same source channel.
            let pos = tx_ids.iter().position(|id| *id == i.id).or_else(|| {
                (tx_ids.len() < slots && tx_ids.push(i.id).is_ok()).then(|| tx_ids.len() - 1)
            });
            if pos.is_some() {
                latency = latency.max(i.latency_ns);
            }
            *m = pos.map(|p| p as u8);
        }
        let stride = tx_ids.len() * info.bits as usize / 8;
        let fpp = info.fpp_max.min(((MAX_PAYLOAD - HEADER_LEN) / stride) as u16);
        for ch in (0..RX_CHANNELS).filter(|c| map[*c].is_some()) {
            self.set_status(ch, Status::InProgress);
        }
        self.rx_flows[slot] = Some(RxFlow {
            server,
            tx_ids,
            map,
            bits: info.bits,
            fpp,
            latency_samples: (latency as u64 * SAMPLE_RATE as u64 / 1_000_000_000) as u32,
            rx_port: 0,
            handle: None,
            started: now,
            last_packet: None,
            peak_latency: 0,
        });
        Some(slot)
    }

    fn fail(&mut self, ch: usize, status: Status, now: u32) {
        self.set_status(ch, status);
        if let Some(s) = self.subs[ch].as_mut() {
            s.forget(status, Some(now.wrapping_add(RETRY_MS)));
        }
    }

    /// Outcome of the request for `rx_flows[slot]`.
    pub fn on_flow_reply(&mut self, slot: usize, reply: Result<FlowHandle, Status>, now: u32) {
        match reply {
            Ok(handle) => {
                if let Some(f) = self.rx_flows[slot].as_mut() {
                    f.handle = Some(handle);
                    f.started = now;
                }
            }
            Err(status) => {
                let Some(f) = self.rx_flows[slot].take() else { return };
                for ch in (0..RX_CHANNELS).filter(|c| f.map[*c].is_some()) {
                    self.fail(ch, status, now);
                }
            }
        }
    }

    /// Audio arrived on `rx_flows[slot]`, `latency` samples after its timestamp.
    pub fn on_media(&mut self, slot: usize, latency: i32, now: u32) {
        let Some(f) = self.rx_flows[slot].as_mut() else { return };
        f.last_packet = Some(now);
        // Keep the start in the past: `reached` looks back 24 days at most.
        if reached(now, f.started.wrapping_add(RX_START_MS)) {
            f.started = now.wrapping_sub(RX_START_MS);
        }
        f.peak_latency = f.peak_latency.max(latency.max(0) as u32);
        let map = f.map;
        for ch in (0..RX_CHANNELS).filter(|c| map[*c].is_some()) {
            self.set_status(ch, Status::ReceivingUnicast);
        }
    }

    // --- transmit flows ---

    #[allow(clippy::too_many_arguments)]
    pub fn add_tx_flow(
        &mut self,
        host: &str,
        flow_name: &str,
        dst: Addr,
        channels: Vec<Option<u8>, MAX_FLOW_SLOTS>,
        fpp: u16,
        bits: u32,
        now: u32,
    ) -> Result<FlowHandle, FlowError> {
        // The size comes last: with unchecked values it could overflow.
        let ok = matches!(bits, 16 | 24 | 32)
            && (FPP_MIN..=FPP_LIMIT).contains(&fpp)
            && !channels.is_empty()
            && channels.iter().flatten().all(|c| (*c as usize) < TX_CHANNELS)
            && dst.port != 0
            && HEADER_LEN + fpp as usize * channels.len() * (bits as usize / 8) <= MAX_PAYLOAD;
        if !ok {
            return Err(FlowError::BadRequest);
        }
        self.expire_tx_flows(now);
        // A receiver that lost our reply asks again for the same port.
        let same = self.tx_flows.iter().position(|f| f.as_ref().is_some_and(|f| f.dst == dst));
        let slot = same
            .or_else(|| self.tx_flows.iter().position(Option::is_none))
            .ok_or(FlowError::TooManyFlows)?;
        let cookie = self.next_cookie;
        self.next_cookie = self.next_cookie.wrapping_add(1);
        self.tx_flows[slot] = Some(TxFlow {
            host: truncated(host),
            flow_name: truncated(flow_name),
            dst,
            channels,
            fpp,
            bytes_per_sample: (bits / 8) as u8,
            next_ts: None,
            last_keepalive: now,
            cookie,
        });
        let mut h = [0; 6];
        h[..4].copy_from_slice(&(slot as u32).to_be_bytes());
        h[4..].copy_from_slice(&cookie.to_be_bytes());
        Ok(h)
    }

    fn tx_slot(&self, h: &[u8]) -> Option<usize> {
        let slot = crate::wire::be32(h, 0)? as usize;
        let f = self.tx_flows.get(slot)?.as_ref()?;
        (f.cookie == crate::wire::be16(h, 4)?).then_some(slot)
    }

    pub fn remove_tx_flow(&mut self, handle: &[u8]) -> bool {
        self.tx_slot(handle).map(|s| self.tx_flows[s] = None).is_some()
    }

    /// None: no such flow. Some(false): request refused.
    pub fn update_tx_flow(
        &mut self,
        handle: &[u8],
        channels: Vec<Option<u8>, MAX_FLOW_SLOTS>,
        now: u32,
    ) -> Option<bool> {
        let slot = self.tx_slot(handle)?;
        let f = self.tx_flows[slot].as_mut()?;
        // The packet layout must stay: the receiver knows the old one.
        if channels.len() != f.channels.len() || channels.iter().flatten().any(|c| *c as usize >= TX_CHANNELS) {
            return Some(false);
        }
        f.channels = channels;
        f.last_keepalive = now;
        Some(true)
    }

    pub fn tx_keepalive(&mut self, from: Addr, now: u32) {
        for f in self.tx_flows.iter_mut().flatten().filter(|f| f.dst == from) {
            f.last_keepalive = now;
        }
    }

    /// Drop flows whose receiver went away.
    pub fn expire_tx_flows(&mut self, now: u32) {
        for f in &mut self.tx_flows {
            if f.as_ref().is_some_and(|f| reached(now, f.last_keepalive.wrapping_add(TX_KEEPALIVE_MS))) {
                *f = None;
            }
        }
    }
}

fn valid_channel_name(n: &str) -> bool {
    !n.bytes().any(|b| matches!(b, b'@' | b'.' | b'=') || b < b' ')
}

fn truncated(s: &str) -> Name {
    let mut n = Name::new();
    for c in s.chars() {
        if n.push(c).is_err() {
            break;
        }
    }
    n
}
