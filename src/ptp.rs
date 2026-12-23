//! PTPv1 (statime) on the clock of the Ethernet MAC.
//!
//! As slave, the clock follows the master. Without a better master on the
//! network we become master ourselves, and our clock is the reference: it
//! goes on with the last known frequency, or that of the crystal.

use core::cell::{Cell, RefCell};
use core::future::pending;

use critical_section::Mutex;
use dante_core::info::ClockState;
use defmt::{info, warn};
use embassy_futures::select::{Either3, select3};
use embassy_net::Stack;
use embassy_stm32::peripherals::RNG;
use embassy_stm32::rng::Rng;
use embassy_time::{Duration, Instant, Timer};
use static_cell::StaticCell;
use statime::config::{
    AcceptAnyMaster, ClockIdentity, ClockQuality, DelayMechanism, InstanceConfig, PortConfig, ProtocolVersion,
    PtpMinorVersion, SdoId, TimePropertiesDS, TimeSource,
};
use statime::filters::KalmanFilter;
use statime::port::{InBmca, NoForwardedTLVs, PortAction, PortActionIterator, Running, TimestampContext};
use statime::time::{Duration as PtpDuration, Interval, Time};
use statime::{PtpInstance, PtpInstanceState, PtpInstanceStateMutex};

use crate::eth;

/// Never become the clock master. The network then needs another device
/// that can be.
const SLAVE_ONLY: bool = false;
/// Below 128: "preferred master", which wins against all that are not.
/// Otherwise the usual PTPv1 rules choose among the devices.
const PRIORITY_1: u8 = 251;
/// Offset from the master up to which we call ourselves locked.
const LOCKED_NS: i64 = 100_000;

#[derive(Clone, Copy)]
struct Status {
    ppm: f64,
    clock: Option<ClockState>,
}

static STATUS: Mutex<Cell<Status>> = Mutex::new(Cell::new(Status { ppm: 0.0, clock: None }));

fn update(f: impl FnOnce(&mut Status)) {
    critical_section::with(|cs| {
        let c = STATUS.borrow(cs);
        let mut s = c.get();
        f(&mut s);
        c.set(s);
    });
}

/// Correction applied to the crystal.
pub fn ppm() -> f64 {
    critical_section::with(|cs| STATUS.borrow(cs).get().ppm)
}

/// None before there is a master (us or another device).
pub fn state() -> Option<ClockState> {
    critical_section::with(|cs| STATUS.borrow(cs).get().clock)
}

/// Our clock is the one of the network: in step with the master, or we are
/// the master.
pub fn locked() -> bool {
    state().is_some_and(|c| c.locked)
}

struct Clock;

fn now() -> Time {
    Time::from_nanos(eth::clock::now())
}

impl statime::Clock for Clock {
    type Error = core::convert::Infallible;

    fn now(&self) -> Time {
        now()
    }
    fn step_clock(&mut self, offset: PtpDuration) -> Result<Time, Self::Error> {
        let ns = offset.nanos_rounded().clamp(i64::MIN as i128, i64::MAX as i128) as i64;
        info!("PTP clock step: {} ns", ns);
        eth::clock::step(ns);
        Ok(now())
    }
    fn set_frequency(&mut self, ppm: f64) -> Result<Time, Self::Error> {
        eth::clock::set_ppm(ppm);
        update(|s| s.ppm = ppm);
        Ok(now())
    }
    fn set_properties(&mut self, _: &TimePropertiesDS) -> Result<(), Self::Error> {
        Ok(())
    }
}

struct StateMutex(Mutex<RefCell<PtpInstanceState>>);

impl PtpInstanceStateMutex for StateMutex {
    fn new(state: PtpInstanceState) -> Self {
        Self(Mutex::new(RefCell::new(state)))
    }
    fn with_ref<R, F: FnOnce(&PtpInstanceState) -> R>(&self, f: F) -> R {
        critical_section::with(|cs| f(&self.0.borrow_ref(cs)))
    }
    fn with_mut<R, F: FnOnce(&mut PtpInstanceState) -> R>(&self, f: F) -> R {
        critical_section::with(|cs| f(&mut self.0.borrow_ref_mut(cs)))
    }
}

type Instance = PtpInstance<KalmanFilter, StateMutex>;
type Port<S> = statime::port::Port<'static, S, AcceptAnyMaster, Rng<'static, RNG>, Clock, KalmanFilter, StateMutex>;

#[derive(Clone, Copy)]
enum Alarm {
    Announce,
    Sync,
    DelayRequest,
    AnnounceReceipt,
    Filter,
    Bmca,
}

const ALARMS: [Alarm; 6] =
    [Alarm::Announce, Alarm::Sync, Alarm::DelayRequest, Alarm::AnnounceReceipt, Alarm::Filter, Alarm::Bmca];

#[derive(Default)]
struct Io {
    alarms: [Option<Instant>; ALARMS.len()],
    /// Event messages under way, by tag.
    sent: [Option<TimestampContext>; 4],
    next_tag: u8,
}

impl Io {
    fn set(&mut self, a: Alarm, d: core::time::Duration) {
        self.alarms[a as usize] = Some(Instant::now() + Duration::from_micros(d.as_micros() as u64));
    }

    fn run(&mut self, actions: PortActionIterator<'_>) {
        for a in actions {
            match a {
                PortAction::SendEvent { context, data, .. } => {
                    let tag = self.next_tag;
                    self.next_tag = (tag + 1) % self.sent.len() as u8;
                    if eth::send_ptp(Some(tag), data) {
                        self.sent[tag as usize] = Some(context);
                    } else {
                        warn!("PTP message not sent");
                    }
                }
                PortAction::SendGeneral { data, .. } => {
                    if !eth::send_ptp(None, data) {
                        warn!("PTP message not sent");
                    }
                }
                PortAction::ResetAnnounceTimer { duration } => self.set(Alarm::Announce, duration),
                PortAction::ResetSyncTimer { duration } => self.set(Alarm::Sync, duration),
                PortAction::ResetDelayRequestTimer { duration } => self.set(Alarm::DelayRequest, duration),
                PortAction::ResetAnnounceReceiptTimer { duration } => self.set(Alarm::AnnounceReceipt, duration),
                PortAction::ResetFilterUpdateTimer { duration } => self.set(Alarm::Filter, duration),
                PortAction::ForwardTLV { .. } => {} // only one port
            }
        }
    }

    fn next_alarm(&self) -> Option<(Instant, Alarm)> {
        ALARMS.into_iter().filter_map(|a| Some((self.alarms[a as usize]?, a))).min_by_key(|x| x.0)
    }
}

fn bmca(instance: &'static Instance, port: Port<Running>, io: &mut Io) -> Port<Running> {
    let mut port = port.start_bmca();
    instance.bmca(&mut [&mut port]);
    let (port, actions) = port.end_bmca();
    io.run(actions);
    publish(instance, &port);
    port
}

fn publish(instance: &Instance, port: &Port<Running>) {
    let steering = port.is_steering();
    let leading = port.is_master();
    let offset = port.port_current_ds_contribution().map(|e| e.offset_from_master.nanos_rounded());
    let locked = leading || steering && offset.is_some_and(|o| o.unsigned_abs() < LOCKED_NS as u128);
    let master = instance.parent_ds().grandmaster_identity.0;
    let was = state().map(|c| (c.locked, c.master));
    update(|s| {
        if steering || leading || s.clock.is_some() {
            s.clock = Some(ClockState { freq_offset_ppb: (s.ppm * 1000.0) as i32, master, locked });
        }
    });
    if state().map(|c| (c.locked, c.master)) == was {
        return;
    }
    if leading {
        info!("PTP: this device is the clock master");
    } else {
        let what = if locked { "locked" } else { "NOT locked" };
        info!("PTP {}, master {=[u8]:02x}, offset {} ns", what, master, offset.map(|o| o as i64));
    }
}

#[embassy_executor::task]
pub async fn task(stack: Stack<'static>, mac: [u8; 6], rng: Rng<'static, RNG>) -> ! {
    stack.wait_config_up().await;
    let config = InstanceConfig {
        clock_identity: ClockIdentity::from_mac_address(mac),
        priority_1: PRIORITY_1,
        priority_2: 251,
        domain_number: 0,
        slave_only: SLAVE_ONLY,
        sdo_id: SdoId::default(),
        path_trace: false,
        clock_quality: ClockQuality::default(),
    };
    let time = TimePropertiesDS::new_arbitrary_time(false, false, TimeSource::InternalOscillator);
    static INSTANCE: StaticCell<Instance> = StaticCell::new();
    let instance: &'static Instance = INSTANCE.init(PtpInstance::new(config, time));
    let port_config = PortConfig {
        acceptable_master_list: AcceptAnyMaster,
        delay_mechanism: DelayMechanism::E2E { interval: Interval::from_log_2(0) },
        announce_interval: Interval::from_log_2(1),
        announce_receipt_timeout: 3,
        sync_interval: Interval::from_log_2(-2), // only used as master
        master_only: false,
        delay_asymmetry: PtpDuration::ZERO,
        minor_ptp_version: PtpMinorVersion::One,
        protocol_version: ProtocolVersion::PTPv1,
    };
    let port: Port<InBmca> = instance.add_port(port_config, Default::default(), Clock, rng);
    let (mut port, actions) = port.end_bmca();
    let mut io = Io::default();
    io.run(actions);
    io.set(Alarm::Bmca, instance.bmca_interval());

    loop {
        let alarm = io.next_alarm();
        let wait = async {
            match alarm {
                Some((at, a)) => {
                    Timer::at(at).await;
                    a
                }
                None => pending().await,
            }
        };
        // Sent times first: statime wants them before the reply arrives.
        match select3(eth::PTP_SENT.receive(), eth::PTP_RX.receive(), wait).await {
            Either3::First((tag, time)) => {
                if let Some(context) = io.sent[tag as usize].take() {
                    io.run(port.handle_send_timestamp(context, Time::from_nanos(time)));
                }
            }
            Either3::Second(m) if m.event => {
                io.run(port.handle_event_receive(&m.data, Time::from_nanos(m.time)));
            }
            Either3::Second(m) => io.run(port.handle_general_receive(&m.data)),
            Either3::Third(a) => {
                io.alarms[a as usize] = None;
                match a {
                    Alarm::Announce => io.run(port.handle_announce_timer(&mut NoForwardedTLVs)),
                    Alarm::Sync => io.run(port.handle_sync_timer()),
                    Alarm::DelayRequest => io.run(port.handle_delay_request_timer()),
                    Alarm::AnnounceReceipt => io.run(port.handle_announce_receipt_timer()),
                    Alarm::Filter => io.run(port.handle_filter_update_timer()),
                    Alarm::Bmca => {
                        port = bmca(instance, port, &mut io);
                        io.set(Alarm::Bmca, instance.bmca_interval());
                    }
                }
            }
        }
    }
}
