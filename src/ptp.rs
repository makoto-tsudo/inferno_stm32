//! PTPv1 on the clock of the Ethernet MAC, using `statime-stm32h7`.
//!
//! As slave, the clock follows the master. Without a better master on the
//! network we become master ourselves, and our clock is the reference: it
//! goes on with the last known frequency, or that of the crystal.

use core::cell::RefCell;

use critical_section::Mutex;
use dante_core::info::ClockState;
use defmt::info;
use embassy_futures::select::{Either, select};
use embassy_net::Stack;
use embassy_net::iface::Iface;
use embassy_time::Timer;
use statime_stm32h7::statime::PtpInstance;
use statime_stm32h7::statime::config::{
    AcceptAnyMaster, ClockIdentity, ClockQuality, DelayMechanism, InstanceConfig, PortConfig, ProtocolVersion,
    PtpMinorVersion, SdoId, TimePropertiesDS, TimeSource,
};
use statime_stm32h7::statime::filters::KalmanFilter;
use statime_stm32h7::statime::observability::port::PortState;
use statime_stm32h7::statime::time::{Duration, Interval};
use statime_stm32h7::{ClockReader, PtpClock, Status};

/// Never become the clock master. The network then needs another device
/// that can be.
const SLAVE_ONLY: bool = false;
/// Below 128: "preferred master", which wins against all that are not.
/// Otherwise the usual PTPv1 rules choose among the devices.
const PRIORITY_1: u8 = 251;
/// Offset from the master up to which we call ourselves locked.
const LOCKED_NS: u128 = 100_000;

static READER: Mutex<RefCell<Option<ClockReader>>> = Mutex::new(RefCell::new(None));

/// Let the functions below use the clock. Call before the audio starts.
pub fn init(clock: &PtpClock) {
    critical_section::with(|cs| READER.borrow_ref_mut(cs).replace(clock.reader()));
}

fn read<T>(f: impl FnOnce(&ClockReader) -> T) -> Option<T> {
    critical_section::with(|cs| READER.borrow_ref(cs).as_ref().map(f))
}

/// Nanoseconds of the PTP clock.
pub fn now_ns() -> u64 {
    read(ClockReader::now_nanos).unwrap_or(0)
}

/// Correction applied to the crystal.
pub fn ppm() -> f64 {
    read(ClockReader::frequency).unwrap_or(0.0)
}

fn status() -> Option<Status> {
    read(ClockReader::status).flatten()
}

fn is_locked(s: &Status) -> bool {
    match s.state {
        PortState::Master => true,
        PortState::Slave => s.offset_from_master.is_some_and(|o| o.nanos_rounded().unsigned_abs() < LOCKED_NS),
        _ => false,
    }
}

/// None until PTP runs.
pub fn state() -> Option<ClockState> {
    status().map(|s| ClockState {
        freq_offset_ppb: (ppm() * 1000.0) as i32,
        master: s.grandmaster.0,
        locked: is_locked(&s),
    })
}

/// Our clock is the one of the network: in step with the master, or we are
/// the master.
pub fn locked() -> bool {
    status().is_some_and(|s| is_locked(&s))
}

/// Log the changes that matter.
async fn report() -> ! {
    let mut was = None;
    loop {
        Timer::after_millis(500).await;
        let Some(s) = status() else { continue };
        let now = Some((s.state, is_locked(&s), s.grandmaster));
        if now == was {
            continue;
        }
        was = now;
        match s.state {
            PortState::Master => info!("PTP: this device is the clock master"),
            PortState::Slave => {
                let what = if is_locked(&s) { "locked" } else { "NOT locked" };
                let offset = s.offset_from_master.map(|o| o.nanos_rounded() as i64);
                info!("PTP {}, master {=[u8]:02x}, offset {} ns", what, s.grandmaster.0, offset);
            }
            _ => info!("PTP: looking for a master"),
        }
    }
}

#[embassy_executor::task]
pub async fn task(stack: Stack<'static>, iface: Iface<'static>, clock: PtpClock, mac: [u8; 6], seed: u64) {
    iface.wait_config_v4_up().await;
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
    let properties = TimePropertiesDS::new_arbitrary_time(false, false, TimeSource::InternalOscillator);
    let instance = PtpInstance::<KalmanFilter>::new(config, properties);
    let port_config = PortConfig {
        acceptable_master_list: AcceptAnyMaster,
        delay_mechanism: DelayMechanism::E2E { interval: Interval::from_log_2(0) },
        announce_interval: Interval::from_log_2(1),
        announce_receipt_timeout: 3,
        sync_interval: Interval::from_log_2(-2), // only used as master
        master_only: false,
        delay_asymmetry: Duration::ZERO,
        minor_ptp_version: PtpMinorVersion::One,
        protocol_version: ProtocolVersion::PTPv1,
    };
    let run = statime_stm32h7::run(stack, iface, clock, &instance, port_config, seed);
    let Either::First(Err(e)) = select(run, report()).await;
    defmt::panic!("PTP does not start: {}", defmt::Debug2Format(&e));
}
