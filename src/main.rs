//! Dante-compatible audio endpoint on a NUCLEO-H753ZI: two channels in each
//! direction between the network and a ROCK 5B connected by I2S.
//!
//! Derived from Inferno (https://gitlab.com/lumifaza/inferno), Copyright (C)
//! 2023-2025 Teodor Woźniak. Neither made nor approved by Audinate.
//!
//! LEDs: LD1 (green) blinks until there is an IP address, then stays on.
//! LD2 (yellow) PTP locked, or master. LD3 (red) received audio was not in time.

#![no_std]
#![no_main]

mod audio;
mod control;
mod flows;
mod net;
mod ptp;
mod storage;

use core::cell::RefCell;
use core::sync::atomic::Ordering;

use dante_core::device::{Device, Identity, MAX_RX_FLOWS, MAX_TX_FLOWS, Name};
use dante_core::{info as info_mcast, mdns};
use defmt::{info, unwrap, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_net::iface::Iface;
use embassy_net::iface::dhcpv4::DhcpConfig;
use embassy_net::wire::{Ipv4Addr, Ipv4Cidr};
use embassy_stm32::eth::Ethernet;
use embassy_stm32::gpio::{Flex, Level, Output, Speed};
use embassy_stm32::peripherals::{ETH, RNG};
use embassy_stm32::rng::Rng;
use embassy_stm32::{Config, bind_interrupts, uid};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use panic_probe as _;
use static_cell::StaticCell;

/// Fixed address, for example `INFERNO_IP=192.168.1.50/24` when building.
/// Default: DHCP, or a link-local address if there is no answer.
const STATIC_IP: Option<&str> = option_env!("INFERNO_IP");
/// The stack asks every 10 s, and switches may forward nothing at first.
const DHCP_WAIT: Duration = Duration::from_secs(35);

bind_interrupts!(struct Irqs {
    ETH => embassy_stm32::eth::InterruptHandler<ETH>;
    HASH_RNG => embassy_stm32::rng::InterruptHandler<RNG>;
});

/// Panics (panic-probe ends in `udf`) and bus faults end up here. Restart,
/// so that a board without anyone near it comes back; with a debugger
/// attached, stay here for it to look at.
#[cortex_m_rt::exception(trampoline = false)]
unsafe fn HardFault() -> ! {
    if cortex_m::peripheral::DCB::is_debugger_attached() {
        loop {
            cortex_m::asm::nop();
        }
    }
    // About a second at 400 MHz: no tight reset loop if it faults at boot.
    cortex_m::asm::delay(400_000_000);
    cortex_m::peripheral::SCB::sys_reset()
}

/// Messages of statime.
struct Logger;

impl log::Log for Logger {
    fn enabled(&self, _: &log::Metadata) -> bool {
        true
    }
    fn log(&self, r: &log::Record) {
        let text = defmt::Display2Format(r.args());
        match r.level() {
            log::Level::Error | log::Level::Warn => warn!("statime: {}", text),
            _ => info!("statime: {}", text),
        }
    }
    fn flush(&self) {}
}

/// Milliseconds since boot, wrapping.
pub fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// Locally administered unicast MAC derived from the chip's unique ID.
fn mac_from_uid() -> [u8; 6] {
    let mut m = [0u8; 5];
    for (i, b) in uid::uid().iter().enumerate() {
        m[i % 5] ^= *b;
    }
    [0x02, m[0], m[1], m[2], m[3], m[4]]
}

fn parse_cidr(s: &str) -> Option<Ipv4Cidr> {
    let (ip, len) = s.split_once('/')?;
    let len = len.parse().ok().filter(|l| *l <= 32)?;
    Some(Ipv4Cidr::new(ip.parse().ok()?, len))
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn led_task(
    iface: Iface<'static>,
    mut net: Output<'static>,
    mut lock: Output<'static>,
    mut late: Output<'static>,
) -> ! {
    let mut missed = 0;
    loop {
        if iface.is_config_v4_up() {
            net.set_high();
        } else {
            net.toggle();
        }
        lock.set_level(Level::from(ptp::locked()));
        let m = audio::MISSED.load(Ordering::Relaxed);
        late.set_level(Level::from(m != missed));
        if m != missed {
            warn!("{} packets not in time", m.wrapping_sub(missed));
        }
        missed = m;
        Timer::after_millis(500).await;
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        // 8 MHz from the ST-LINK (MCO). The internal oscillator is too
        // inaccurate and noisy for PTP.
        config.rcc.hse = Some(Hse { freq: embassy_stm32::time::Hertz(8_000_000), mode: HseMode::Bypass });
        config.rcc.hsi48 = Some(Default::default()); // RNG clock
        config.rcc.pll1 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div1,
            mul: PllMul::Mul100,      // 800 MHz VCO
            fracn: None,
            divp: Some(PllDiv::Div2), // 400 MHz
            divq: Some(PllDiv::Div8),
            divr: None,
        });
        // 49.152 MHz for SAI1 with the fraction set in audio.rs
        // (constants in dante_core::servo).
        config.rcc.pll3 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div3,
            mul: PllMul::Mul184,
            fracn: None,
            divp: Some(PllDiv::Div10),
            divq: None,
            divr: None,
        });
        config.rcc.mux.sai1sel = mux::Saisel::Pll3P;
        config.rcc.sys = Sysclk::Pll1P; // 400 MHz
        config.rcc.ahb_pre = AHBPrescaler::Div2; // 200 MHz
        config.rcc.apb1_pre = APBPrescaler::Div2; // 100 MHz
        config.rcc.apb2_pre = APBPrescaler::Div2;
        config.rcc.apb3_pre = APBPrescaler::Div2;
        config.rcc.apb4_pre = APBPrescaler::Div2;
        config.rcc.voltage_scale = VoltageScale::Scale1;
    }
    let p = embassy_stm32::init(config);
    // Instructions only: with the data cache on, every DMA buffer would need
    // cache maintenance.
    let mut core = unwrap!(cortex_m::Peripherals::take());
    core.SCB.enable_icache();
    static LOGGER: Logger = Logger;
    // SAFETY: only this thread runs, no interrupt logs.
    unsafe {
        let _ = log::set_logger_racy(&LOGGER);
        log::set_max_level_racy(log::LevelFilter::Info);
    }
    info!("inferno-stm32 {} starting", env!("CARGO_PKG_VERSION"));

    let led_net = Output::new(p.PB0, Level::Low, Speed::Low);
    let led_lock = Output::new(p.PE1, Level::Low, Speed::Low);
    let led_late = Output::new(p.PB14, Level::Low, Speed::Low);

    let mut rng = Rng::new(p.RNG, Irqs);
    let mut seed = [0; 8];
    rng.blocking_fill_bytes(&mut seed);

    let mac = mac_from_uid();
    let mut host = Name::new();
    let _ = core::fmt::write(&mut host, format_args!("inferno-h7-{:02x}{:02x}{:02x}", mac[3], mac[4], mac[5]));
    info!("MAC {=[u8]:02x}, name {}", mac, host.as_str());
    let [m0, m1, m2, m3, m4, m5] = mac;
    let mut device = Device::new(Identity {
        friendly_host: host.clone(),
        factory_host: host.clone(),
        mac,
        device_id: [m0, m1, m2, m3, m4, m5, 0, 0],
        ip: [0; 4],
        netmask: [0; 4],
        gateway: [0; 4],
    });
    let store = storage::load(&mut device);

    let ethernet = unwrap!(Ethernet::new(
        net::queue(),
        p.ETH,
        p.PA1,  // REF_CLK
        p.PA7,  // CRS_DV
        p.PC4,  // RXD0
        p.PC5,  // RXD1
        p.PG13, // TXD0
        p.PB13, // TXD1
        p.PG11, // TX_EN
        mac,
        p.ETH_SMA,
        p.PA2, // MDIO
        p.PC1, // MDC
        Irqs,
    ));
    let (clock, stack, iface, runner) = net::start(ethernet, u64::from_le_bytes(seed));
    ptp::init(&clock);
    audio::init(audio::Pins { sck: Flex::new(p.PE5), fs: Flex::new(p.PE4), sd_out: Flex::new(p.PE6), sd_in: Flex::new(p.PE3) });

    let fixed = STATIC_IP.and_then(parse_cidr);
    if STATIC_IP.is_some() && fixed.is_none() {
        warn!("INFERNO_IP is not of the form 192.168.1.50/24: using DHCP");
    }
    match fixed {
        Some(a) => {
            unwrap!(iface.add_ip_addr(a.into()));
        }
        None => {
            unwrap!(stack.set_hostname(&host).ok());
            unwrap!(iface.set_dhcpv4(Some(DhcpConfig::default())).ok());
        }
    }

    spawner.spawn(unwrap!(net_task(runner)));
    spawner.spawn(unwrap!(led_task(iface, led_net, led_lock, led_late)));
    spawner.spawn(unwrap!(audio::clock_task()));

    iface.wait_link_up().await;
    if with_timeout(DHCP_WAIT, iface.wait_config_v4_up()).await.is_err() {
        // Link-local, as other Dante devices do. The address comes from the
        // unique MAC; we do not probe whether it is taken.
        let ip = Ipv4Addr::new(169, 254, mac[4].clamp(1, 254), mac[5].clamp(1, 254));
        warn!("no DHCP server");
        unwrap!(iface.set_dhcpv4(None).ok());
        unwrap!(iface.add_ip_addr(Ipv4Cidr::new(ip, 16).into()));
    }
    let address = loop {
        if let Some(a) = net::address(&iface) {
            break a;
        }
        iface.wait_config_v4_up().await;
    };
    let ip = address.address();
    info!("IP address {}", address);
    device.id.ip = ip.octets();
    device.id.netmask = address.netmask().octets();
    device.id.gateway = iface.dhcpv4_lease().and_then(|l| l.router).map_or([0; 4], |g| g.octets());
    // For the switches; the MAC itself accepts all multicast. PTP joins its own.
    for g in [mdns::GROUP, info_mcast::INFO_GROUP] {
        if iface.join_multicast_group(Ipv4Addr::from(g)).is_err() {
            warn!("joining a multicast group failed");
        }
    }

    static DEVICE: StaticCell<RefCell<Device>> = StaticCell::new();
    let dev: &'static RefCell<Device> = DEVICE.init(RefCell::new(device));
    spawner.spawn(unwrap!(ptp::task(stack, iface, clock, mac, u64::from_le_bytes(seed))));
    spawner.spawn(unwrap!(storage::task(store, dev)));
    spawner.spawn(unwrap!(control::servers_task(stack, dev)));
    spawner.spawn(unwrap!(control::info_task(stack, dev)));
    spawner.spawn(unwrap!(control::mdns_task(stack, dev)));
    spawner.spawn(unwrap!(control::subscriber_task(stack, dev)));
    for slot in 0..MAX_TX_FLOWS {
        spawner.spawn(unwrap!(flows::tx_task(stack, dev, slot)));
    }
    for slot in 0..MAX_RX_FLOWS {
        spawner.spawn(unwrap!(flows::rx_task(stack, dev, slot)));
    }

    // Our address is in every advertisement and flow: start over if DHCP
    // gives us another one.
    loop {
        Timer::after_secs(1).await;
        if let Some(a) = net::address(&iface)
            && a.address() != ip
        {
            warn!("IP address changed to {}: restarting", a);
            Timer::after_millis(100).await;
            cortex_m::peripheral::SCB::sys_reset();
        }
    }
}
