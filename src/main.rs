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
mod eth;
mod flows;
mod ptp;
mod storage;

use core::cell::RefCell;
use core::sync::atomic::Ordering;

use dante_core::device::{Device, Identity, MAX_RX_FLOWS, MAX_TX_FLOWS, Name};
use dante_core::{info as info_mcast, mdns};
use defmt::{info, unwrap, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_net::{ConfigV4, DhcpConfig, Ipv4Address, Ipv4Cidr, Stack, StackResources, StaticConfigV4};
use embassy_stm32::eth::Sma;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals::RNG;
use embassy_stm32::rng::Rng;
use embassy_stm32::{Config, bind_interrupts, uid};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use panic_probe as _;
use static_cell::StaticCell;

/// Fixed address, for example `INFERNO_IP=192.168.1.50/24` when building.
/// Default: DHCP, or a link-local address if there is no answer.
const STATIC_IP: Option<&str> = option_env!("INFERNO_IP");
const DHCP_WAIT: Duration = Duration::from_secs(10);

/// DHCP, 3 servers, info, mDNS, subscriber, one per flow; and one spare.
/// Running out panics inside smoltcp.
const SOCKETS: usize = 8 + MAX_RX_FLOWS + MAX_TX_FLOWS;

bind_interrupts!(struct Irqs {
    ETH => eth::InterruptHandler;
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

fn static_config(address: Ipv4Cidr) -> StaticConfigV4 {
    StaticConfigV4 { address, gateway: None, dns_servers: Default::default() }
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, eth::Ethernet>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn led_task(
    stack: Stack<'static>,
    mut net: Output<'static>,
    mut lock: Output<'static>,
    mut late: Output<'static>,
) -> ! {
    let mut missed = 0;
    loop {
        if stack.is_config_up() {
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
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL100,      // 800 MHz VCO
            divp: Some(PllDiv::DIV2), // 400 MHz
            divq: Some(PllDiv::DIV8),
            divr: None,
        });
        // 49.152 MHz for SAI1 with the fraction set in audio.rs
        // (constants in dante_core::servo).
        config.rcc.pll3 = Some(Pll {
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV3,
            mul: PllMul::MUL184,
            divp: Some(PllDiv::DIV10),
            divq: None,
            divr: None,
        });
        config.rcc.mux.sai1sel = mux::Saisel::PLL3_P;
        config.rcc.sys = Sysclk::PLL1_P; // 400 MHz
        config.rcc.ahb_pre = AHBPrescaler::DIV2; // 200 MHz
        config.rcc.apb1_pre = APBPrescaler::DIV2; // 100 MHz
        config.rcc.apb2_pre = APBPrescaler::DIV2;
        config.rcc.apb3_pre = APBPrescaler::DIV2;
        config.rcc.apb4_pre = APBPrescaler::DIV2;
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
    rng.fill_bytes(&mut seed);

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

    let ethernet = eth::Ethernet::new(
        Irqs,
        // REF_CLK, CRS_DV, RXD0, RXD1, TXD0, TXD1, TX_EN
        eth::Pins {
            rmii: [p.PA1.into(), p.PA7.into(), p.PC4.into(), p.PC5.into(), p.PG13.into(), p.PB13.into(), p.PG11.into()],
        },
        Sma::new(p.ETH_SMA, p.PA2, p.PC1),
        mac,
    );
    audio::init(audio::Pins { sck: p.PE5.into(), fs: p.PE4.into(), sd_out: p.PE6.into(), sd_in: p.PE3.into() });

    let fixed = STATIC_IP.and_then(parse_cidr);
    if STATIC_IP.is_some() && fixed.is_none() {
        warn!("INFERNO_IP is not of the form 192.168.1.50/24: using DHCP");
    }
    let mut dhcp = DhcpConfig::default();
    dhcp.hostname = heapless::String::try_from(host.as_str()).ok();
    let mut net_config = embassy_net::Config::default();
    net_config.ipv4 = match fixed {
        Some(a) => ConfigV4::Static(static_config(a)),
        None => ConfigV4::Dhcp(dhcp),
    };
    static RESOURCES: StaticCell<StackResources<SOCKETS>> = StaticCell::new();
    let (stack, runner) =
        embassy_net::new(ethernet, net_config, RESOURCES.init(StackResources::new()), u64::from_le_bytes(seed));

    spawner.spawn(unwrap!(net_task(runner)));
    spawner.spawn(unwrap!(led_task(stack, led_net, led_lock, led_late)));
    spawner.spawn(unwrap!(audio::clock_task()));

    stack.wait_link_up().await;
    if with_timeout(DHCP_WAIT, stack.wait_config_up()).await.is_err() {
        // Link-local, as other Dante devices do. The address comes from the
        // unique MAC; we do not probe whether it is taken.
        let ip = Ipv4Address::new(169, 254, mac[4].clamp(1, 254), mac[5].clamp(1, 254));
        warn!("no DHCP server");
        stack.set_config_v4(ConfigV4::Static(static_config(Ipv4Cidr::new(ip, 16))));
        stack.wait_config_up().await;
    }
    let net = loop {
        if let Some(c) = stack.config_v4() {
            break c;
        }
        stack.wait_config_up().await;
    };
    let ip = net.address.address();
    info!("IP address {}", net.address);
    device.id.ip = ip.octets();
    device.id.netmask = net.address.netmask().octets();
    device.id.gateway = net.gateway.map_or([0; 4], |g| g.octets());
    eth::set_local_ip(ip.octets());
    // For the switches; the MAC itself accepts all multicast.
    for g in [mdns::GROUP, [224, 0, 1, 129], info_mcast::INFO_GROUP] {
        if stack.join_multicast_group(Ipv4Address::from(g)).is_err() {
            warn!("joining a multicast group failed");
        }
    }

    static DEVICE: StaticCell<RefCell<Device>> = StaticCell::new();
    let dev: &'static RefCell<Device> = DEVICE.init(RefCell::new(device));
    spawner.spawn(unwrap!(ptp::task(stack, mac, rng)));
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
        if let Some(c) = stack.config_v4()
            && c.address.address() != ip
        {
            warn!("IP address changed to {}: restarting", c.address);
            Timer::after_millis(100).await;
            cortex_m::peripheral::SCB::sys_reset();
        }
    }
}
