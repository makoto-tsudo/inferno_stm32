//! Ethernet driver with PTP hardware timestamps.
//!
//! Follows embassy-stm32's driver for the same MAC (`eth/v2`, MIT OR
//! Apache-2.0), which has no support for timestamps. Differences:
//!
//! - Every received frame is timestamped, and frames sent for PTP are.
//! - PTP frames bypass the IP stack in both directions: received ones go to
//!   [`PTP_RX`] with their timestamp, and [`send_ptp`] sends one.

use core::cell::Cell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{Ordering, fence};
use core::task::Context;

use defmt::{info, warn};
use embassy_net_driver::{Capabilities, Driver, HardwareAddress, LinkState};
use embassy_stm32::eth::{GenericPhy, Phy, Sma, StationManagement};
use embassy_stm32::gpio::{AfType, AnyPin, Flex, OutputType, Speed};
use embassy_stm32::interrupt::{self, InterruptExt};
use embassy_stm32::pac::syscfg::vals::EthSelPhy;
use embassy_stm32::pac::{ETH, RCC, SYSCFG};
use embassy_stm32::peripherals::ETH_SMA;
use embassy_stm32::Peri;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::waitqueue::AtomicWaker;
use static_cell::ConstStaticCell;

/// Two descriptors per frame: a second one holds the timestamp.
const RX_COUNT: usize = 32;
const TX_COUNT: usize = 16;
const RX_SIZE: usize = 1536;
const TX_SIZE: usize = 1520; // multiple of 8
const MTU: usize = 1514;

/// Nanoseconds of the PTP clock.
pub type PtpTime = u64;

/// Holds every PTPv1 message we have to deal with (at most 124 bytes).
pub type PtpPayload = heapless::Vec<u8, 256>;

pub struct PtpRx {
    /// Port 319 (event message, timestamp matters), otherwise 320.
    pub event: bool,
    pub time: PtpTime,
    pub data: PtpPayload,
}

struct PtpTx {
    event: Option<u8>,
    data: PtpPayload,
}

pub static PTP_RX: Channel<CriticalSectionRawMutex, PtpRx, 16> = Channel::new();
/// Tag given to [`send_ptp`] and when the frame left.
pub static PTP_SENT: Channel<CriticalSectionRawMutex, (u8, PtpTime), 4> = Channel::new();
/// As master we answer a request of every slave, which may come together.
static PTP_TX: Channel<CriticalSectionRawMutex, PtpTx, 16> = Channel::new();
static LOCAL_IP: CriticalSectionMutex<Cell<[u8; 4]>> = CriticalSectionMutex::new(Cell::new([0; 4]));

static WAKER: AtomicWaker = AtomicWaker::new();

const PTP_GROUP: [u8; 4] = [224, 0, 1, 129];
const PTP_EVENT_PORT: u16 = 319;
const PTP_GENERAL_PORT: u16 = 320;

pub fn set_local_ip(ip: [u8; 4]) {
    LOCAL_IP.lock(|c| c.set(ip));
}

/// Multicast a PTP message. Event messages carry a tag, which comes back in
/// [`PTP_SENT`] with the time. Returns false if the queue is full.
pub fn send_ptp(event: Option<u8>, data: &[u8]) -> bool {
    let Ok(data) = PtpPayload::from_slice(data) else {
        return false;
    };
    let ok = PTP_TX.try_send(PtpTx { event, data }).is_ok();
    WAKER.wake();
    ok
}

pub struct InterruptHandler;

impl interrupt::typelevel::Handler<interrupt::typelevel::ETH> for InterruptHandler {
    unsafe fn on_interrupt() {
        ETH.ethernet_dma().dmacsr().write(|w| {
            w.set_ti(true);
            w.set_ri(true);
            w.set_nis(true);
        });
        // Let the write take effect, or the interrupt fires again.
        ETH.ethernet_dma().dmacsr().read();
        ETH.ethernet_dma().dmacsr().read();
        WAKER.wake();
    }
}

// --- PTP clock ---

pub mod clock {
    //! The MAC's clock. It counts in steps of 10 ns, on average every second
    //! cycle of the 200 MHz HCLK; the "addend" tunes that average.

    use super::*;

    const STEP_NS: u8 = 10;
    const ADDEND: u32 = 0x8000_0000;

    pub(super) fn init() {
        let mac = ETH.ethernet_mac();
        mac.mactscr().write(|w| {
            w.set_tsena(true);
            w.set_tsenall(true); // PTPv1 frames too, which the MAC does not recognise
            w.set_tsctrlssr(true); // sub-second register counts nanoseconds
            w.set_tscfupdt(true);
        });
        mac.macssir().write(|w| w.set_ssinc(STEP_NS));
        set_addend(ADDEND);
        set(0);
    }

    fn set_addend(v: u32) {
        let mac = ETH.ethernet_mac();
        while mac.mactscr().read().tsaddreg() {}
        mac.mactsar().write(|w| w.set_tsar(v));
        mac.mactscr().modify(|w| w.set_tsaddreg(true));
    }

    fn set(ns: PtpTime) {
        let mac = ETH.ethernet_mac();
        while mac.mactscr().read().tsinit() {}
        mac.macstsur().write(|w| w.set_tss((ns / 1_000_000_000) as u32));
        mac.macstnur().write(|w| w.set_tsss((ns % 1_000_000_000) as u32));
        mac.mactscr().modify(|w| w.set_tsinit(true));
        while mac.mactscr().read().tsinit() {}
    }

    pub fn now() -> PtpTime {
        let mac = ETH.ethernet_mac();
        critical_section::with(|_| {
            loop {
                let s = mac.macstsr().read().tss();
                let ns = mac.macstnr().read().tsss();
                if s == mac.macstsr().read().tss() {
                    return s as u64 * 1_000_000_000 + ns as u64;
                }
            }
        })
    }

    pub fn step(offset_ns: i64) {
        critical_section::with(|_| set(now().saturating_add_signed(offset_ns)));
    }

    /// Run `ppm` faster than the crystal.
    pub fn set_ppm(ppm: f64) {
        let v = ADDEND as f64 * (1.0 + ppm.clamp(-1000.0, 1000.0) * 1e-6);
        critical_section::with(|_| set_addend(v as u32));
    }
}

// --- descriptors ---

type Descriptor = [u32; 4];

const OWN: u32 = 1 << 31;
const CONTEXT: u32 = 1 << 30;
const FIRST_LAST: u32 = 3 << 28;
// Receive
const R3_IOC: u32 = 1 << 30;
const R3_BUF1_VALID: u32 = 1 << 24;
const R3_RDES1_VALID: u32 = 1 << 26;
const R3_ERROR: u32 = 1 << 15;
const R3_LENGTH: u32 = 0x7FFF;
const R1_TIMESTAMP: u32 = 1 << 14;
// Transmit
const T2_IOC: u32 = 1 << 31;
const T2_TIMESTAMP: u32 = 1 << 30;
const T3_HAS_TIMESTAMP: u32 = 1 << 17;

fn get(d: &Descriptor, i: usize) -> u32 {
    // SAFETY: valid reference; volatile because the DMA writes it.
    unsafe { read_volatile(&d[i]) }
}

fn put(d: &mut Descriptor, i: usize, v: u32) {
    // SAFETY: valid reference; volatile because the DMA reads it.
    unsafe { write_volatile(&mut d[i], v) }
}

#[repr(C, align(8))]
struct Buffer<const N: usize>([u8; N]);

#[repr(C, align(16))]
struct Ring<const N: usize>([Descriptor; N]);

impl<const N: usize> Ring<N> {
    fn start(&self) -> u32 {
        self.0.as_ptr() as u32
    }
    /// Just past the last descriptor. As tail pointer this never matches the
    /// current descriptor, so only the OWN bits stop the DMA.
    fn end(&self) -> u32 {
        self.start() + size_of::<[Descriptor; N]>() as u32
    }
}

struct Rx {
    ring: &'static mut Ring<RX_COUNT>,
    buf: &'static mut [Buffer<RX_SIZE>; RX_COUNT],
    at: usize,
}

impl Rx {
    fn give(&mut self, i: usize) {
        let d = &mut self.ring.0[i];
        put(d, 0, self.buf[i].0.as_ptr() as u32);
        put(d, 1, 0);
        put(d, 2, 0);
        fence(Ordering::SeqCst);
        put(d, 3, OWN | R3_IOC | R3_BUF1_VALID);
    }

    fn pop(&mut self) {
        self.give(self.at);
        self.at = (self.at + 1) % RX_COUNT;
        fence(Ordering::SeqCst);
        ETH.ethernet_dma().dmacrx_dtpr().write(|w| w.0 = self.ring.end());
    }

    /// Frame for the IP stack, if there is one. Handles PTP frames.
    fn poll(&mut self, cx: &mut Context) -> Option<usize> {
        loop {
            let d = &self.ring.0[self.at];
            let d3 = get(d, 3);
            if d3 & OWN != 0 {
                return None;
            }
            fence(Ordering::SeqCst);
            // Damaged frame, or the timestamp of a frame already handled
            if d3 & CONTEXT != 0 || d3 & R3_ERROR != 0 || d3 & FIRST_LAST != FIRST_LAST {
                self.pop();
                continue;
            }
            let len = ((d3 & R3_LENGTH) as usize).min(RX_SIZE);
            let Some((event, data)) = ptp_payload(&self.buf[self.at].0[..len]) else {
                return Some(len);
            };
            let mut time = None;
            if d3 & R3_RDES1_VALID != 0 && get(d, 1) & R1_TIMESTAMP != 0 {
                let c = &self.ring.0[(self.at + 1) % RX_COUNT];
                let c3 = get(c, 3);
                if c3 & OWN != 0 {
                    // Written right after the frame: look again.
                    cx.waker().wake_by_ref();
                    return None;
                }
                fence(Ordering::SeqCst);
                let (ns, s) = (get(c, 0), get(c, 1));
                if c3 & CONTEXT != 0 && ns < 1_000_000_000 {
                    time = Some(s as u64 * 1_000_000_000 + ns as u64);
                }
            }
            match (time, PtpPayload::from_slice(data)) {
                (None, _) if event => warn!("PTP event message without timestamp"),
                (time, Ok(data)) => {
                    if PTP_RX.try_send(PtpRx { event, time: time.unwrap_or(0), data }).is_err() {
                        warn!("PTP message dropped");
                    }
                }
                _ => {} // too long: not a message we need
            }
            self.pop();
        }
    }
}

/// PTP over UDP/IPv4 to the default domain: (event port?, payload).
fn ptp_payload(f: &[u8]) -> Option<(bool, &[u8])> {
    let ip = f.get(14..)?;
    if f[12..14] != [0x08, 0x00] || ip.len() < 28 || ip[0] >> 4 != 4 || ip[9] != 17 || ip[16..20] != PTP_GROUP {
        return None;
    }
    let udp = ip.get((ip[0] & 15) as usize * 4..)?;
    let port = u16::from_be_bytes([*udp.get(2)?, *udp.get(3)?]);
    if !matches!(port, PTP_EVENT_PORT | PTP_GENERAL_PORT) {
        return None;
    }
    let len = u16::from_be_bytes([*udp.get(4)?, *udp.get(5)?]) as usize;
    Some((port == PTP_EVENT_PORT, udp.get(8..len)?))
}

struct Tx {
    ring: &'static mut Ring<TX_COUNT>,
    buf: &'static mut [Buffer<TX_SIZE>; TX_COUNT],
    at: usize,
    /// PTP event message in this slot: its tag, until the time is read.
    tags: [Option<u8>; TX_COUNT],
}

impl Tx {
    fn available(&self) -> bool {
        get(&self.ring.0[self.at], 3) & OWN == 0 && self.tags[self.at].is_none()
    }

    fn send(&mut self, len: usize, tag: Option<u8>) {
        let i = self.at;
        self.tags[i] = tag;
        let d = &mut self.ring.0[i];
        put(d, 0, self.buf[i].0.as_ptr() as u32);
        put(d, 1, 0);
        put(d, 2, len as u32 | T2_IOC | if tag.is_some() { T2_TIMESTAMP } else { 0 });
        fence(Ordering::SeqCst);
        put(d, 3, OWN | FIRST_LAST | len as u32);
        fence(Ordering::SeqCst);
        ETH.ethernet_dma().dmactx_dtpr().write(|w| w.0 = self.ring.end());
        self.at = (i + 1) % TX_COUNT;
    }

    /// Report timestamps, and send what the PTP task queued.
    fn service_ptp(&mut self, mac: &[u8; 6]) {
        for (d, tag) in self.ring.0.iter().zip(&mut self.tags) {
            let d3 = get(d, 3);
            if d3 & OWN == 0
                && let Some(t) = tag.take()
            {
                fence(Ordering::SeqCst);
                if d3 & T3_HAS_TIMESTAMP != 0 {
                    let time = get(d, 1) as u64 * 1_000_000_000 + get(d, 0) as u64;
                    let _ = PTP_SENT.try_send((t, time));
                } else {
                    warn!("no transmit timestamp");
                }
            }
        }
        while self.available()
            && let Ok(m) = PTP_TX.try_receive()
        {
            let len = ptp_frame(&mut self.buf[self.at].0, mac, &m);
            self.send(len, m.event);
        }
    }
}

fn ptp_frame(out: &mut [u8; TX_SIZE], mac: &[u8; 6], m: &PtpTx) -> usize {
    let n = m.data.len();
    let port = if m.event.is_some() { PTP_EVENT_PORT } else { PTP_GENERAL_PORT }.to_be_bytes();
    out[..14].copy_from_slice(&[
        0x01, 0x00, 0x5e, 0x00, 0x01, 0x81, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], 0x08, 0x00,
    ]);
    let ip = &mut out[14..34];
    ip.fill(0);
    ip[0] = 0x45;
    ip[1] = 0xE0; // DSCP CS7, as Dante uses for PTP events
    ip[2..4].copy_from_slice(&((28 + n) as u16).to_be_bytes());
    ip[6] = 0x40; // don't fragment
    ip[8] = 1; // stay on this network
    ip[9] = 17;
    ip[12..16].copy_from_slice(&LOCAL_IP.lock(Cell::get));
    ip[16..20].copy_from_slice(&PTP_GROUP);
    let mut sum: u32 = ip.chunks(2).map(|c| u16::from_be_bytes([c[0], c[1]]) as u32).sum();
    sum = (sum & 0xFFFF) + (sum >> 16);
    sum = (sum & 0xFFFF) + (sum >> 16);
    ip[10..12].copy_from_slice(&(!(sum as u16)).to_be_bytes());
    out[34..36].copy_from_slice(&port);
    out[36..38].copy_from_slice(&port);
    out[38..40].copy_from_slice(&((8 + n) as u16).to_be_bytes());
    out[40..42].fill(0); // no UDP checksum
    out[42..42 + n].copy_from_slice(&m.data);
    // Short frames are padded by the MAC.
    42 + n
}

// --- driver ---

pub struct Pins {
    /// REF_CLK, CRS_DV, RXD0, RXD1, TXD0, TXD1, TX_EN
    pub rmii: [Peri<'static, AnyPin>; 7],
}

pub struct Ethernet {
    rx: Rx,
    tx: Tx,
    phy: GenericPhy<Sma<'static, ETH_SMA>>,
    mac: [u8; 6],
}

impl Ethernet {
    pub fn new(
        _irq: impl interrupt::typelevel::Binding<interrupt::typelevel::ETH, InterruptHandler>,
        pins: Pins,
        sma: Sma<'static, ETH_SMA>,
        mac_addr: [u8; 6],
    ) -> Self {
        static RX_RING: ConstStaticCell<Ring<RX_COUNT>> = ConstStaticCell::new(Ring([[0; 4]; RX_COUNT]));
        static TX_RING: ConstStaticCell<Ring<TX_COUNT>> = ConstStaticCell::new(Ring([[0; 4]; TX_COUNT]));
        static RX_BUF: ConstStaticCell<[Buffer<RX_SIZE>; RX_COUNT]> =
            ConstStaticCell::new([const { Buffer([0; RX_SIZE]) }; RX_COUNT]);
        static TX_BUF: ConstStaticCell<[Buffer<TX_SIZE>; TX_COUNT]> =
            ConstStaticCell::new([const { Buffer([0; TX_SIZE]) }; TX_COUNT]);

        for pin in pins.rmii {
            let mut pin = Flex::new(pin);
            pin.set_as_af_unchecked(11, AfType::output(OutputType::PushPull, Speed::VeryHigh));
            core::mem::forget(pin); // dropping it would disconnect the pin
        }
        critical_section::with(|_| {
            RCC.ahb1enr().modify(|w| {
                w.set_ethen(true);
                w.set_ethtxen(true);
                w.set_ethrxen(true);
            });
            RCC.apb4enr().modify(|w| w.set_syscfgen(true));
            SYSCFG.pmcr().modify(|w| w.set_eth_sel_phy(EthSelPhy::RMII));
        });

        let (dma, mac, mtl) = (ETH.ethernet_dma(), ETH.ethernet_mac(), ETH.ethernet_mtl());
        dma.dmamr().modify(|w| w.set_swr(true));
        while dma.dmamr().read().swr() {}

        mac.maccr().modify(|w| {
            w.set_ipg(0b000); // 96 bit times
            w.set_acs(true);
            w.set_fes(true); // 100 Mbit/s
            w.set_dm(true); // full duplex
        });
        mac.macpfr().modify(|w| w.set_pm(true)); // all multicast
        // The write to LR makes both take effect.
        mac.maca0hr().modify(|w| w.set_addrhi(u16::from_le_bytes([mac_addr[4], mac_addr[5]])));
        mac.maca0lr()
            .write(|w| w.set_addrlo(u32::from_le_bytes([mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3]])));
        mac.macqtx_fcr().modify(|w| w.set_pt(0x100));
        // Statistics counters must not interrupt.
        mac.mmc_rx_interrupt_mask().write(|w| {
            w.set_rxcrcerpim(true);
            w.set_rxalgnerpim(true);
            w.set_rxucgpim(true);
            w.set_rxlpiuscim(true);
            w.set_rxlpitrcim(true)
        });
        mac.mmc_tx_interrupt_mask().write(|w| {
            w.set_txscolgpim(true);
            w.set_txmcolgpim(true);
            w.set_txgpktim(true);
            w.set_txlpiuscim(true);
            w.set_txlpitrcim(true);
        });
        mtl.mtlrx_qomr().modify(|w| w.set_rsf(true));
        mtl.mtltx_qomr().modify(|w| w.set_tsf(true));
        dma.dmactx_cr().modify(|w| w.set_txpbl(1));
        dma.dmacrx_cr().modify(|w| {
            w.set_rxpbl(1);
            w.set_rbsz(RX_SIZE as u16);
        });
        clock::init();

        let tx = Tx { ring: TX_RING.take(), buf: TX_BUF.take(), at: 0, tags: [None; TX_COUNT] };
        let mut rx = Rx { ring: RX_RING.take(), buf: RX_BUF.take(), at: 0 };
        for i in 0..RX_COUNT {
            rx.give(i);
        }
        dma.dmactx_dlar().write(|w| w.0 = tx.ring.start());
        dma.dmactx_rlr().write(|w| w.set_tdrl(TX_COUNT as u16 - 1));
        dma.dmactx_dtpr().write(|w| w.0 = tx.ring.start()); // nothing to send
        dma.dmacrx_dlar().write(|w| w.0 = rx.ring.start());
        dma.dmacrx_rlr().write(|w| w.set_rdrl(RX_COUNT as u16 - 1));
        fence(Ordering::SeqCst);

        mac.maccr().modify(|w| {
            w.set_re(true);
            w.set_te(true);
        });
        mtl.mtltx_qomr().modify(|w| w.set_ftq(true));
        dma.dmactx_cr().modify(|w| w.set_st(true));
        dma.dmacrx_cr().modify(|w| w.set_sr(true));
        dma.dmacrx_dtpr().write(|w| w.0 = rx.ring.end());
        dma.dmacier().modify(|w| {
            w.set_nie(true);
            w.set_rie(true);
            w.set_tie(true);
        });

        let mut phy = GenericPhy::new_auto(sma);
        phy.phy_reset();
        phy.phy_init();
        advertise_100_full(phy.station_management());

        interrupt::ETH.unpend();
        // SAFETY: the handler is bound (see `_irq`).
        unsafe { interrupt::ETH.enable() };
        info!("Ethernet ready");
        Self { rx, tx, phy, mac: mac_addr }
    }
}

/// Let the PHY offer only 100 Mbit/s full duplex, which the MAC is fixed to.
/// With another partner the link then stays down instead of losing frames.
fn advertise_100_full(sma: &mut impl StationManagement) {
    // IEEE 802.3 clause 22 registers
    const BCR: u8 = 0;
    const ID1: u8 = 2;
    const ADVERTISE: u8 = 4;
    let Some(addr) = (0..32).find(|&a| sma.smi_read(a, ID1) != 0xFFFF) else {
        warn!("Ethernet PHY not found: link modes not restricted");
        return;
    };
    sma.smi_write(addr, ADVERTISE, 1 << 8 | 1);
    // 100 Mbit/s, autonegotiation on, start it again
    sma.smi_write(addr, BCR, 1 << 13 | 1 << 12 | 1 << 9);
}

impl Driver for Ethernet {
    type RxToken<'a> = RxToken<'a>;
    type TxToken<'a> = TxToken<'a>;

    fn receive(&mut self, cx: &mut Context) -> Option<(RxToken<'_>, TxToken<'_>)> {
        WAKER.register(cx.waker());
        self.tx.service_ptp(&self.mac);
        let len = self.rx.poll(cx)?;
        self.tx.available().then_some((RxToken { rx: &mut self.rx, len }, TxToken { tx: &mut self.tx }))
    }

    fn transmit(&mut self, cx: &mut Context) -> Option<TxToken<'_>> {
        WAKER.register(cx.waker());
        self.tx.available().then_some(TxToken { tx: &mut self.tx })
    }

    fn capabilities(&self) -> Capabilities {
        let mut c = Capabilities::default();
        c.max_transmission_unit = MTU;
        c.max_burst_size = Some(TX_COUNT);
        c
    }

    fn link_state(&mut self, cx: &mut Context) -> LinkState {
        if self.phy.poll_link(cx) { LinkState::Up } else { LinkState::Down }
    }

    fn hardware_address(&self) -> HardwareAddress {
        HardwareAddress::Ethernet(self.mac)
    }
}

pub struct RxToken<'a> {
    rx: &'a mut Rx,
    len: usize,
}

impl embassy_net_driver::RxToken for RxToken<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, f: F) -> R {
        let r = f(&mut self.rx.buf[self.rx.at].0[..self.len]);
        self.rx.pop();
        r
    }
}

pub struct TxToken<'a> {
    tx: &'a mut Tx,
}

impl embassy_net_driver::TxToken for TxToken<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let r = f(&mut self.tx.buf[self.tx.at].0[..len]);
        self.tx.send(len, None);
        r
    }
}
