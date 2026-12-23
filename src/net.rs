//! Ethernet and the IP stack.

use defmt::{unwrap, warn};
use embassy_net::iface::Iface;
use embassy_net::wire::{IpCidr, Ipv4Cidr};
use embassy_net::{Runner, Stack, StackStorage, StaticPool};
use embassy_stm32::eth::{Ethernet, GenericPhy, PacketQueue, Sma, StationManagement};
use embassy_stm32::peripherals::{ETH, ETH_SMA};
use static_cell::{ConstStaticCell, StaticCell};
use statime_stm32h7::PtpClock;

use crate::flows::SOCKETS as FLOW_SOCKETS;

pub type Device = Ethernet<'static, ETH, GenericPhy<Sma<'static, ETH_SMA>>>;

pub const TX_DESCRIPTORS: usize = 16;
/// Two per frame: the second one holds the timestamp.
pub const RX_DESCRIPTORS: usize = 32;
/// Every descriptor may hold a buffer; the rest is for the queues of the
/// sockets, which can hold 16 each but are emptied quickly.
const BUFFERS: usize = TX_DESCRIPTORS + RX_DESCRIPTORS + 64;

// ARC, CMC, flow control, info, mDNS, subscriber, PTP (2)
const _: () = assert!(8 + FLOW_SOCKETS <= embassy_net::config::UDP_SOCKET_COUNT);

/// Memory of the DMA descriptors.
pub fn queue() -> &'static mut PacketQueue<TX_DESCRIPTORS, RX_DESCRIPTORS> {
    static QUEUE: ConstStaticCell<PacketQueue<TX_DESCRIPTORS, RX_DESCRIPTORS>> =
        ConstStaticCell::new(PacketQueue::new());
    QUEUE.take()
}

/// Start the PTP clock and the IP stack. The interface has no address yet.
pub fn start(
    mut device: Device,
    seed: u64,
) -> (PtpClock, Stack<'static>, Iface<'static>, Runner<'static>) {
    advertise_100_full(device.phy_mut().station_management());
    let clock = PtpClock::new(device.start_ptp(Default::default()));

    // Size and alignment have to be multiples of 8 for the DMA.
    static POOL: ConstStaticCell<StaticPool<1520, BUFFERS, 8>> = ConstStaticCell::new(StaticPool::new());
    static STORAGE: StaticCell<StackStorage> = StaticCell::new();
    static DEVICE: StaticCell<Device> = StaticCell::new();
    let (stack, runner) = Stack::new(STORAGE.init(StackStorage::new()), POOL.take(), seed);
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(device)));
    (clock, stack, iface, runner)
}

pub fn address(iface: &Iface<'_>) -> Option<Ipv4Cidr> {
    let IpCidr::V4(address) = iface.ip_addrs().first()?.cidr;
    Some(address)
}

/// Let the PHY offer only 100 Mbit/s full duplex, which the MAC is fixed to.
/// With another partner the link then stays down instead of losing frames.
fn advertise_100_full(sma: &mut impl StationManagement) {
    // IEEE 802.3 clause 22 registers
    const BCR: u8 = 0;
    const ID1: u8 = 2;
    const ADVERTISE: u8 = 4;
    let Some(addr) = (0..32).find(|&a| sma.smi_read(a, ID1).is_ok_and(|id| id != 0xFFFF)) else {
        warn!("Ethernet PHY not found: link modes not restricted");
        return;
    };
    // Then 100 Mbit/s, autonegotiation on, start it again
    let done = sma
        .smi_write(addr, ADVERTISE, 1 << 8 | 1)
        .and_then(|()| sma.smi_write(addr, BCR, 1 << 13 | 1 << 12 | 1 << 9));
    if done.is_err() {
        warn!("Ethernet PHY does not answer: link modes not restricted");
    }
}
