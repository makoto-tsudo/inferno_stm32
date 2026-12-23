//! Hardware-independent part of inferno-stm32.
//!
//! The packet formats are ported from Inferno (`inferno_aoip`),
//! Copyright (C) 2023-2025 Teodor Woźniak, GPL-3.0-or-later OR
//! AGPL-3.0-or-later. This is an unofficial implementation: it is neither
//! made nor approved by Audinate.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod arc;
pub mod audio;
pub mod cmc;
pub mod device;
pub mod flow_ctl;
pub mod info;
pub mod mdns;
pub mod req_resp;
pub mod servo;
pub mod store;
pub mod wire;

/// Sample rate. The I2S clock tree of the firmware is built for it.
pub const SAMPLE_RATE: u32 = 48_000;
pub const RX_CHANNELS: usize = 2;
pub const TX_CHANNELS: usize = 2;
pub const BITS_PER_SAMPLE: u8 = 24;
pub const PCM_TYPE: u8 = 0x0e;

pub const ARC_PORT: u16 = 4440;
pub const FLOW_CONTROL_PORT: u16 = 4455;
pub const INFO_REQUEST_PORT: u16 = 8700;
pub const CMC_PORT: u16 = 8800;
pub const MDNS_PORT: u16 = 5353;
