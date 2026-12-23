//! I2S link to the ROCK 5B, and the media clock.
//!
//! SAI1 is the I2S master: block A sends and makes the clocks, block B
//! receives in step with it. Two circular DMA streams run all the time over
//! [`PLAYBACK`] and [`CAPTURE`]. The network code reads and writes these
//! buffers directly; they are the jitter buffers.
//!
//! Frames on the wire are counted (`wire`). The clock task tunes PLL3 so that
//! they stay in step with PTP time; `media time = wire - base`. That way no
//! resampling is needed, but the ROCK has to be the clock slave.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering, fence};

use critical_section::Mutex;
use dante_core::audio::{ns_to_samples, peak_code};
use dante_core::servo::{Servo, fracn};
use dante_core::{RX_CHANNELS, SAMPLE_RATE, TX_CHANNELS};
use defmt::{info, warn};
use embassy_stm32::gpio::{AfType, AnyPin, Flex, OutputType, Pull, Speed};
use embassy_stm32::pac::dma::vals::{Dir, Pl, Size};
use embassy_stm32::pac::sai::vals::*;
use embassy_stm32::pac::{DMA1, DMAMUX1, RCC, SAI1};
use embassy_stm32::Peri;
use embassy_time::{Instant, Timer};

use crate::{eth, ptp};

/// Frames in each buffer (85 ms).
pub const FRAMES: usize = 4096;
const WORDS: usize = FRAMES * 2;
/// Frames that must stay free ahead of the playback position: the clock task
/// silences what was played, up to a few milliseconds late.
const FAR_GUARD: usize = 512;
/// Frames next to the playback position that the SAI may already have.
const NEAR_GUARD: usize = 16;

/// Left-aligned samples, left and right interleaved.
type Buffer = [AtomicU32; WORDS];
/// From the network to the ROCK.
static PLAYBACK: Buffer = [const { AtomicU32::new(0) }; WORDS];
/// From the ROCK to the network.
static CAPTURE: Buffer = [const { AtomicU32::new(0) }; WORDS];

/// Packets that came too late (or too early) to be played.
pub static MISSED: AtomicU32 = AtomicU32::new(0);

const PLAY: usize = 0; // SAI block and DMA stream numbers
const CAPT: usize = 1;
const DMAREQ_SAI1_A: u8 = 87;
const DMAREQ_SAI1_B: u8 = 88;
/// PLL number in the register arrays (PLL3)
const PLL3: usize = 2;

#[derive(Clone, Copy)]
struct Position {
    /// Frames since the start, wrapping. A multiple of FRAMES is at index 0.
    wire: u32,
    /// Wire position of media time 0. None: not synchronised yet.
    base: Option<u32>,
}

static POSITION: Mutex<Cell<Position>> = Mutex::new(Cell::new(Position { wire: 0, base: None }));

/// Frames captured so far, half a frame more?, and PTP time, all at once.
/// Has to be called at least every 85 ms to notice every turn of the buffer.
fn snapshot() -> (Position, bool, u64) {
    critical_section::with(|cs| {
        let left = DMA1.st(CAPT).ndtr().read().ndt() as usize;
        let ns = eth::clock::now();
        let word = (WORDS - left) % WORDS;
        let cell = POSITION.borrow(cs);
        let mut p = cell.get();
        let moved = (word / 2 + FRAMES - p.wire as usize % FRAMES) % FRAMES;
        p.wire = p.wire.wrapping_add(moved as u32);
        cell.set(p);
        (p, word % 2 == 1, ns)
    })
}

fn set_base(base: Option<u32>) {
    critical_section::with(|cs| {
        let cell = POSITION.borrow(cs);
        cell.set(Position { base, ..cell.get() });
    });
}

/// Media time of the frame on the wire (samples since the PTP epoch).
/// None while there is no synchronisation.
pub fn media_now() -> Option<u64> {
    let (p, _, ns) = snapshot();
    let ptp = ns_to_samples(ns);
    let ahead = p.wire.wrapping_sub(p.base?).wrapping_sub(ptp as u32) as i32;
    Some(ptp.saturating_add_signed(ahead as i64))
}

fn index(ts: u32) -> Option<usize> {
    let base = critical_section::with(|cs| POSITION.borrow(cs).get().base)?;
    Some(ts.wrapping_add(base) as usize % FRAMES)
}

/// Read captured frames from media time `ts` on. `f` gets the frame number
/// and the samples of both channels.
pub fn capture(ts: u64, frames: usize, mut f: impl FnMut(usize, [i32; TX_CHANNELS])) {
    let Some(start) = index(ts as u32) else { return };
    fence(Ordering::Acquire);
    for i in 0..frames {
        let at = (start + i) % FRAMES * 2;
        f(i, core::array::from_fn(|ch| CAPTURE[at + ch].load(Ordering::Relaxed) as i32));
    }
}

/// Write received samples to be played from media time `ts` on.
/// `sample(frame, slot)` gives them, `map` has the slot of each channel.
/// Returns false if none could be played.
pub fn play(
    ts: u32,
    now: u32,
    frames: usize,
    map: &[Option<u8>; RX_CHANNELS],
    sample: impl Fn(usize, usize) -> i32,
) -> bool {
    let ahead = ts.wrapping_sub(now) as i32;
    let window = dante_core::audio::accept_window(ahead, frames, FRAMES - FAR_GUARD, NEAR_GUARD);
    let (Some(skip), Some(start)) = (window, index(ts)) else {
        return false;
    };
    for i in skip..frames {
        let at = (start + i) % FRAMES * 2;
        for (ch, slot) in map.iter().enumerate() {
            if let Some(slot) = slot {
                PLAYBACK[at + ch].store(sample(i, *slot as usize) as u32, Ordering::Relaxed);
            }
        }
    }
    fence(Ordering::Release);
    true
}

fn silence() {
    for w in &PLAYBACK {
        w.store(0, Ordering::Relaxed);
    }
}

// --- levels ---

static PEAKS: [AtomicU32; TX_CHANNELS + RX_CHANNELS] = [const { AtomicU32::new(0) }; TX_CHANNELS + RX_CHANNELS];

/// Highest levels since the last call: (sent to, received from the network).
pub fn take_peaks() -> ([u8; TX_CHANNELS], [u8; RX_CHANNELS]) {
    let take = |i: usize| peak_code(PEAKS[i].swap(0, Ordering::Relaxed));
    (core::array::from_fn(take), core::array::from_fn(|i| take(TX_CHANNELS + i)))
}

fn peak(i: usize, sample: u32) {
    PEAKS[i].fetch_max((sample as i32).unsigned_abs(), Ordering::Relaxed);
}

// --- hardware ---

/// SAI1 pins, all alternate function 6.
pub struct Pins {
    /// PE5, PE4, PE6
    pub sck: Peri<'static, AnyPin>,
    pub fs: Peri<'static, AnyPin>,
    pub sd_out: Peri<'static, AnyPin>,
    /// PE3
    pub sd_in: Peri<'static, AnyPin>,
}

fn set_pll(ppm: f64) {
    let f = fracn(ppm);
    if RCC.pllfracr(PLL3).read().fracn() == f && RCC.pllcfgr().read().pllfracen(PLL3) {
        return;
    }
    critical_section::with(|_| {
        // The new value is taken over when FRACEN goes from 0 to 1.
        RCC.pllcfgr().modify(|w| w.set_pllfracen(PLL3, false));
        cortex_m::asm::delay(1000); // at least 3 cycles of 2.67 MHz
        RCC.pllfracr(PLL3).write(|w| w.set_fracn(f));
        RCC.pllcfgr().modify(|w| w.set_pllfracen(PLL3, true));
    });
}

/// Set up SAI1 and start. PLL3_P must be selected as its clock.
pub fn init(pins: Pins) {
    for p in [pins.sck, pins.fs, pins.sd_out] {
        let mut p = Flex::new(p);
        p.set_as_af_unchecked(6, AfType::output(OutputType::PushPull, Speed::Medium));
        core::mem::forget(p); // dropping it would disconnect the pin
    }
    let mut p = Flex::new(pins.sd_in);
    p.set_as_af_unchecked(6, AfType::input(Pull::Down)); // silence if not connected
    core::mem::forget(p);

    critical_section::with(|_| {
        RCC.ahb1enr().modify(|w| w.set_dma1en(true));
        RCC.apb2enr().modify(|w| w.set_sai1en(true));
        RCC.apb2enr().read();
        RCC.apb2rstr().modify(|w| w.set_sai1rst(true));
        RCC.apb2rstr().modify(|w| w.set_sai1rst(false));
    });
    set_pll(0.0);
    start();
}

fn start() {
    // Stop everything
    for n in [PLAY, CAPT] {
        let ch = SAI1.ch(n);
        ch.cr1().modify(|w| {
            w.set_saien(false);
            w.set_dmaen(false);
        });
        let st = DMA1.st(n);
        st.cr().modify(|w| w.set_en(false));
        while st.cr().read().en() {}
    }
    // Block B stops at the end of a frame, which needs the clock of A
    // (stopping, too): give both the time of two frames.
    cortex_m::asm::delay(20_000);
    critical_section::with(|cs| {
        let cell = POSITION.borrow(cs);
        // The buffer starts again at index 0.
        cell.set(Position { wire: 0, base: None });
    });
    silence();
    fence(Ordering::SeqCst);

    for (n, request, buffer, dir) in [
        (PLAY, DMAREQ_SAI1_A, &PLAYBACK, Dir::MEMORY_TO_PERIPHERAL),
        (CAPT, DMAREQ_SAI1_B, &CAPTURE, Dir::PERIPHERAL_TO_MEMORY),
    ] {
        let st = DMA1.st(n);
        DMA1.ifcr(0).write(|w| {
            w.set_feif(n, true);
            w.set_dmeif(n, true);
            w.set_teif(n, true);
            w.set_htif(n, true);
            w.set_tcif(n, true);
        });
        DMAMUX1.ccr(n).write(|w| w.set_dmareq_id(request));
        st.par().write_value(SAI1.ch(n).dr().as_ptr() as u32);
        st.m0ar().write_value(buffer.as_ptr() as u32);
        st.ndtr().write(|w| w.set_ndt(WORDS as u16));
        st.cr().write(|w| {
            w.set_dir(dir);
            w.set_circ(true);
            w.set_minc(true);
            w.set_psize(Size::BITS32);
            w.set_msize(Size::BITS32);
            w.set_pl(Pl::VERY_HIGH);
        });
        st.cr().modify(|w| w.set_en(true));
    }

    for (n, mode, sync) in
        [(PLAY, Mode::MASTER_TX, Syncen::ASYNCHRONOUS), (CAPT, Mode::SLAVE_RX, Syncen::INTERNAL)]
    {
        let ch = SAI1.ch(n);
        ch.cr2().write(|w| w.set_fflush(true));
        ch.clrfr().write(|w| {
            w.set_covrudr(true);
            w.set_cwckcfg(true);
            w.set_cafsdet(true);
            w.set_clfsdet(true);
        });
        // I2S: data changes on the falling edge of SCK, one clock after LRCK.
        // 64 clocks per frame, left channel while LRCK is low.
        ch.cr1().write(|w| {
            w.set_mode(mode);
            w.set_syncen(sync);
            w.set_prtcfg(Prtcfg::FREE);
            w.set_ds(Ds::BIT32);
            w.set_ckstr(Ckstr::RISING_EDGE);
            w.set_mckdiv(Mckdiv::DIV4); // 49.152 MHz / 4 = 256 * 48 kHz
        });
        ch.cr2().write(|w| w.set_fth(if n == PLAY { Fth::QUARTER2 } else { Fth::EMPTY }));
        ch.frcr().write(|w| {
            w.set_frl(63);
            w.set_fsall(31);
            w.set_fsdef(true);
            w.set_fspol(Fspol::FALLING_EDGE);
            w.set_fsoff(Fsoff::BEFORE_FIRST);
        });
        ch.slotr().write(|w| {
            w.set_nbslot(1);
            w.set_slotsz(Slotsz::BIT32);
            w.set_sloten(Sloten::from_bits(0b11));
        });
        ch.cr1().modify(|w| w.set_dmaen(true));
    }
    // The transmitter needs data before it starts.
    let t = Instant::now();
    while SAI1.ch(PLAY).sr().read().flvl() == Flvl::EMPTY {
        if t.elapsed().as_millis() > 10 {
            warn!("SAI: no data from DMA");
            break;
        }
    }
    // Slave first, so that both begin with the same frame.
    SAI1.ch(CAPT).cr1().modify(|w| w.set_saien(true));
    SAI1.ch(PLAY).cr1().modify(|w| w.set_saien(true));
}

/// A FIFO ran over or empty, or the DMA stopped: the two directions may no
/// longer be aligned.
fn failed() -> bool {
    [PLAY, CAPT].iter().any(|&n| {
        let s = SAI1.ch(n).sr().read();
        s.ovrudr() || s.wckcfg() == Wckcfg::WRONG || !DMA1.st(n).cr().read().en()
    })
}

/// Phase readings per correction of the PLL.
const READINGS: u32 = 100;
/// Deviation (in samples) beyond which we start over instead of slewing.
const MAX_ERROR: f64 = 24.0;

#[embassy_executor::task]
pub async fn clock_task() -> ! {
    let mut servo = Servo::new();
    let mut done = snapshot().0.wire;
    let (mut sum, mut count, mut since) = (0.0f64, 0u32, Instant::now());
    let mut reports = 0u32;
    loop {
        // Not a whole number of samples: the readings then fall on all
        // phases of the sample clock, and the average resolves fractions.
        Timer::after_micros(983).await;

        if failed() {
            warn!("I2S error, restarting");
            start();
            servo.reset();
            (sum, count, done) = (0.0, 0, 0);
            continue;
        }

        let (p, half, ns) = snapshot();
        for i in 0..p.wire.wrapping_sub(done).min(FRAMES as u32) {
            let at = done.wrapping_add(i) as usize % FRAMES * 2;
            for ch in 0..TX_CHANNELS {
                peak(ch, CAPTURE[at + ch].load(Ordering::Relaxed));
            }
            for ch in 0..RX_CHANNELS {
                // Played: silence it, in case nothing new arrives.
                peak(TX_CHANNELS + ch, PLAYBACK[at + ch].swap(0, Ordering::Relaxed));
            }
        }
        done = p.wire;

        let samples = ns_to_samples(ns);
        let Some(base) = p.base else {
            if ptp::locked() {
                set_base(Some(p.wire.wrapping_sub(samples as u32)));
                silence();
                servo.reset();
                (sum, count, since) = (0.0, 0, Instant::now());
                info!("I2S synchronised with PTP");
            }
            continue;
        };
        let frac = (ns % 1_000_000_000 * SAMPLE_RATE as u64 % 1_000_000_000) as f64 * 1e-9;
        let whole = p.wire.wrapping_sub(base).wrapping_sub(samples as u32) as i32;
        sum += whole as f64 + if half { 0.5 } else { 0.0 } - frac;
        count += 1;
        if count < READINGS {
            continue;
        }
        let error = sum / count as f64;
        let dt = since.elapsed().as_micros() as f64 * 1e-6;
        (sum, count, since) = (0.0, 0, Instant::now());
        if error.abs() > MAX_ERROR {
            // The PTP clock was stepped.
            warn!("I2S is {} samples off, synchronising again", error as f32);
            set_base(None);
            continue;
        }
        let us = error * 1e6 / SAMPLE_RATE as f64;
        let ppm = ptp::ppm() + servo.update(us, dt);
        set_pll(ppm);
        reports += 1;
        if reports.is_multiple_of(100) {
            info!("clock: PTP {} ppm, I2S {} ppm, phase {} us", ptp::ppm() as f32, ppm as f32, us as f32);
        }
    }
}
