//! Settings in the last two flash sectors (bank 2, see memory.x).
//!
//! Records (`dante_core::store`) are appended; when a sector is full, the
//! other one is erased and used. The newest record is never erased.
//!
//! The driver is our own because audio must go on: embassy-stm32 keeps
//! interrupts off while it erases, which takes a second or more. The program
//! runs from bank 1, which stays readable meanwhile.

use core::cell::RefCell;

use dante_core::device::Device;
use dante_core::store::{self, RECORD_LEN};
use defmt::{info, warn};
use embassy_stm32::pac::FLASH;
use embassy_stm32::pac::flash::vals::Psize;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};

pub static SAVE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

const SECTORS: [u32; 2] = [0x081C_0000, 0x081E_0000];
const SECTOR_NUMBERS: [u8; 2] = [6, 7];
const RECORDS: u32 = 128 * 1024 / RECORD_LEN as u32;
const BANK: usize = 1; // bank 2

type Record = [u8; RECORD_LEN];

#[derive(defmt::Format)]
enum Error {
    Timeout,
    Flash(u32),
    Verify,
}

pub struct Store {
    sector: usize,
    next: u32,
    seq: u32,
    /// What is stored, to skip writes that change nothing.
    last: Option<Record>,
}

/// Error flags are cleared through CCR on the H7, not by writing SR.
fn clear_flags() {
    FLASH.bank(BANK).ccr().write(|w| {
        w.set_clr_eop(true);
        w.set_clr_wrperr(true);
        w.set_clr_pgserr(true);
        w.set_clr_strberr(true);
        w.set_clr_incerr(true);
        w.set_clr_operr(true);
        w.set_clr_rdperr(true);
        w.set_clr_rdserr(true);
        w.set_clr_sneccerr(true);
        w.set_clr_dbeccerr(true);
    });
}

/// None if the flash reports damaged data, which a power loss while writing
/// can leave behind.
///
/// Such data raises a bus fault when read. With FAULTMASK set and
/// BFHFNMIGN on, the core ignores it, and the DBECCERR flag tells.
fn read(sector: usize, record: u32) -> Option<Record> {
    const BFHFNMIGN: u32 = 1 << 8;
    clear_flags();
    let from = (SECTORS[sector] + record * RECORD_LEN as u32) as *const u32;
    let mut buf = [0; RECORD_LEN];
    // SAFETY: the range is inside the settings sectors. SCB is only changed
    // during the copy, with all exceptions masked.
    unsafe {
        let scb = &*cortex_m::peripheral::SCB::PTR;
        let ccr = scb.ccr.read();
        core::arch::asm!("cpsid f");
        scb.ccr.write(ccr | BFHFNMIGN);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        for (i, b) in buf.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            *b = from.add(i).read_volatile().to_le_bytes();
        }
        cortex_m::asm::dsb();
        scb.ccr.write(ccr);
        // Status left by an ignored fault (BFSR, write 1 to clear)
        scb.cfsr.write(0xFF00);
        cortex_m::asm::isb();
        core::arch::asm!("cpsie f");
    }
    let bad = FLASH.bank(BANK).sr().read().dbeccerr();
    clear_flags();
    (!bad).then_some(buf)
}

/// Load the settings. Call before the time-critical tasks start.
pub fn load(dev: &mut Device) -> Store {
    let mut best: Option<(u32, usize, Record)> = None;
    let mut used = [0; 2];
    for (s, used) in used.iter_mut().enumerate() {
        for r in 0..RECORDS {
            let rec = read(s, r);
            if rec.as_ref().is_none_or(|x| !store::is_blank(x)) {
                *used = r + 1;
            }
            if let Some(rec) = rec
                && let Some(seq) = store::check(&rec)
                && best.as_ref().is_none_or(|b| seq > b.0)
            {
                best = Some((seq, s, rec));
            }
        }
    }
    let Some((seq, sector, rec)) = best else {
        info!("no settings stored");
        // A blank sector if there is one, otherwise "full", which erases.
        let sector = if used[0] == 0 { 0 } else { 1 };
        return Store { sector, next: used[sector], seq: 0, last: None };
    };
    if store::apply(dev, &rec).is_none() {
        warn!("stored settings are not usable");
    }
    info!("settings loaded (record {} in sector {})", used[sector] - 1, sector);
    Store { sector, next: used[sector], seq, last: Some(rec) }
}

fn check_errors() -> Result<(), Error> {
    let sr = FLASH.bank(BANK).sr().read();
    if sr.wrperr() || sr.pgserr() || sr.strberr() || sr.incerr() || sr.operr() {
        return Err(Error::Flash(sr.0));
    }
    Ok(())
}

async fn finish(limit: Duration) -> Result<(), Error> {
    let end = Instant::now() + limit;
    while FLASH.bank(BANK).sr().read().qw() {
        if Instant::now() > end {
            return Err(Error::Timeout);
        }
        Timer::after_micros(100).await;
    }
    check_errors()
}

async fn erase(sector: usize) -> Result<(), Error> {
    let bank = FLASH.bank(BANK);
    clear_flags();
    bank.cr().write(|w| {
        w.set_psize(Psize::Psize32);
        w.set_per(true);
        w.set_pnb(SECTOR_NUMBERS[sector]);
    });
    bank.cr().modify(|w| w.set_strt(true));
    cortex_m::asm::dsb();
    let r = finish(Duration::from_secs(5)).await;
    bank.cr().write(|w| w.set_psize(Psize::Psize32));
    r
}

async fn program(sector: usize, record: u32, data: &Record) -> Result<(), Error> {
    let bank = FLASH.bank(BANK);
    clear_flags();
    bank.cr().write(|w| {
        w.set_psize(Psize::Psize32);
        w.set_pg(true);
    });
    let mut to = (SECTORS[sector] + record * RECORD_LEN as u32) as *mut u32;
    let mut r = Ok(());
    // The flash is written in units of 32 bytes.
    for word in data.as_chunks::<32>().0 {
        cortex_m::asm::isb();
        cortex_m::asm::dsb();
        for v in word.as_chunks::<4>().0 {
            // SAFETY: inside the settings sectors, which nothing else uses.
            unsafe {
                to.write_volatile(u32::from_le_bytes(*v));
                to = to.add(1);
            }
        }
        cortex_m::asm::dsb();
        r = finish(Duration::from_millis(100)).await;
        if r.is_err() {
            break;
        }
    }
    bank.cr().write(|w| w.set_psize(Psize::Psize32));
    r
}

impl Store {
    async fn save(&mut self, mut rec: Record, dev: &RefCell<Device>) -> Result<(), Error> {
        let bank = FLASH.bank(BANK);
        if bank.cr().read().lock() {
            bank.keyr().write_value(0x4567_0123);
            bank.keyr().write_value(0xCDEF_89AB);
        }
        if self.next >= RECORDS {
            let other = 1 - self.sector;
            erase(other).await?;
            (self.sector, self.next) = (other, 0);
            rec = store::encode(&dev.borrow(), self.seq.wrapping_add(1));
        }
        let at = self.next;
        self.next += 1; // also after an error: the place is spoilt
        program(self.sector, at, &rec).await?;
        if read(self.sector, at) != Some(rec) {
            return Err(Error::Verify);
        }
        self.seq = self.seq.wrapping_add(1);
        self.last = Some(rec);
        Ok(())
    }
}

#[embassy_executor::task]
pub async fn task(mut store: Store, dev: &'static RefCell<Device>) -> ! {
    // Everything after the sequence number
    const BODY: usize = 12;
    loop {
        SAVE.wait().await;
        // Changes often come several at a time.
        Timer::after_secs(1).await;
        SAVE.reset();
        for _ in 0..3 {
            let rec = store::encode(&dev.borrow(), store.seq.wrapping_add(1));
            if store.last.is_some_and(|l| l[BODY..] == rec[BODY..]) {
                break;
            }
            match store.save(rec, dev).await {
                Ok(()) => {
                    info!("settings saved");
                    break;
                }
                Err(e) => warn!("saving settings failed: {}", e),
            }
        }
        FLASH.bank(BANK).cr().modify(|w| w.set_lock(true));
    }
}
