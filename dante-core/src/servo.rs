//! Keeps the I2S sample clock in step with the PTP clock.
//!
//! Both run from the same crystal, so the frequency correction PTP applies
//! is fed forward and the PI controller only removes the remaining phase.

/// PLL reference: 8 MHz HSE / 3.
pub const PLL_REF_HZ: f64 = 8_000_000.0 / 3.0;
/// Integer part of the PLL multiplier.
pub const PLL_N: u32 = 184;
/// VCO for 48 kHz: 1024 (SAI) * 10 (PLL output divider) * 48000.
pub const PLL_VCO_HZ: f64 = 1024.0 * 10.0 * 48_000.0;

const KP: f64 = 0.3; // ppm per microsecond
const KI: f64 = 0.04; // ppm per microsecond and second
const LIMIT_PPM: f64 = 100.0;

/// Fractional PLL multiplier (13 bits) that runs the audio clock `ppm` fast.
pub fn fracn(ppm: f64) -> u16 {
    let mul = PLL_VCO_HZ * (1.0 + ppm * 1e-6) / PLL_REF_HZ;
    let f = (mul - PLL_N as f64) * 8192.0;
    libm::round(f.clamp(0.0, 8191.0)) as u16
}

#[derive(Default)]
pub struct Servo {
    integral: f64,
}

impl Servo {
    pub const fn new() -> Self {
        Self { integral: 0.0 }
    }
    pub fn reset(&mut self) {
        self.integral = 0.0;
    }
    /// `error_us`: how far I2S is ahead of the media clock. `dt`: seconds since
    /// the last call. Returns the correction in ppm to add to PTP's.
    pub fn update(&mut self, error_us: f64, dt: f64) -> f64 {
        self.integral = (self.integral - KI * error_us * dt).clamp(-LIMIT_PPM, LIMIT_PPM);
        (self.integral - KP * error_us).clamp(-LIMIT_PPM, LIMIT_PPM)
    }
}
