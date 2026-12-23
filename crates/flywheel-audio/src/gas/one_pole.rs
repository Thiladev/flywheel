use super::lowpass_coefficient;

/// A 6 dB per octave filter, low or high pass.
#[derive(Clone, Copy, Debug)]
pub(crate) struct OnePole {
    a: f64,
    z: f64,
}

impl Default for OnePole {
    fn default() -> Self {
        Self { a: 1.0, z: 0.0 }
    }
}

impl OnePole {
    /// At `cutoff` Hz, run at `rate` Hz.
    pub(crate) fn new(cutoff: f64, rate: f64) -> Self {
        Self {
            a: lowpass_coefficient(cutoff, rate),
            z: 0.0,
        }
    }

    pub(crate) fn lp(&mut self, x: f64) -> f64 {
        self.z += self.a * (x - self.z);
        self.z
    }

    pub(crate) fn hp(&mut self, x: f64) -> f64 {
        self.z += self.a * (x - self.z);
        x - self.z
    }
}
