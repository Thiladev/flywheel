use core::f64::consts::PI;

/// A second-order filter.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Biquad {
    pub(crate) fn bandpass(f: f64, q: f64, rate: f64) -> Self {
        let w = 2.0 * PI * f / rate;
        let al = w.sin() / (2.0 * q);
        let a0 = 1.0 + al;
        Self {
            b0: al / a0,
            b1: 0.0,
            b2: -al / a0,
            a1: -2.0 * w.cos() / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    pub(crate) fn lowpass(f: f64, q: f64, rate: f64) -> Self {
        let w = 2.0 * PI * f / rate;
        let al = w.sin() / (2.0 * q);
        let a0 = 1.0 + al;
        let c = w.cos();
        let b1 = (1.0 - c) / a0;
        Self {
            b0: b1 / 2.0,
            b1,
            b2: b1 / 2.0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    pub(crate) fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}
