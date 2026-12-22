use core::f64::consts::{FRAC_1_SQRT_2, TAU};

/// A second order low-pass filter.
#[derive(Clone, Debug)]
pub(crate) struct LowPass {
    b: [f64; 3],
    a: [f64; 2],
    x: [f64; 2],
    y: [f64; 2],
}

impl LowPass {
    pub(crate) fn new(sample_rate: f64, cutoff: f64) -> Self {
        let w = TAU * cutoff / sample_rate;
        let alpha = w.sin() / (2.0 * FRAC_1_SQRT_2);
        let cos = w.cos();
        let a0 = 1.0 + alpha;
        Self {
            b: [
                (1.0 - cos) / 2.0 / a0,
                (1.0 - cos) / a0,
                (1.0 - cos) / 2.0 / a0,
            ],
            a: [-2.0 * cos / a0, (1.0 - alpha) / a0],
            x: [0.0; 2],
            y: [0.0; 2],
        }
    }

    pub(crate) fn next(&mut self, input: f64) -> f64 {
        let out = self.b[0] * input + self.b[1] * self.x[0] + self.b[2] * self.x[1]
            - self.a[0] * self.y[0]
            - self.a[1] * self.y[1];
        self.x = [input, self.x[0]];
        self.y = [out, self.y[0]];
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 44_100.0;

    #[test]
    fn the_filter_passes_low_and_stops_high() {
        let gain = |hz: f64| {
            let mut filter = LowPass::new(RATE, 1500.0);
            let out: Vec<f64> = (0..44_100)
                .map(|n| filter.next((TAU * hz * f64::from(n) / RATE).sin()))
                .collect();
            let tail = &out[22_050..];
            (tail.iter().map(|s| s * s).sum::<f64>() / tail.len() as f64).sqrt() * 2.0_f64.sqrt()
        };
        assert!(gain(100.0) > 0.98, "{}", gain(100.0));
        assert!(gain(6000.0) < 0.1, "{}", gain(6000.0));
    }
}
