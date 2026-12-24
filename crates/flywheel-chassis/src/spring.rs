//! One wheel's spring and bump stop.

/// How far from rest to the end of the travel the bump stop starts.
const STOP_AT: f64 = 0.8;
/// The bump stop's force at the end of the travel, in loads.
const STOP_FORCE: f64 = 6.0;
/// The softest and stiffest a spring gets around rest, as a share of a linear spring's rate.
const SOFTNESS: (f64, f64) = (0.15, 1.0);

/// A spring that carries its load at its rest compression, is as soft there as its bounce
/// frequency asks, and falls smoothly to nothing at full extension.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spring {
    load: f64,
    rest: f64,
    travel: f64,
    softness: f64,
}

impl Spring {
    /// `load` is the weight on the wheel, N; `rest` the compression from full extension that
    /// carries it, m; `travel` the whole travel, m; `frequency` how fast the load is to bounce
    /// around rest, Hz.
    #[must_use]
    pub fn new(load: f64, rest: f64, travel: f64, frequency: f64, gravity: f64) -> Self {
        let omega = std::f64::consts::TAU * frequency;
        Self {
            load,
            rest,
            travel,
            softness: (omega * omega * rest / gravity).clamp(SOFTNESS.0, SOFTNESS.1),
        }
    }

    #[must_use]
    pub fn load(&self) -> f64 {
        self.load
    }

    #[must_use]
    pub fn rest(&self) -> f64 {
        self.rest
    }

    /// The force's rate of change at rest, N/m.
    #[must_use]
    pub fn rate(&self) -> f64 {
        self.softness * self.load / self.rest
    }

    /// The push, N, at `compression` metres from full extension. Never a pull.
    #[must_use]
    pub fn force(&self, compression: f64) -> f64 {
        // `max` also turns a NaN into no compression.
        let compression = compression.max(0.0).min(1.5 * self.travel);
        let u = compression / self.rest;
        let n = self.softness;
        let spring = if u < 1.0 {
            self.load * (n * u + (1.0 - n) * (1.0 - (1.0 - u).powi(3)))
        } else {
            self.load * (1.0 + n * (u - 1.0))
        };
        let start = self.rest + STOP_AT * (self.travel - self.rest);
        let stop = if compression > start && self.travel > start {
            let into = (compression - start) / (self.travel - start);
            STOP_FORCE * self.load * into * into
        } else {
            0.0
        };
        spring + stop
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spring() -> Spring {
        Spring::new(8500.0, 0.096, 0.5, 1.3, 20.0)
    }

    #[test]
    fn it_carries_its_load_at_rest_with_the_rate_of_its_frequency() {
        let spring = spring();
        assert!((spring.force(0.096) - 8500.0).abs() < 1e-6);
        assert_eq!(spring.force(0.0), 0.0);
        let h = 1e-6;
        let rate = (spring.force(0.096 + h) - spring.force(0.096 - h)) / (2.0 * h);
        assert!((rate / spring.rate() - 1.0).abs() < 1e-3, "{rate}");
        let frequency = (rate / (8500.0 / 20.0)).sqrt() / std::f64::consts::TAU;
        assert!((frequency - 1.3).abs() < 0.01, "{frequency}");
    }

    #[test]
    fn it_is_continuous_always_rises_and_never_pulls() {
        let spring = spring();
        let mut last = 0.0;
        for i in -100..=1000 {
            let force = spring.force(f64::from(i) * 0.0005);
            assert!(force >= last && force - last < 700.0, "{i}: {force}");
            last = force;
        }
    }

    #[test]
    fn nonsense_gives_finite_forces() {
        let spring = spring();
        for x in [f64::NAN, f64::INFINITY, -f64::INFINITY, 1e300, -1e300] {
            assert!(spring.force(x).is_finite() && spring.force(x) >= 0.0, "{x}");
        }
    }
}
