//! One wheel's damper, softer in compression than in rebound.

use crate::Spring;

/// Faster than this, m/s, the damper's force grows no more.
const FASTEST: f64 = 20.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Damper {
    /// N s/m.
    bump: f64,
    rebound: f64,
}

impl Damper {
    /// Damping ratios against `spring` around its rest.
    #[must_use]
    pub fn new(spring: &Spring, gravity: f64, bump_ratio: f64, rebound_ratio: f64) -> Self {
        let critical = 2.0 * (spring.load() / gravity * spring.rate()).sqrt();
        Self {
            bump: bump_ratio * critical,
            rebound: rebound_ratio * critical,
        }
    }

    /// The force, N, while the wheel moves into the car at `speed` m/s; negative in rebound.
    #[must_use]
    pub fn force(&self, speed: f64) -> f64 {
        if speed.is_nan() {
            return 0.0;
        }
        let speed = speed.clamp(-FASTEST, FASTEST);
        speed * if speed > 0.0 { self.bump } else { self.rebound }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rebound_is_damped_more_than_bump() {
        let spring = Spring::new(8500.0, 0.096, 0.5, 1.3, 20.0);
        let damper = Damper::new(&spring, 20.0, 0.25, 0.4);
        assert!(damper.force(0.5) > 0.0);
        assert!(damper.force(-0.5) < -damper.force(0.5));
        assert_eq!(damper.force(f64::NAN), 0.0);
        assert!(damper.force(f64::INFINITY).is_finite());
    }
}
