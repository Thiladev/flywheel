//! The springiness between the gearbox and the wheels: the propshaft, half shafts and mounts wind
//! up before they pass the torque on, then ring. A dumped clutch or a stamp on the gas jolts, and
//! lifting off shunts.

use core::f64::consts::TAU;

/// The ringing's frequency at an overall ratio of 1, Hz. It falls with the root of the ratio: the
/// lower the gear, the slower the shudder.
const HZ_AT_DIRECT: f64 = 17.0;
/// The slowest and fastest it rings, Hz. A game frame rate cannot show much more.
const SLOWEST_HZ: f64 = 3.0;
const FASTEST_HZ: f64 = 8.0;
/// How quickly it dies away: the share of critical damping.
const DAMPING: f64 = 0.24;

/// Two masses joined by a damped spring, as far as the torque to the wheels goes: what comes out
/// follows what goes in with an overshoot and a few swings, and adds up to the same push.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Shaft {
    wound: f64,
    rate: f64,
}

impl Shaft {
    /// The torque that reaches the wheels for `torque` sent down the shaft at an overall `ratio`,
    /// after a step of `h` seconds.
    pub(crate) fn carry(&mut self, torque: f64, ratio: f64, h: f64) -> f64 {
        let hz = (HZ_AT_DIRECT / ratio.abs().sqrt()).clamp(SLOWEST_HZ, FASTEST_HZ);
        let w = TAU * hz;
        self.rate += h * (w * w * (torque - self.wound) - 2.0 * DAMPING * w * self.rate);
        self.wound += h * self.rate;
        self.wound + 2.0 * DAMPING / w * self.rate
    }

    /// Passes `torque` straight on: nothing here winds up.
    pub(crate) fn pass(&mut self, torque: f64) -> f64 {
        self.wound = torque;
        self.rate = 0.0;
        torque
    }

    /// Nothing is connected: it unwinds.
    pub(crate) fn relax(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_step_overshoots_rings_and_settles_with_the_same_push() {
        let h = 0.001;
        let mut shaft = Shaft::default();
        let (mut peak, mut low_after_peak, mut sum, mut last) = (0.0_f64, f64::MAX, 0.0, 0.0);
        for _ in 0..3000 {
            last = shaft.carry(100.0, 10.0, h);
            if last > peak {
                peak = last;
                low_after_peak = f64::MAX;
            }
            low_after_peak = low_after_peak.min(last);
            sum += last * h;
        }
        assert!((125.0..175.0).contains(&peak), "{peak}");
        assert!(low_after_peak < 90.0, "{low_after_peak}");
        assert!((last - 100.0).abs() < 0.1, "{last}");
        assert!((sum - 300.0).abs() < 0.5, "{sum}");
    }
}
