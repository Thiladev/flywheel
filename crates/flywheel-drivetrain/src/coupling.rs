//! What joins the engine to the gearbox: a friction clutch, a torque converter, or nothing.

use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};
use crate::units::rpm_to_rad_s;

/// The slip speed (rad/s) over which a friction clutch ramps from no torque to full capacity.
/// Below it the clutch is treated as holding.
const CLUTCH_SLIP_SPEED: f64 = 4.0;

/// A dry friction clutch. The pedal sets how much torque it can carry; when the torque needed to
/// keep both sides at the same speed exceeds that, it slips.
#[derive(Debug, Clone, PartialEq)]
pub struct Clutch {
    max_torque: f64,
    engagement: Curve,
}

impl Clutch {
    /// A clutch that can carry up to `max_torque` N·m, with the default pedal feel: fully engaged
    /// over the first fifth of the pedal travel, a bite zone, and fully released from 70 % down.
    ///
    /// # Errors
    /// When `max_torque` is not positive.
    pub fn new(max_torque: f64) -> Result<Self, ConfigError> {
        let engagement = Curve::new([(0.0, 1.0), (0.2, 1.0), (0.45, 0.5), (0.7, 0.0), (1.0, 0.0)])?;
        Self::with_engagement(max_torque, engagement)
    }

    /// A clutch with its own pedal curve: pedal position (0 released, 1 fully pressed) to the
    /// fraction of `max_torque` it can carry (0 to 1).
    ///
    /// # Errors
    /// When `max_torque` is not positive or the curve leaves 0 to 1.
    pub fn with_engagement(max_torque: f64, engagement: Curve) -> Result<Self, ConfigError> {
        ensure(
            positive(max_torque),
            "clutch torque capacity must be positive",
        )?;
        ensure(
            engagement
                .points()
                .iter()
                .all(|&(_, y)| (0.0..=1.0).contains(&y)),
            "clutch engagement must stay between 0 and 1",
        )?;
        Ok(Self {
            max_torque,
            engagement,
        })
    }

    /// The torque the clutch can carry with the pedal at `pedal` (0 released, 1 pressed), N·m.
    #[must_use]
    pub fn capacity(&self, pedal: f64) -> f64 {
        self.max_torque * self.engagement.eval(pedal.clamp(0.0, 1.0))
    }
}

/// A fluid coupling between the engine and an automatic gearbox. The torque it carries grows with
/// the square of the speed difference of the two sides, so it creeps at idle, transmits a lot when
/// the engine revs, and never locks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorqueConverter {
    k: f64,
}

impl TorqueConverter {
    /// A converter by its stall behaviour: with the output held still it carries `stall_torque` N·m
    /// when the engine turns at `stall_rpm`.
    ///
    /// # Errors
    /// When either value is not positive.
    pub fn from_stall(stall_torque: f64, stall_rpm: f64) -> Result<Self, ConfigError> {
        ensure(positive(stall_torque), "stall torque must be positive")?;
        ensure(positive(stall_rpm), "stall speed must be positive")?;
        let stall_speed = rpm_to_rad_s(stall_rpm);
        Ok(Self {
            k: stall_torque / (stall_speed * stall_speed),
        })
    }

    /// Torque from the engine side to the gearbox side, N·m, for the two shaft speeds (rad/s).
    #[must_use]
    pub fn torque(&self, engine_speed: f64, output_speed: f64) -> f64 {
        self.k * (engine_speed * engine_speed.abs() - output_speed * output_speed.abs())
    }
}

/// How the power source reaches the gearbox.
#[derive(Debug, Clone, PartialEq)]
pub enum Coupling {
    /// A friction clutch worked by the clutch pedal (manual and sequential gearboxes).
    Clutch(Clutch),
    /// A torque converter (automatic gearboxes). The clutch pedal is ignored.
    Converter(TorqueConverter),
    /// Fixed to the gearbox, for an electric motor with a single-speed reduction. Needs a power
    /// source that can turn backwards.
    Direct,
}

impl Coupling {
    /// True when the two sides can be locked together.
    pub(crate) fn lockable(&self) -> bool {
        !matches!(self, Self::Converter(_))
    }

    /// The most torque a lockable coupling can carry, N·m.
    pub(crate) fn capacity(&self, pedal: f64) -> f64 {
        match self {
            Self::Clutch(clutch) => clutch.capacity(pedal),
            Self::Converter(_) => 0.0,
            Self::Direct => f64::INFINITY,
        }
    }

    /// The slip speed that counts as "holding", rad/s.
    pub(crate) fn slip_speed(&self) -> f64 {
        CLUTCH_SLIP_SPEED
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clutch_capacity_follows_the_pedal() {
        let clutch = Clutch::new(300.0).unwrap();
        assert_eq!(clutch.capacity(0.0), 300.0);
        assert_eq!(clutch.capacity(0.2), 300.0);
        assert!(clutch.capacity(0.45) > 100.0 && clutch.capacity(0.45) < 200.0);
        assert_eq!(clutch.capacity(0.7), 0.0);
        assert_eq!(clutch.capacity(1.0), 0.0);
        // The pedal is clamped, so a bad input cannot give more than the maximum.
        assert_eq!(clutch.capacity(-3.0), 300.0);
    }

    #[test]
    fn clutch_capacity_never_rises_as_the_pedal_goes_down() {
        let clutch = Clutch::new(300.0).unwrap();
        let mut last = f64::INFINITY;
        for i in 0..=100 {
            let capacity = clutch.capacity(f64::from(i) / 100.0);
            assert!(capacity <= last);
            last = capacity;
        }
    }

    #[test]
    fn converter_carries_stall_torque_and_none_when_matched() {
        let converter = TorqueConverter::from_stall(180.0, 2000.0).unwrap();
        let stall = rpm_to_rad_s(2000.0);
        assert!((converter.torque(stall, 0.0) - 180.0).abs() < 1e-9);
        assert_eq!(converter.torque(stall, stall), 0.0);
        // Driven faster than the engine, it brakes the engine.
        assert!(converter.torque(stall, 1.2 * stall) < 0.0);
    }

    #[test]
    fn rejects_bad_clutches() {
        assert!(Clutch::new(0.0).is_err());
        let too_high = Curve::new([(0.0, 1.5)]).unwrap();
        assert!(Clutch::with_engagement(100.0, too_high).is_err());
        assert!(TorqueConverter::from_stall(-1.0, 2000.0).is_err());
    }
}
