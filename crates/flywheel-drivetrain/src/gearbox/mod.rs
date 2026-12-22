//! Gearboxes: ratios, reverse, neutral, final drive and efficiency, behind one interface (the
//! [`Gearbox`] trait). Each kind is its own type in its own file: [`HPatternGearbox`],
//! [`SequentialGearbox`], [`HydraulicAutomaticGearbox`] and [`SingleSpeedGearbox`].

use crate::error::{ConfigError, ensure, positive};

/// A gear the box can be in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gear {
    /// Reverse.
    Reverse,
    /// Neutral: no connection to the wheels.
    Neutral,
    /// A forward gear, counted from 1.
    Forward(u8),
}

/// What the driver asks of the gearbox. It is a one-shot request: pass it for one frame only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShiftRequest {
    /// No request.
    #[default]
    None,
    /// Go to this gear (H-pattern), or select this range. An automatic has reverse, neutral and
    /// one range per forward gear: the highest gear it may use. The top one (any gear number up
    /// to 255 selects it) is drive and the lower ones hold a gear for engine braking. A
    /// single-speed box takes reverse, neutral, or any forward gear for drive.
    Gear(Gear),
    /// One gear up, in the order reverse, neutral, 1, 2, 3...
    Up,
    /// One gear down.
    Down,
}

/// What came of a [`ShiftRequest`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShiftOutcome {
    /// Nothing was asked, or the gearbox is already there.
    #[default]
    None,
    /// The shift began.
    Started,
    /// The gearbox refused: the clutch was not pressed, a shift was still going, the gear does not
    /// exist, or the request does not apply to this kind of gearbox. A game can play a grinding
    /// noise.
    Rejected,
}

/// The gear ratios of a gearbox and what follows it.
#[derive(Debug, Clone, PartialEq)]
pub struct GearRatios {
    forward: Vec<f64>,
    reverse: f64,
    final_drive: f64,
    efficiency: f64,
}

impl GearRatios {
    /// Ratios from the engine side to the wheels. `forward` lists first gear first; all ratios are
    /// positive numbers (the sign of reverse is handled for you).
    ///
    /// `efficiency` (0 to 1] is the fraction of power that survives the gearbox and final drive.
    ///
    /// # Errors
    /// When there is no forward gear, more than 255, or a ratio or the efficiency is out of range.
    pub fn new(
        forward: impl Into<Vec<f64>>,
        reverse: f64,
        final_drive: f64,
        efficiency: f64,
    ) -> Result<Self, ConfigError> {
        let forward = forward.into();
        ensure(
            !forward.is_empty(),
            "a gearbox needs at least one forward gear",
        )?;
        ensure(
            forward.len() <= 255,
            "a gearbox has at most 255 forward gears",
        )?;
        ensure(
            forward.iter().all(|&r| positive(r)),
            "gear ratios must be positive",
        )?;
        ensure(positive(reverse), "the reverse ratio must be positive")?;
        ensure(positive(final_drive), "the final drive must be positive")?;
        ensure(
            positive(efficiency) && efficiency <= 1.0,
            "efficiency must be in (0, 1]",
        )?;
        Ok(Self {
            forward,
            reverse,
            final_drive,
            efficiency,
        })
    }

    /// Number of forward gears.
    #[must_use]
    pub fn forward_gears(&self) -> u8 {
        // `new` guarantees at most 255.
        u8::try_from(self.forward.len()).unwrap_or(u8::MAX)
    }

    /// The overall ratio engine speed / wheel speed in `gear`, signed: negative in reverse, zero in
    /// neutral (and for a forward gear that does not exist).
    #[must_use]
    pub fn total(&self, gear: Gear) -> f64 {
        match gear {
            Gear::Reverse => -self.reverse * self.final_drive,
            Gear::Neutral => 0.0,
            Gear::Forward(n) => usize::from(n)
                .checked_sub(1)
                .and_then(|index| self.forward.get(index))
                .map_or(0.0, |ratio| ratio * self.final_drive),
        }
    }

    /// Whether the box has `gear`.
    #[must_use]
    pub fn has(&self, gear: Gear) -> bool {
        match gear {
            Gear::Reverse | Gear::Neutral => true,
            Gear::Forward(n) => (1..=self.forward_gears()).contains(&n),
        }
    }

    /// Efficiency of the gearbox and final drive, (0, 1].
    #[must_use]
    pub fn efficiency(&self) -> f64 {
        self.efficiency
    }
}

/// What a gearbox looks at each sub-step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GearboxInput {
    /// The driver's one-shot request.
    pub shift: ShiftRequest,
    /// Clutch pedal, 0 released to 1 pressed.
    pub clutch: f64,
    /// Throttle pedal, 0 to 1.
    pub throttle: f64,
    /// Engine speed, rad/s.
    pub engine_speed: f64,
    /// Driven wheel speed, rad/s, forward positive.
    pub wheel_speed: f64,
    /// Estimated torque the road puts against the driven wheels (slope, drag, brakes), N·m,
    /// positive when it resists forward motion. Smoothed over about half a second.
    pub road_load: f64,
}

/// A gearbox. `Send` so a drivetrain can sit in a static behind a mutex.
pub trait Gearbox: Send {
    /// The gear the box is in. Neutral while a shift is under way, except in a box that hands the
    /// torque over between gears (an automatic): that one stays in the old gear until the new one
    /// has taken over.
    fn gear(&self) -> Gear;

    /// The gear being shifted into, or the current gear when no shift is under way.
    fn target(&self) -> Gear;

    /// True while a shift is under way (the box is momentarily in neutral).
    fn shifting(&self) -> bool {
        self.target() != self.gear()
    }

    /// Overall ratio engine speed / wheel speed, signed (negative in reverse, zero in neutral),
    /// final drive included.
    fn ratio(&self) -> f64;

    /// Fraction of power that survives the gearbox and final drive, (0, 1].
    fn efficiency(&self) -> f64;

    /// The highest forward gear the box may use, for a box with a range selector (the 3, 2 and 1
    /// positions of an automatic's lever). `None` for a box that has no such thing.
    fn range_limit(&self) -> Option<u8> {
        None
    }

    /// How far the box has applied the lock-up clutch of a torque converter, 0 (open) to 1 (fully
    /// applied). Zero for a box that has none, and for any box not used with a converter.
    fn lockup(&self) -> f64 {
        0.0
    }

    /// The most of the driver's pedal the engine is given right now, 0 to 1. A box that manages
    /// the engine through its shifts (an automatic) lowers it while one is under way; the rest
    /// leave the pedal to the driver.
    fn throttle_limit(&self) -> f64 {
        1.0
    }

    /// Advances shifts by `dt`, handles the driver's request and any automatic shift schedule.
    fn update(&mut self, dt: f64, input: &GearboxInput) -> ShiftOutcome;
}

/// A boxed gearbox is a gearbox, so a drivetrain can be built from whichever kind was chosen at
/// run time.
impl Gearbox for Box<dyn Gearbox> {
    fn gear(&self) -> Gear {
        (**self).gear()
    }

    fn target(&self) -> Gear {
        (**self).target()
    }

    fn shifting(&self) -> bool {
        (**self).shifting()
    }

    fn ratio(&self) -> f64 {
        (**self).ratio()
    }

    fn efficiency(&self) -> f64 {
        (**self).efficiency()
    }

    fn range_limit(&self) -> Option<u8> {
        (**self).range_limit()
    }

    fn lockup(&self) -> f64 {
        (**self).lockup()
    }

    fn throttle_limit(&self) -> f64 {
        (**self).throttle_limit()
    }

    fn update(&mut self, dt: f64, input: &GearboxInput) -> ShiftOutcome {
        (**self).update(dt, input)
    }
}

mod h_pattern;
mod hydraulic_automatic;
mod selector;
mod sequential;
mod single_speed;

pub(crate) use h_pattern::CLUTCH_REQUIRED;
pub use h_pattern::HPatternGearbox;
pub use hydraulic_automatic::{HydraulicAutomaticGearbox, HydraulicAutomaticSpec, LockupSpec};
pub use sequential::SequentialGearbox;
pub use single_speed::SingleSpeedGearbox;

/// Fixtures the tests of the gearbox types share.
#[cfg(test)]
mod testing {
    use super::*;

    pub(super) fn ratios() -> GearRatios {
        GearRatios::new([3.5, 2.0, 1.4, 1.0], 3.2, 4.0, 0.95).unwrap()
    }

    pub(super) fn input(shift: ShiftRequest, clutch: f64) -> GearboxInput {
        GearboxInput {
            shift,
            clutch,
            ..GearboxInput::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use testing::ratios;

    #[test]
    fn total_ratio_includes_the_final_drive_and_the_sign() {
        let r = ratios();
        assert_eq!(r.total(Gear::Forward(1)), 14.0);
        assert_eq!(r.total(Gear::Forward(4)), 4.0);
        assert_eq!(r.total(Gear::Reverse), -12.8);
        assert_eq!(r.total(Gear::Neutral), 0.0);
        assert_eq!(r.total(Gear::Forward(5)), 0.0);
        assert_eq!(r.total(Gear::Forward(0)), 0.0);
    }

    #[test]
    fn rejects_bad_ratios() {
        assert!(GearRatios::new(Vec::new(), 3.0, 4.0, 0.9).is_err());
        assert!(GearRatios::new([3.0, -1.0], 3.0, 4.0, 0.9).is_err());
        assert!(GearRatios::new([3.0], 3.0, 4.0, 1.5).is_err());
        assert!(GearRatios::new([3.0], 0.0, 4.0, 0.9).is_err());
    }
}
