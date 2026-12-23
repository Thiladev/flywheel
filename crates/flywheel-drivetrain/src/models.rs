//! Gearbox models: the kinds of gearbox a vehicle can have, as the driver meets them.
//!
//! A [`GearboxModel`] owns everything that differs between kinds: the coupling and gearbox it is
//! built from for a vehicle, how the driver's requests (and the direction the pedals ask for) turn
//! into a request to the gearbox, how the lever is marked, what is said when a request is refused,
//! and which controls it uses. Nothing outside the model matches on the kind, so a new one (a
//! CVT, a dual-clutch) is a new file in `models/` and one line in [`GearboxType::ALL`].
//!
//! The models know nothing about any game, keys or screens: a game maps its own pedals and
//! buttons onto [`DriverInput`] and [`LeverControl`].

use core::fmt;
use std::ops::Deref;

use crate::Intake;
use crate::coupling::Coupling;
use crate::curve::Curve;
use crate::error::ConfigError;
use crate::gearbox::{Gear, GearRatios, Gearbox, ShiftRequest};
use crate::units::rad_s_to_rpm;

mod h_pattern;
mod hydraulic_automatic;
mod manual;
mod sequential;

pub use h_pattern::HPattern;
pub use manual::ManualPattern;
pub use sequential::Sequential;

/// A vehicle moving slower than this (m/s) is treated as stopped when it is joined.
pub const JOIN_STANDSTILL: f64 = 1.5;
/// A vehicle that is joined moving is put in the gear that puts the engine closest to this share of
/// the redline...
const JOIN_TARGET_SHARE: f64 = 0.6;
/// ...and not past this share of it.
pub const JOIN_MAX_SHARE: f64 = 0.95;

/// What a gearbox is fitted to: the numbers a model needs to build the parts for a vehicle.
pub struct Fitting<'a> {
    pub ratios: &'a GearRatios,
    /// The vehicle's speed along its length, m/s (negative backwards), for the gear it is joined
    /// in.
    pub speed: f64,
    pub wheel_radius: f64,
    pub redline_rpm: f64,
    /// The engine's peak torque, N·m.
    pub peak_torque: f64,
    /// The engine's full-throttle torque against rpm.
    pub torque_curve: Curve,
    /// How the engine's pedal becomes torque.
    pub intake: &'static dyn Intake,
    /// How a manual gearbox's lever works here.
    pub pattern: &'a dyn ManualPattern,
}

/// The coupling and gearbox a model built, and the gear the vehicle was joined in.
pub struct Built {
    pub coupling: Box<dyn Coupling>,
    pub gearbox: Box<dyn Gearbox>,
    pub gear: Gear,
}

/// The direction the driver's pedals ask for. A game works it out from its own pedals.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wants {
    #[default]
    Nothing,
    /// A vehicle at a standstill is asked to go backwards (the reverse pedal is down).
    Reverse,
    /// A vehicle is asked to go forwards (the accelerator is down).
    Forward,
}

/// What the driver and the vehicle are doing this frame, for turning into a gearbox request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriverInput {
    /// What the driver asked for with the gear controls: nothing, up, down, or a gear.
    pub requested: ShiftRequest,
    /// The gear the box is in or going to.
    pub gear: Gear,
    /// The range selected, for a box that has them.
    pub range: Option<u8>,
    pub forward_gears: u8,
    pub wants: Wants,
    /// Speed along the vehicle's length, m/s (negative backwards).
    pub speed: f64,
}

/// A control of the driver's that a gearbox can use. A game binds each to its own buttons.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeverControl {
    Clutch,
    GearUp,
    GearDown,
    Neutral,
    Reverse,
    /// Direct selection of a gear or range by number.
    GearNumber,
    Starter,
}

/// One kind of gearbox, as the driver meets it. See the module documentation.
pub trait GearboxModel: Sync {
    /// The name used in settings files and on screen.
    fn id(&self) -> &'static str;

    /// Builds the coupling and gearbox for a vehicle.
    ///
    /// # Errors
    /// When the vehicle's numbers cannot make a working gearbox of this kind.
    fn build(&self, fitting: &Fitting) -> Result<Built, ConfigError>;

    /// The driver works a clutch pedal.
    fn has_clutch_pedal(&self) -> bool;

    /// The box chooses between going forwards and backwards itself from the pedals (an
    /// automatic). Otherwise the driver selects reverse, and the accelerator pushes whichever way
    /// the gear goes.
    fn picks_direction_from_pedals(&self) -> bool;

    /// The request to make to the gearbox this frame, from what the driver did and what the pedals
    /// ask for. [`ShiftRequest::None`] when there is nothing to ask. Called every frame, so it
    /// must not ask for what the box is already doing.
    fn request(&self, driver: &DriverInput) -> ShiftRequest;

    /// How the lever (or display) marks the gear.
    fn gear_label(&self, gear: Gear, range: Option<u8>, forward_gears: u8) -> String;

    /// What is said when the gearbox refuses a request. `clutch` is the pedal, 0 to 1.
    fn refusal(&self, pattern: &dyn ManualPattern, clutch: f64) -> &'static str;

    /// The controls this kind uses, each group with a name for help text.
    fn controls(&self) -> &'static [(&'static str, &'static [LeverControl])];
}

/// A handle on one of the models: cheap to copy and compare, and the way a setting names one.
#[derive(Clone, Copy)]
pub struct GearboxType(&'static dyn GearboxModel);

impl GearboxType {
    pub const MANUAL: Self = Self(&manual::Manual);
    pub const HYDRAULIC_AUTOMATIC: Self = Self(&hydraulic_automatic::HydraulicAutomatic);

    /// Every model, in the order a switch key goes through them.
    pub const ALL: [Self; 2] = [Self::MANUAL, Self::HYDRAULIC_AUTOMATIC];

    /// The model with this name, in any case.
    #[must_use]
    pub fn by_id(id: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|model| model.id().eq_ignore_ascii_case(id.trim()))
    }

    /// The names of all models, quoted, for messages.
    #[must_use]
    pub fn ids() -> String {
        Self::ALL
            .iter()
            .map(|model| format!("\"{}\"", model.id()))
            .collect::<Vec<_>>()
            .join(" or ")
    }

    /// The model after this one, going round.
    #[must_use]
    pub fn next(self) -> Self {
        let at = Self::ALL.iter().position(|&m| m == self).unwrap_or(0);
        Self::ALL[(at + 1) % Self::ALL.len()]
    }
}

impl Deref for GearboxType {
    type Target = dyn GearboxModel;

    fn deref(&self) -> &Self::Target {
        self.0
    }
}

impl PartialEq for GearboxType {
    fn eq(&self, other: &Self) -> bool {
        self.id() == other.id()
    }
}

impl Eq for GearboxType {}

impl fmt::Debug for GearboxType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.id())
    }
}

/// The gear a vehicle moving at `speed` m/s is joined in: reverse or neutral when it is rolling
/// backwards or nearly stopped, otherwise the gear that puts the engine closest to a comfortable
/// share of the redline without over-revving it.
pub(crate) fn join_gear(ratios: &GearRatios, speed: f64, radius: f64, redline_rpm: f64) -> Gear {
    if speed < -JOIN_STANDSTILL {
        return Gear::Reverse;
    }
    if speed < JOIN_STANDSTILL {
        return Gear::Neutral;
    }
    let wheel_speed = speed / radius;
    let rpm = |g: u8| rad_s_to_rpm(wheel_speed * ratios.total(Gear::Forward(g)));
    let top = ratios.forward_gears();
    (1..=top)
        .filter(|&g| rpm(g) <= JOIN_MAX_SHARE * redline_rpm)
        .min_by(|&a, &b| {
            let distance = |g: u8| (rpm(g) - JOIN_TARGET_SHARE * redline_rpm).abs();
            distance(a).total_cmp(&distance(b))
        })
        .map_or(Gear::Forward(top), Gear::Forward)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn models_are_found_by_name_and_go_round() {
        assert_eq!(GearboxType::by_id("manual"), Some(GearboxType::MANUAL));
        assert_eq!(
            GearboxType::by_id(" Hydraulic_Automatic "),
            Some(GearboxType::HYDRAULIC_AUTOMATIC)
        );
        assert_eq!(GearboxType::by_id("cvt"), None);
        assert_eq!(GearboxType::MANUAL.next(), GearboxType::HYDRAULIC_AUTOMATIC);
        assert_eq!(GearboxType::HYDRAULIC_AUTOMATIC.next(), GearboxType::MANUAL);
        assert_eq!(GearboxType::ids(), "\"manual\" or \"hydraulic_automatic\"");
        assert_eq!(format!("{:?}", GearboxType::MANUAL), "manual");
    }

    #[test]
    fn every_model_has_a_distinct_name_and_controls() {
        for (i, a) in GearboxType::ALL.iter().enumerate() {
            assert!(!a.id().is_empty());
            assert!(!a.controls().is_empty());
            for b in &GearboxType::ALL[i + 1..] {
                assert_ne!(a.id(), b.id());
            }
        }
    }

    #[test]
    fn a_vehicle_is_joined_in_the_gear_that_suits_its_speed() {
        let ratios = GearRatios::new([3.5, 2.0, 1.4, 1.0], 3.2, 4.0, 0.95).unwrap();
        let join = |speed| join_gear(&ratios, speed, 0.33, 6500.0);
        assert_eq!(join(-5.0), Gear::Reverse);
        assert_eq!(join(0.0), Gear::Neutral);
        assert_eq!(join(1.0), Gear::Neutral);
        // Fast: a high gear, never one that over-revs.
        let Gear::Forward(g) = join(40.0) else {
            panic!("not in a forward gear");
        };
        let rpm = rad_s_to_rpm(40.0 / 0.33 * ratios.total(Gear::Forward(g)));
        assert!(rpm <= JOIN_MAX_SHARE * 6500.0, "{rpm} rpm in gear {g}");
        // Slow: a low gear.
        assert!(matches!(join(4.0), Gear::Forward(g) if g <= 2));
    }
}
