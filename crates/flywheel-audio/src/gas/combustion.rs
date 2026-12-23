use core::fmt::Debug;

use super::{cylinder::Cylinder, gas_core::GasCore};

/// What differs between engines that burn petrol and diesel.
pub(crate) trait Combustion: Debug + Send + Sync {
    /// Called once a cycle: how much heat this charge releases, and when.
    fn arm(&self, core: &mut GasCore, cylinder: &mut Cylinder);

    /// The share of the heat that is out `u` of the way through the burn, 0 to 1.
    fn burnt(&self, u: f64, _throttle: f64) -> f64 {
        1.0 - (-6.0 * u * u * u).exp()
    }

    /// The throttle and the idle air from the pedal, the idle trim, how far below idle the engine
    /// is (as a share of it) and how fast the revs change (idle speeds a second).
    fn govern(&self, pedal: f64, trim: f64, short: f64, rate: f64) -> (f64, f64);

    /// How fast the idle trim moves, and the most of it.
    fn trim_limits(&self) -> (f64, f64);

    /// The throttle plate's opening, as a share of its area.
    fn plate(&self, throttle: f64, idle_air: f64) -> f64;

    /// Whether fuel is cut when the throttle closes.
    fn cuts_on_overrun(&self) -> bool {
        true
    }

    /// Whether such an engine has a turbo whatever its data says.
    fn always_turbocharged(&self) -> bool {
        false
    }
}
