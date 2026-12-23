use core::fmt::Debug;

use super::gas_core::GasCore;

/// Something besides the engine that makes noise, or makes it instead of the exhaust.
pub(crate) trait Extra: Debug + Send + Sync {
    /// Changes what comes out of the exhaust.
    fn replace_exhaust(&self, _core: &mut GasCore, _exhaust: &mut (f64, f64)) {}

    /// Adds its own sound to the exhaust's.
    fn add(&self, _core: &mut GasCore, _exhaust: &mut (f64, f64)) {}

    /// Whether its starter motor is heard.
    fn starter_whines(&self) -> bool {
        true
    }

    /// Whether there is a gearbox to whine.
    fn has_gears(&self) -> bool {
        true
    }
}
