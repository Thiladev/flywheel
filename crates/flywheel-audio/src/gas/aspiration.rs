use core::fmt::Debug;

use super::gas_core::GasCore;

/// How the engine gets its air: by itself, from a turbo or from a supercharger.
pub(crate) trait Aspiration: Debug + Send + Sync {
    /// Moves the boost on by a step.
    fn control(&self, _core: &mut GasCore) {}

    /// The sound of its own machinery for a step.
    fn sound(&self, _core: &mut GasCore) -> f64 {
        0.0
    }

    /// The torque it takes from the crank, for a displacement of `litres` m3 done over `radians`.
    fn drag(&self, _boost: f64, _litres: f64, _radians: f64) -> f64 {
        0.0
    }

    fn turbocharged(&self) -> bool {
        false
    }
}
