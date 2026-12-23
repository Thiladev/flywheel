use super::{
    DT,
    aspiration::Aspiration,
    gas_core::GasCore,
    turbocharger::{Turbocharger, boost_and_vent},
};

/// A turbo whose boost the game works out. It sounds as the original's does, with its shaft
/// following the game.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FollowingTurbo;

/// How fast the shaft takes on the game's boost, s: enough to smooth over the game's frames.
const RISE_TIME: f64 = 0.03;
/// How long it takes to run down once the boost goes, s. The pressure vents at once, the shaft
/// does not: this is the original's time, and what the blow-off valve is left to let out.
const RUN_DOWN_TIME: f64 = 0.85;

impl Aspiration for FollowingTurbo {
    fn control(&self, core: &mut GasCore) {
        // Pressure goes with the square of the shaft's speed.
        let target = core.given_boost.sqrt();
        let time = if target > core.turbo {
            RISE_TIME
        } else {
            RUN_DOWN_TIME * core.spec.spool
        };
        core.turbo += (target - core.turbo) * DT / time;
        boost_and_vent(core);
    }

    fn sound(&self, core: &mut GasCore) -> f64 {
        Turbocharger.sound(core)
    }

    fn turbocharged(&self) -> bool {
        true
    }
}
