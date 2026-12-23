use super::{
    DT,
    aspiration::Aspiration,
    gas_core::GasCore,
    turbocharger::{Turbocharger, boost_and_vent},
};

/// A turbo the game works out: its shaft and its pressure. It sounds as the original's does.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FollowingTurbo;

/// How fast the whistle takes on the game's shaft speed, s: enough to smooth over its frames.
const SHAFT_SMOOTHING: f64 = 0.03;
/// And the pressure in the intake's pipes, s. It has to be slower: the game's value moves in one
/// jump a frame, and a jump in pressure is a crack in the pipes. The original's takes longer
/// still.
const PRESSURE_SMOOTHING: f64 = 0.1;

impl Aspiration for FollowingTurbo {
    fn control(&self, core: &mut GasCore) {
        let pressure = core.boost;
        core.turbo += (core.given_shaft - core.turbo) * DT / SHAFT_SMOOTHING;
        // The blow-off valve opens on what the shaft could make when the throttle snaps shut:
        // the game has let the pressure go by then.
        boost_and_vent(core);
        let given = core.spec.boost_bar * 1e5 * core.given_boost;
        core.boost = pressure + (given - pressure) * DT / PRESSURE_SMOOTHING;
    }

    fn sound(&self, core: &mut GasCore) -> f64 {
        Turbocharger.sound(core)
    }

    fn turbocharged(&self) -> bool {
        true
    }
}
