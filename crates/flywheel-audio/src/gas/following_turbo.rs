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
const SMOOTHING: f64 = 0.03;

impl Aspiration for FollowingTurbo {
    fn control(&self, core: &mut GasCore) {
        core.turbo += (core.given_shaft - core.turbo) * DT / SMOOTHING;
        // The blow-off valve opens on what the shaft could make when the throttle snaps shut:
        // the game has let the pressure go by then.
        boost_and_vent(core);
        core.boost = core.spec.boost_bar * 1e5 * core.given_boost;
    }

    fn sound(&self, core: &mut GasCore) -> f64 {
        Turbocharger.sound(core)
    }

    fn turbocharged(&self) -> bool {
        true
    }
}
