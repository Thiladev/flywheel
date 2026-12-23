use core::f64::consts::PI;

use super::{DT, aspiration::Aspiration, clamp, gas_core::GasCore, smooth01};

/// A Roots supercharger: meshing rotors on a belt from the crank.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RootsBlower;

impl Aspiration for RootsBlower {
    fn control(&self, core: &mut GasCore) {
        core.boost = core.spec.boost_bar
            * 1e5
            * smooth01(core.throttle * 1.3)
            * clamp(core.rpm() / core.spec.redline * 1.8, 0.0, 1.0);
    }

    fn sound(&self, core: &mut GasCore) -> f64 {
        core.wobble += 0.0006 * (core.rng.bi() - core.wobble);
        // Pitch locked to the crank, loudness follows the boost.
        core.blower_phase +=
            core.omega / (2.0 * PI) * 2.15 * 6.0 * (1.0 + 0.004 * core.wobble) * DT;
        core.blower_phase -= core.blower_phase.floor();
        let p = 2.0 * PI * core.blower_phase;
        let level = (0.10 + 0.9 * core.boost / (core.spec.boost_bar * 1e5))
            * clamp(core.rpm() / core.spec.redline * 1.5, 0.0, 1.0);
        (p.sin()
            + 0.55 * (2.0 * p + 0.7).sin()
            + 0.32 * (3.0 * p + 1.9).sin()
            + 0.15 * (4.0 * p).sin())
            * level
            * 0.13
            * core.spec.whistle
    }

    fn drag(&self, boost: f64, litres: f64, radians: f64) -> f64 {
        0.10 * boost * litres / radians * 4.0
    }
}
