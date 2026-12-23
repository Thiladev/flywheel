use core::f64::consts::PI;

use super::{DT, clamp, extra::Extra, gas_core::GasCore};

#[derive(Clone, Copy, Debug)]
pub(crate) struct Propeller;

impl Extra for Propeller {
    fn add(&self, core: &mut GasCore, exhaust: &mut (f64, f64)) {
        if core.calibrating {
            return;
        }
        let n = core.rpm() / core.spec.redline;
        core.prop_phase +=
            core.omega / (2.0 * PI) * core.spec.prop_gear * f64::from(core.spec.prop_blades) * DT;
        if core.prop_phase >= 1.0 {
            core.prop_phase -= core.prop_phase.floor();
            core.wobble = 0.18 * core.rng.bi();
        }
        // Sharper near sonic tips.
        let w = 0.11 - 0.05 * clamp(n, 0.0, 1.0);
        let x = (core.prop_phase - 0.5) / w;
        let bump = -x * (-0.5 * x * x).exp();
        let noise = core.rng.bi();
        let low = core.prop_low.lp(noise);
        let swish = core.prop_high.hp(low) * (0.35 + 1.4 * (-0.5 * x * x).exp());
        let p = (bump * (1.0 + core.wobble) + swish * 1.6)
            * clamp(n, 0.0, 1.1).powf(2.1)
            * core.spec.prop_level
            * 1.3;
        exhaust.0 += p;
        exhaust.1 += p;
    }

    fn has_gears(&self) -> bool {
        false
    }
}
