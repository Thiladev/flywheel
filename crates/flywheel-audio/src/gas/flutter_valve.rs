use core::f64::consts::PI;

use super::{DT, clamp, gas_core::GasCore, relief_valve::ReliefValve};

/// No valve: the compressor surges, "stu-tu-tu".
#[derive(Clone, Copy, Debug)]
pub(crate) struct FlutterValve;

const DURATION: f64 = 0.95;

impl ReliefValve for FlutterValve {
    fn open(&self, core: &mut GasCore) {
        core.relief_time = DURATION;
        core.relief_strength = clamp(core.boost / (core.spec.boost_bar * 1e5), 0.0, 1.0);
        core.relief_phase = 0.0;
    }

    fn sound(&self, core: &mut GasCore, noise: f64) -> f64 {
        let t = DURATION - core.relief_time;
        core.relief_phase += (27.0 - 15.0 * t) * DT;
        core.relief_phase -= core.relief_phase.floor();
        let chop = (-core.relief_phase * 5.5).exp() * (1.0 - (-core.relief_phase * 60.0).exp());
        noise * core.relief_strength * chop * (-t * 2.6).exp() * 1.5
            + (2.0 * PI * core.turbo_phase * 0.5).sin()
                * chop
                * core.relief_strength
                * (-t * 3.0).exp()
                * 0.10
    }
}
