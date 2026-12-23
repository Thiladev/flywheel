use super::{clamp, gas_core::GasCore, relief_valve::ReliefValve};

/// Vents to the air: the "pssh".
#[derive(Clone, Copy, Debug)]
pub(crate) struct BlowOffValve;

const DURATION: f64 = 0.55;

impl ReliefValve for BlowOffValve {
    fn open(&self, core: &mut GasCore) {
        core.relief_time = DURATION;
        core.relief_strength = clamp(core.boost / (core.spec.boost_bar * 1e5), 0.0, 1.0);
        core.relief_phase = 0.0;
        core.turbo *= 0.8;
    }

    fn sound(&self, core: &mut GasCore, noise: f64) -> f64 {
        let t = DURATION - core.relief_time;
        noise * core.relief_strength * (-t * 8.5).exp() * (1.0 - (-t * 220.0).exp()) * 0.95
    }
}
