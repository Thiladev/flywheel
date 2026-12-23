use core::f64::consts::PI;

use super::{cycle::Cycle, cylinder::Cylinder, gas_core::GasCore};

/// The four-stroke piston engine, with smooth cam profiles.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FourStroke;

impl Cycle for FourStroke {
    fn opening(&self, phase: f64, open: f64, close: f64) -> f64 {
        let u = (phase - open) / (close - open);
        if u <= 0.0 || u >= 1.0 {
            return 0.0;
        }
        let s = (PI * u).sin();
        s * s * (1.35 - 0.35 * s * s)
    }

    fn step(&self, core: &mut GasCore, cylinder: &mut Cylinder, turned: f64) {
        let phase = core.phase_of(cylinder);
        let at = if phase > 360.0 { phase - 720.0 } else { phase };
        if cylinder.last_phase < -75.0 && at >= -75.0 {
            core.arm(cylinder);
        }
        core.valve_ticks(cylinder, phase);
        cylinder.last_phase = at;
        core.four_stroke_gas(cylinder, phase, at, turned);
    }
}
