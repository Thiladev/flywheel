use core::f64::consts::PI;

use super::{cycle::Cycle, cylinder::Cylinder, gas_core::GasCore};

/// The rotary engine: each rotor face is a chamber with a cycle of three crank turns, and ports.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rotary;

impl Cycle for Rotary {
    fn degrees(&self) -> f64 {
        1080.0
    }

    fn scale(&self) -> f64 {
        720.0 / 1080.0
    }

    fn keeps_its_cylinders(&self) -> bool {
        true
    }

    fn swept(&self, litres: f64, n: usize) -> f64 {
        // Three faces to a rotor.
        litres * 1e-3 / (n as f64 / 3.0)
    }

    fn breathers(&self, n: usize) -> usize {
        n / 3
    }

    fn displacement_factor(&self) -> f64 {
        2.0
    }

    fn volume(&self, core: &GasCore, degrees: f64) -> f64 {
        let a = degrees * PI / 180.0;
        core.clearance + core.swept * 0.5 * (1.0 - a.cos())
    }

    fn step(&self, core: &mut GasCore, cylinder: &mut Cylinder, turned: f64) {
        let phase = core.phase_of(cylinder);
        let at = if phase > 360.0 { phase - 720.0 } else { phase };
        if cylinder.last_phase < -75.0 && at >= -75.0 {
            core.arm(cylinder);
        }
        cylinder.last_phase = at;
        core.four_stroke_gas(cylinder, phase, at, turned);
    }
}
