use core::{
    f64::consts::{PI, TAU},
    fmt::Debug,
};

use super::{cylinder::Cylinder, gas_core::GasCore};

/// What the pistons (or rotors) of an engine do in a cycle: four strokes, two, or a rotary's.
pub(crate) trait Cycle: Debug + Send + Sync {
    /// Crank degrees in one cycle.
    fn degrees(&self) -> f64 {
        720.0
    }

    /// Scales its crank degrees to those of a four-stroke.
    fn scale(&self) -> f64 {
        1.0
    }

    /// Whether the cylinders are its own shape, which an engine's cylinder count does not change.
    fn keeps_its_cylinders(&self) -> bool {
        false
    }

    /// The displacement of each of `n` cylinders of an engine of `litres`, m3.
    fn swept(&self, litres: f64, n: usize) -> f64 {
        litres * 1e-3 / n as f64
    }

    /// How many of the `n` cylinders draw through the throttle at their own time.
    fn breathers(&self, n: usize) -> usize {
        n
    }

    /// Scales the throttle's area.
    fn throttle_scale(&self) -> f64 {
        1.0
    }

    /// The displacement that counts for torque and friction against the engine's litres.
    fn displacement_factor(&self) -> f64 {
        1.0
    }

    /// Power strokes per two turns, against a four-stroke's.
    fn power_per_cycle(&self) -> f64 {
        1.0
    }

    /// Radians of crank over which one displacement of work is done.
    fn friction_radians(&self) -> f64 {
        4.0 * PI
    }

    /// The share of the fresh charge lost with the gas that leaves.
    fn lost_charge(&self) -> f64 {
        1.0
    }

    /// The cylinder's volume at `degrees` after firing.
    fn volume(&self, core: &GasCore, degrees: f64) -> f64 {
        let a = degrees * PI / 180.0;
        let s = core.crank_radius * a.sin();
        core.clearance
            + core.piston_area
                * (core.crank_radius + core.rod
                    - core.crank_radius * a.cos()
                    - (core.rod * core.rod - s * s).sqrt())
    }

    /// The opening of a valve or port, 0 to 1, at `phase` between `open` and `close`.
    fn opening(&self, phase: f64, open: f64, close: f64) -> f64 {
        let u = (phase - open) / (close - open);
        if u <= 0.0 || u >= 1.0 {
            return 0.0;
        }
        (TAU / 2.0 * u).sin().sqrt()
    }

    /// Moves one cylinder on by a step of `turned` radians of crank.
    fn step(&self, core: &mut GasCore, cylinder: &mut Cylinder, turned: f64);
}
