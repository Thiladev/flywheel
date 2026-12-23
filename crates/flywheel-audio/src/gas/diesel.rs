use super::{clamp, combustion::Combustion, cylinder::Cylinder, gas_core::GasCore};

/// Compression ignition: no throttle plate, the pedal meters the fuel.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Diesel;

impl Combustion for Diesel {
    fn arm(&self, core: &mut GasCore, c: &mut Cylinder) {
        c.burning = false;
        if !core.ignition || core.limiting || core.cranking {
            return;
        }
        let n = clamp(core.rpm() / core.spec.redline, 0.0, 1.0);
        let full = c.fresh * 1.75e6;
        c.heat = full
            * core.throttle.min(1.0)
            * (1.0 + core.spec.burn_variation * core.rng.gauss())
            * c.trim;
        let redline = core.spec.redline;
        if core.rpm() > redline * 0.97 {
            c.heat *= clamp((redline * 1.03 - core.rpm()) / (redline * 0.06), 0.0, 1.0);
        }
        c.burn_start = -9.0 - 7.0 * n;
        c.burn_degrees = 62.0;
        c.burning = c.heat > 0.0;
        c.burnt_share = 0.0;
        // The oxygen is used up.
        c.fresh *= 1.0 - 0.9 * clamp(c.heat / full.max(1e-9), 0.0, 1.0);
    }

    fn burnt(&self, u: f64, throttle: f64) -> f64 {
        // A premixed "clack", then the slow burn.
        let p = clamp(u / 0.085, 0.0, 1.0);
        let share = 0.34 - 0.20 * throttle;
        share * p * p * (3.0 - 2.0 * p) + (1.0 - share) * (1.0 - (-4.6 * u).exp())
    }

    fn govern(&self, pedal: f64, trim: f64, short: f64, _rate: f64) -> (f64, f64) {
        (
            clamp(pedal.max(clamp(trim + 0.30 * short, 0.0, 0.5)), 0.0, 1.0),
            0.0,
        )
    }

    fn trim_limits(&self) -> (f64, f64) {
        (0.35, 0.45)
    }

    fn plate(&self, _throttle: f64, _idle_air: f64) -> f64 {
        1.0
    }

    fn cuts_on_overrun(&self) -> bool {
        false
    }

    fn always_turbocharged(&self) -> bool {
        true
    }
}
