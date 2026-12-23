use super::{PATM, clamp, combustion::Combustion, cylinder::Cylinder, gas_core::GasCore};

#[derive(Clone, Copy, Debug)]
pub(crate) struct Petrol;

impl Combustion for Petrol {
    fn arm(&self, core: &mut GasCore, c: &mut Cylinder) {
        let n = clamp(core.rpm() / core.spec.redline, 0.0, 1.0);
        let fresh = clamp(c.fresh / c.m.max(1e-9), 0.0, 1.0);
        let residual = 1.0 - fresh;
        // J per kg of mixture.
        let fuel_mix = 2.55e6;
        let mut late = 0.0;
        c.burning = false;

        // Exhaust gas left in the cylinder slows and sometimes kills the burn: lumpy idle.
        let dilution = clamp((residual - 0.16) / 0.40, 0.0, 1.0);
        // Combustion is steadier at full load than at idle.
        let steady = 1.0 - 0.65 * clamp(core.plenum / PATM, 0.0, 1.0);
        let mut efficiency = 1.0 - 0.45 * dilution
            + (core.spec.burn_variation * steady * 1.4 + 0.16 * dilution) * core.rng.gauss();
        let fire = core.spark && core.rng.uni() >= (dilution - 0.62) * 0.9;

        if fire && core.fuel_cut > 0.0 {
            // On the overrun a crackle tune fires a few cylinders very late, into the exhaust.
            if core.rng.uni() < core.spec.crackle * 0.45 * core.fuel_cut {
                late = 48.0 + 25.0 * core.rng.uni();
                efficiency *= 0.95;
            } else if core.rng.uni() < core.fuel_cut {
                core.banks[c.bank].fuel += c.fresh * core.spec.crackle * 0.6;
                return;
            }
        }
        if !fire {
            if !core.cranking {
                // Unburnt mixture leaves.
                core.banks[c.bank].fuel += c.fresh * (0.25 + core.spec.crackle);
            }
            return;
        }
        c.heat = c.fresh * fuel_mix * clamp(efficiency, 0.1, 1.25) * c.trim * core.idle_spark;
        let mut advance =
            9.0 + 17.0 * n + 6.0 * (1.0 - clamp(core.plenum / PATM, 0.0, 1.0)) - 6.0 * dilution;
        if core.spec.boost_bar > 0.0 {
            advance -= 5.0 * core.boost / (core.spec.boost_bar * 1e5);
        }
        c.burn_start = -advance + late;
        c.burn_degrees = core.spec.burn_degrees
            * (1.0 + 0.55 * dilution)
            * (1.0 + 0.08 * steady * core.rng.gauss());
        c.burning = true;
        c.burnt_share = 0.0;
        // Burnt: no longer fresh mixture.
        c.fresh *= 0.02;
    }

    fn govern(&self, pedal: f64, trim: f64, short: f64, rate: f64) -> (f64, f64) {
        (
            clamp(pedal, 0.0, 1.0),
            clamp(trim + 0.012 * short - 0.002 * rate, 0.0, 0.12),
        )
    }

    fn trim_limits(&self) -> (f64, f64) {
        (0.014, 0.08)
    }

    fn plate(&self, throttle: f64, idle_air: f64) -> f64 {
        (0.0004 + idle_air + throttle.powf(1.7)).min(1.0)
    }
}
