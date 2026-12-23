use core::f64::consts::PI;

use super::{
    DT, GAM, PATM, RGAS,
    cycle::Cycle,
    cylinder::Cylinder,
    gas_core::GasCore,
    valve::{ValveGas, valve_flow},
};

/// The two-stroke: ports, and the crankcase pumping the charge.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TwoStroke;

impl Cycle for TwoStroke {
    fn degrees(&self) -> f64 {
        360.0
    }

    fn throttle_scale(&self) -> f64 {
        1.4
    }

    fn power_per_cycle(&self) -> f64 {
        2.0
    }

    fn friction_radians(&self) -> f64 {
        2.0 * PI
    }

    fn lost_charge(&self) -> f64 {
        // The ports aim the fresh charge away from the exhaust, so mostly burnt gas leaves first.
        0.3
    }

    fn step(&self, core: &mut GasCore, c: &mut Cylinder, turned: f64) {
        let mut a = core.theta - c.fire_degrees;
        if a < 0.0 {
            a += 360.0;
        }
        let phase = if a > 180.0 { a - 360.0 } else { a };
        if c.last_phase < -75.0 && phase >= -75.0 {
            core.arm(c);
        }
        c.last_phase = phase;

        let volume = self.volume(core, a);
        let crankcase_volume = 2.5 * core.swept - (volume - core.clearance);
        let old = 2.5 * core.swept - (c.v - core.clearance);
        c.crankcase *= (old / crankcase_volume).powf(1.35);
        let under = c.crankcase;
        core.compress(c, volume, phase, turned, under);
        let evo = core.spec.evo;
        let area = core.exhaust_area * 2.3 * self.opening(a, evo, 360.0 - evo);
        core.exhaust_flow(c, area);

        // Transfer ports: crankcase to cylinder.
        let ivo = core.spec.ivo;
        let transfer = core.intake_area * 1.9 * self.opening(a, ivo, 360.0 - ivo);
        if transfer > 1e-9 {
            let (flow, _) = valve_flow(
                ValveGas {
                    pressure: c.p,
                    temperature: c.t,
                    volume: c.v,
                    pipe_pressure: c.crankcase,
                    pipe_temperature: 330.0,
                    pipe_impedance: GAM * c.crankcase * DT / crankcase_volume,
                },
                transfer,
            );
            core.intake_mass(c, flow);
            c.crankcase += GAM * RGAS * 330.0 * flow * DT / crankcase_volume;
        }
        // Reed valve: intake to crankcase, one way only.
        c.runner.arrive(1.0);
        let mut up = 0.0;
        let pipe_pressure = PATM + 2.0 * c.runner.out_near;
        if pipe_pressure > c.crankcase {
            let (flow, into) = valve_flow(
                ValveGas {
                    pressure: c.crankcase,
                    temperature: 330.0,
                    volume: crankcase_volume,
                    pipe_pressure,
                    pipe_temperature: 305.0,
                    pipe_impedance: c.runner.z,
                },
                core.intake_area * 1.1,
            );
            c.crankcase -= GAM * RGAS * 305.0 * flow * DT / crankcase_volume;
            up = into;
        }
        core.finish_runner(c, up);
    }
}
