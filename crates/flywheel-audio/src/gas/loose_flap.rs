use core::f64::consts::PI;

use super::{DT, SR, clamp, extra::Extra, gas_core::GasCore};

/// Gas pressure pushes a loose flap open, the pressure drops, the flap slaps shut, and again.
/// Nothing times it: the pitch comes from its tension, which is never steady.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LooseFlap;

impl Extra for LooseFlap {
    fn replace_exhaust(&self, core: &mut GasCore, exhaust: &mut (f64, f64)) {
        let n = clamp(core.rpm() / core.spec.redline, 0.0, 1.0);
        // A long one runs out of pressure.
        core.tank += DT
            * if core.throttle > 0.05 {
                (0.25 - core.tank) / 3.0
            } else {
                (1.0 - core.tank) / 1.2
            };
        if core.leak > 0.0 {
            core.leak -= DT;
        } else if core.throttle < 0.05 && core.rng.uni() < DT * 0.35 {
            core.leak = 0.05 + 0.15 * core.rng.uni();
        }
        let to =
            core.throttle.sqrt() * (1.3 + 1.7 * core.tank) * if core.spark { 1.0 } else { 0.3 }
                + if core.leak > 0.0 { 1.25 } else { 0.0 };
        core.push += (to - core.push) * DT / if to > core.push { 0.02 } else { 0.25 };

        let noise = core.rng.bi();
        let tune = (50.0 + 45.0 * n)
            * (0.45 + 0.35 * core.push.min(3.0))
            * (30.0 * core.sway.lp(noise)).exp();
        let w = 2.0 * PI * tune;
        let open = 0.1 * (25.0 * core.flap_at.max(0.0)).tanh();
        let flow = open * core.gut.sqrt();
        core.gut = (core.gut + DT * (90.0 * (core.push - core.gut) - 3500.0 * flow)).max(0.0);
        let shut = core.flap_at < 0.0;
        core.flap_speed += DT
            * (w * w * (core.gut - core.grip - core.flap_at * if shut { 4.0 } else { 1.0 })
                - w * if shut { 1.6 } else { 0.25 } * core.flap_speed);
        core.flap_at += DT * core.flap_speed;
        if !shut && core.flap_at < 0.0 {
            // It sticks a little differently each time.
            let first = core.rng.uni();
            let double = core.rng.uni() < 0.12 * (1.6 - core.tank);
            core.grip = 1.0 + 0.22 * first * if double { 2.0 } else { 1.0 };
        }

        // The air is turbulent.
        let noise = core.rng.bi();
        let jet = flow * (1.0 + 0.10 * core.wet.lp(noise));
        let y = core.soft.lp((jet - core.flow_before) * SR / 2000.0);
        core.flow_before = jet;
        let out = y + 0.7 * core.cheeks.run(y);
        *exhaust = (out, out);
    }

    fn starter_whines(&self) -> bool {
        false
    }
}
