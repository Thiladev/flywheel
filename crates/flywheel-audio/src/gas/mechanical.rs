//! The valve train, the block, the starter and the gears.

use core::f64::consts::PI;

use super::{DT, clamp, cylinder::Cylinder, gas_core::GasCore};

impl GasCore {
    /// The valves of a four-stroke closing, at `phase` degrees.
    pub(crate) fn valve_ticks(&mut self, c: &Cylinder, phase: f64) {
        let before = if c.last_phase < 0.0 {
            c.last_phase + 720.0
        } else {
            c.last_phase
        };
        let n = 0.25 + self.rpm() / self.spec.redline;
        if before < self.spec.ivc && phase >= self.spec.ivc {
            self.tick += n * n * (0.7 + 0.5 * self.rng.uni());
        }
        if before < self.spec.evc && phase >= self.spec.evc && before > 90.0 {
            self.tick += n * n * (0.5 + 0.5 * self.rng.uni());
        }
    }

    /// What the block radiates for a step, from the pressure changes `knock`.
    pub(crate) fn step_mechanical(&mut self, knock: f64) -> f64 {
        let k = self.knock_filter.hp(knock) * 2.2e-4;
        self.clunk -= self.clunk * DT * 420.0;
        let noise = self.rng.bi();
        let tick = self.tick_filter.lp(self.tick * (0.6 + noise));
        let excitation = k + tick * 2.0 + self.clunk * (0.7 + 0.6 * self.rng.bi());
        self.tick -= self.tick * DT * 2600.0;
        let y = self.block[0].run(excitation) * 1.2
            + self.block[1].run(excitation)
            + self.block[2].run(excitation) * 0.8;
        let mut heard = self.block_filter.lp(y) * self.mechanical_gain * self.spec.mech_level;
        if self.calibrating {
            return heard;
        }

        // Starter motor pinion whine.
        if self.cranking && self.spec.extra.starter_whines() {
            self.starter_phase += self.omega * 11.5 * DT;
            if self.starter_phase > 2.0 * PI {
                self.starter_phase -= 2.0 * PI;
            }
            let p = self.starter_phase;
            let s = p.sin()
                + 0.6 * (p * 2.0 + 0.4).sin()
                + 0.35 * (p * 5.0).sin()
                + 0.25 * self.rng.bi();
            heard += s * 0.05 * clamp(self.omega / 20.0, 0.0, 1.0);
        }
        // Straight-cut gears.
        if self.spec.gear_whine > 0.0 && self.gear > 0 && self.spec.extra.has_gears() {
            self.gear_phase +=
                self.speed * self.top_gear * (1.6 + 0.12 * f64::from(self.gear)) * 7.0 * DT;
            if self.gear_phase > 2.0 * PI {
                self.gear_phase -= 2.0 * PI * (self.gear_phase / (2.0 * PI)).floor();
            }
            let load = 0.3 + clamp(self.pedal_target, 0.0, 1.0);
            heard += (self.gear_phase.sin() + 0.4 * (2.0 * self.gear_phase).sin())
                * self.spec.gear_whine
                * load
                * 0.05
                * clamp(self.speed / 25.0, 0.0, 1.0);
        }
        heard
    }
}
