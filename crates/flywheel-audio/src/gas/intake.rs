//! The intake manifold, the throttle and the air inlet.

use super::{
    DT, PATM, RGAS, clamp,
    gas_core::GasCore,
    valve::{ValveGas, valve_flow},
};

impl GasCore {
    /// Returns what the inlet radiates.
    pub(crate) fn step_intake(&mut self) -> f64 {
        self.duct.arrive(1.0);
        // The duct's engine end is at the throttle, its far end is the open inlet.
        let open = self.spec.combustion.plate(self.throttle, self.idle_air);
        let outside = PATM + self.boost + 2.0 * self.duct.out_near;
        let (flow, into) = valve_flow(
            ValveGas {
                pressure: self.plenum,
                temperature: 320.0,
                volume: self.plenum_volume,
                pipe_pressure: outside,
                pipe_temperature: 310.0,
                pipe_impedance: self.duct.z,
            },
            self.throttle_area * open,
        );
        let upstream = if flow >= 0.0 { self.plenum } else { outside };
        self.plenum += 1.4 * DT / self.plenum_volume
            * (self.runner_flow * self.plenum
                - flow / upstream.max(1e-3) * RGAS * 312.0 * upstream);
        if self.omega < 5.0 {
            self.plenum += (PATM - self.plenum) * DT * 3.0;
        }
        self.plenum = clamp(self.plenum, 0.12 * PATM, 6.0 * PATM);

        let noise = self.rng.bi();
        let hiss = self.intake_noise.lp(noise) * into.abs() * self.duct.z * 0.05;
        let back = -self.duct_tip.lp(self.duct.out_far) * 0.96;
        let heard = self.duct.out_far + back + hiss;
        self.duct
            .send(self.duct.out_near + self.duct.z * into, back);
        heard
    }
}
