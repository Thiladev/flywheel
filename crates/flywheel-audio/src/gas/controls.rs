//! The driver's feet, idle control, overrun and boost.

use super::{DT, clamp, gas_core::GasCore};

/// Their engine turns itself, and its idle trim settles where it holds the idle speed, which is
/// where the engine makes no net torque. Here the game turns the engine, so the trim follows the
/// net torque: this share of the peak torque counts as their whole speed error.
const TORQUE_FOR_FULL_ERROR: f64 = 0.15;
/// How much faster the trim moves than theirs, to settle soon after getting in.
const TRIM_HASTE: f64 = 2.0;

impl GasCore {
    pub(crate) fn pedals(&mut self) {
        let (up, down) = (self.spec.pedal_time, self.spec.pedal_time * 0.55);
        self.pedal += clamp(self.pedal_target - self.pedal, -DT / down, DT / up);
    }

    pub(crate) fn controls(&mut self) {
        let r = self.rpm();
        let (idle, red) = (self.spec.idle, self.spec.redline);
        let want = self.pedal;
        let k = if want > self.pedal_filtered {
            self.open_rate
        } else {
            self.close_rate
        };
        self.pedal_filtered += k * (want - self.pedal_filtered);

        // Idle governor: bleeds in just enough air (diesel: fuel) to keep the engine turning.
        let short = clamp((idle - r) / idle, -1.0, 1.0);
        // Idle speeds gained per second.
        self.rate += ((r - self.last_rpm) / (DT * idle) - self.rate) * DT * 12.0;
        self.last_rpm = r;
        let (speed, most) = self.spec.combustion.trim_limits();
        let rolling = self.gear > 0 && self.speed > 1.0;
        if self.ignition
            && !self.calibrating
            && !self.cranking
            && r < idle * 2.2
            && self.pedal_filtered < 0.03
            && !rolling
        {
            let needed = clamp(
                -self.net_torque / (TORQUE_FOR_FULL_ERROR * self.peak_torque),
                -0.3,
                0.4,
            );
            self.idle_trim = clamp(
                self.idle_trim + needed * DT * speed * TRIM_HASTE,
                0.0005,
                most,
            );
        }
        (self.throttle, self.idle_air) =
            self.spec
                .combustion
                .govern(self.pedal_filtered, self.idle_trim, short, self.rate);
        self.idle_spark = if r < idle * 1.5 && self.throttle < 0.05 {
            clamp(1.0 + 2.5 * short, 0.45, 1.25)
        } else {
            1.0
        };
        if !self.ignition {
            self.throttle = 0.0;
            self.idle_air = 0.0;
        }

        // Most injected engines stop fuelling when you lift off, and ease it back in near idle.
        self.overrun = want < 0.02
            && self.pedal_filtered < 0.08
            && self.spec.combustion.cuts_on_overrun()
            && r > idle * if self.overrun { 1.5 } else { 2.0 }
            && r <= red * 1.5;
        let ease = if self.overrun {
            7.0
        } else if want > 0.02 {
            -40.0
        } else {
            -4.0
        };
        self.fuel_cut = clamp(self.fuel_cut + DT * ease, 0.0, 1.0);
        self.spark = self.ignition && !self.limiting && !self.cranking;

        let aspiration = self.spec.aspiration;
        aspiration.control(self);
        let load = clamp(self.exhaust_mass_flow / self.full_exhaust_flow, 0.0, 1.0);
        self.warmth += (load - self.warmth) * DT * 1.2;
    }
}
