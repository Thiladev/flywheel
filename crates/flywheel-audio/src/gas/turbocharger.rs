use core::f64::consts::PI;

use super::{DT, aspiration::Aspiration, clamp, gas_core::GasCore};

#[derive(Clone, Copy, Debug)]
pub(crate) struct Turbocharger;

/// The pressure the shaft's speed makes, and the relief valve when the throttle snaps shut on it.
pub(crate) fn boost_and_vent(core: &mut GasCore) {
    core.boost = core.spec.boost_bar * 1e5 * core.turbo * core.turbo;
    if core.throttle_before - core.pedal_filtered > 0.35
        && core.boost > 0.22e5
        && core.relief_time <= 0.0
    {
        let relief = core.spec.relief;
        relief.open(core);
    }
    core.throttle_before += (core.pedal_filtered - core.throttle_before) * DT * 9.0;
}

impl Aspiration for Turbocharger {
    fn control(&self, core: &mut GasCore) {
        let drive = clamp(core.exhaust_mass_flow / core.full_exhaust_flow, 0.0, 1.6);
        let target = (drive.powf(0.8) * (0.25 + 0.75 * core.throttle)).min(1.0);
        let tau = if target > core.turbo { 0.55 } else { 0.85 } * core.spec.spool;
        core.turbo += (target - core.turbo) * DT / tau;
        boost_and_vent(core);
    }

    fn sound(&self, core: &mut GasCore) -> f64 {
        core.wobble += 0.0006 * (core.rng.bi() - core.wobble);
        // Turbo shaft speed.
        let speed = (250.0 + 2150.0 * core.turbo) / core.spec.spool.sqrt();
        core.turbo_phase += speed * (1.0 + 0.05 * core.wobble) * DT;
        core.turbo_phase -= core.turbo_phase.floor();
        let level = core.turbo.powf(1.6) * (0.35 + 0.65 * core.throttle);
        let mut y = ((2.0 * PI * core.turbo_phase).sin() * 0.55
            + 0.30 * (4.0 * PI * core.turbo_phase).sin())
            * level
            * 0.075
            * core.spec.whistle;
        // Compressor rush.
        let noise = core.rng.bi();
        y += core.whistle_filter.lp(noise) * level * core.turbo * 0.045 * core.spec.whistle;
        if core.relief_time > 0.0 {
            core.relief_time -= DT;
            let noise = core.rng.bi();
            let noise = core.relief_low.lp(noise);
            let noise = core.relief_high.hp(noise);
            let relief = core.spec.relief;
            y += relief.sound(core, noise);
        }
        y
    }

    fn turbocharged(&self) -> bool {
        true
    }
}
