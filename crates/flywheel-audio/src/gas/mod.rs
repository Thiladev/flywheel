//! An engine sound made by simulating the gas in the engine: a port of Firing Order
//! (<https://github.com/Meenic/firing-order>, MIT licence, Copyright (c) 2026 Meenic; the licence
//! is in `license-firing-order.txt`).
//!
//! Every cylinder has a volume, pressure, temperature and mass of gas. Valves and ports open by
//! crank angle and let the gas through, fuel burns over a range of crank angle, and pressure
//! waves run along the intake runners, headers, mufflers and tailpipes and reflect at every
//! joint. What leaves the tailpipes and the inlet, and what rattles the block, is heard through
//! a set of microphones.
//!
//! The equations, constants and order of operations are the original's. What differs is who
//! turns the engine: there the simulation's own crankshaft, clutch, gearbox and car did, here
//! the game's drivetrain gives the revs, the throttle, the gear and the limiter. So the
//! original's car and gearbox are not here, nor its tyre and wind noise, and its idle governor
//! follows the net torque at idle instead of the revs, which it cannot change.

mod aspiration;
mod biquad;
mod blow_off_valve;
mod cabin_mic;
mod combustion;
mod controls;
mod cycle;
mod cylinder;
mod delay;
mod diesel;
mod engine_bay_mic;
mod exhaust;
mod extra;
mod flutter_valve;
mod following_turbo;
mod four_stroke;
mod gas_core;
mod gas_engine;
mod gas_preset;
mod gas_spec;
mod intake;
mod loose_flap;
mod mechanical;
mod microphone;
mod naturally_aspirated;
mod no_extra;
mod no_relief;
mod one_pole;
mod outside_mic;
mod petrol;
mod pipe;
mod propeller;
mod relief_valve;
mod rng;
mod roots_blower;
mod rotary;
mod studio;
mod turbocharger;
mod two_stroke;
mod valve;

#[cfg(test)]
mod tests;

pub use gas_engine::GasEngine;
pub use gas_preset::GasPreset;
pub use gas_spec::{CylinderSpec, EngineFacts, GasSpec, PipeSpec};
pub use microphone::{MicPosition, Microphone};

use core::f64::consts::PI;

/// The places to listen from, the default first.
pub static MIC_POSITIONS: [MicPosition; 3] = [
    MicPosition {
        id: "outside",
        build: || Box::new(outside_mic::OutsideMic),
    },
    MicPosition {
        id: "engine-bay",
        build: || Box::<engine_bay_mic::EngineBayMic>::default(),
    },
    MicPosition {
        id: "cabin",
        build: || Box::<cabin_mic::CabinMic>::default(),
    },
];

/// The output sample rate, Hz. The model's constants are written for it.
pub const GAS_RATE: u32 = 48_000;
/// The simulation's rate (twice the output's), and its step, s.
pub(crate) const SR: f64 = GAS_RATE as f64 * 2.0;
pub(crate) const DT: f64 = 1.0 / SR;
/// Atmospheric pressure, Pa.
pub(crate) const PATM: f64 = 101_325.0;
/// J/(kg K).
pub(crate) const RGAS: f64 = 287.0;
/// Heat capacity ratio (hot gas average).
pub(crate) const GAM: f64 = 1.33;

/// `x` held between `lo` and `hi`.
pub(crate) fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

pub(crate) fn smooth01(x: f64) -> f64 {
    let x = clamp(x, 0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// The coefficient of a one-pole low-pass at `cutoff` Hz run at `rate` Hz.
pub(crate) fn lowpass_coefficient(cutoff: f64, rate: f64) -> f64 {
    1.0 - (-2.0 * PI * cutoff / rate).exp()
}
