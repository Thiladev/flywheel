//! The original's nineteen engines, and how one is fitted to a game's engine.

use super::{
    blow_off_valve::BlowOffValve,
    diesel::Diesel,
    flutter_valve::FlutterValve,
    following_turbo::FollowingTurbo,
    gas_spec::{CylinderSpec, EngineFacts, GasSpec, PipeSpec},
    loose_flap::LooseFlap,
    naturally_aspirated::NaturallyAspirated,
    no_relief::NoRelief,
    propeller::Propeller,
    roots_blower::RootsBlower,
    rotary::Rotary,
    turbocharger::Turbocharger,
    two_stroke::TwoStroke,
};

/// The boost, bar, of a turbo added to a preset that has none.
const ADDED_BOOST: f64 = 1.0;

/// One of the original's engines.
#[derive(Debug)]
pub struct GasPreset {
    id: &'static str,
    name: &'static str,
    spec: fn() -> GasSpec,
}

impl PartialEq for GasPreset {
    fn eq(&self, other: &Self) -> bool {
        self.id == other.id
    }
}

/// Firing angles at even intervals over a cycle of `cycle` degrees.
fn even(n: usize, cycle: f64) -> Vec<f64> {
    (0..n).map(|i| i as f64 * cycle / n as f64).collect()
}

fn layout(degrees: &[f64], banks: &[usize], header_lengths: &[f64]) -> Vec<CylinderSpec> {
    degrees
        .iter()
        .enumerate()
        .map(|(i, &fire_degrees)| CylinderSpec {
            fire_degrees,
            bank: banks[i % banks.len()],
            header_length: header_lengths[i % header_lengths.len()],
            header: None,
        })
        .collect()
}

fn pipe(length: f64, diameter: f64, loss_cutoff: f64, gain: f64) -> PipeSpec {
    PipeSpec {
        length,
        diameter,
        loss_cutoff,
        gain,
    }
}

static PRESETS: [GasPreset; 19] = [
    GasPreset {
        id: "muscle-v8",
        name: "Muscle V8",
        spec: || GasSpec {
            cylinders: layout(
                &even(8, 720.0),
                &[0, 1, 1, 0, 1, 0, 0, 1],
                &[0.62, 0.78, 0.55, 0.85, 0.7, 0.6, 0.9, 0.66],
            ),
            litres: 6.2,
            bore_stroke: 1.12,
            idle: 680.0,
            redline: 6600.0,
            evo: 118.0,
            evc: 384.0,
            ivo: 338.0,
            ivc: 598.0,
            burn_variation: 0.05,
            header_diameter: 0.046,
            exhaust: vec![
                pipe(1.3, 0.07, 8000.0, 0.97),
                pipe(0.9, 0.068, 7000.0, 0.97),
                pipe(0.5, 0.15, 2600.0, 0.93),
                pipe(0.75, 0.066, 7000.0, 0.97),
            ],
            cross_after: Some(0),
            cross_mix: 0.45,
            crackle: 0.35,
            steepness: 0.9,
            vmax: 285.0,
            in_level: 0.3,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "supercharged-v8",
        name: "Supercharged V8",
        spec: || GasSpec {
            cylinders: layout(
                &even(8, 720.0),
                &[0, 1, 1, 0, 1, 0, 0, 1],
                &[0.75, 0.8, 0.7, 0.85, 0.78, 0.72, 0.88, 0.76],
            ),
            litres: 6.6,
            bore_stroke: 1.15,
            compression: 8.8,
            idle: 950.0,
            redline: 7200.0,
            evo: 108.0,
            evc: 392.0,
            ivo: 328.0,
            ivc: 604.0,
            burn_variation: 0.09,
            header_diameter: 0.052,
            exhaust: vec![
                pipe(0.45, 0.089, 12000.0, 0.99),
                pipe(0.35, 0.089, 12000.0, 0.99),
            ],
            steepness: 1.25,
            exhaust_noise: 1.3,
            crackle: 0.55,
            aspiration: &RootsBlower,
            boost_bar: 0.8,
            in_level: 0.5,
            whistle: 1.3,
            vmax: 300.0,
            shift_time: 0.16,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "flat-plane-v8",
        name: "Flat-plane V8",
        spec: || GasSpec {
            cylinders: layout(
                &even(8, 720.0),
                &[0, 1],
                &[0.62, 0.624, 0.628, 0.618, 0.622, 0.63, 0.625, 0.619],
            ),
            litres: 4.5,
            bore_stroke: 1.16,
            compression: 12.3,
            idle: 950.0,
            redline: 9000.0,
            breath: 1.2,
            evo: 122.0,
            evc: 380.0,
            ivo: 340.0,
            ivc: 600.0,
            header_diameter: 0.044,
            exhaust: vec![
                pipe(0.85, 0.064, 11000.0, 0.98),
                pipe(0.3, 0.115, 5500.0, 0.95),
                pipe(0.45, 0.058, 11000.0, 0.98),
            ],
            cross_after: Some(0),
            cross_mix: 0.25,
            steepness: 1.15,
            crackle: 0.45,
            runner_length: 0.24,
            in_level: 0.42,
            vmax: 325.0,
            shift_time: 0.08,
            pedal_time: 0.16,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "exotic-v10",
        name: "Exotic V10",
        spec: || GasSpec {
            cylinders: layout(
                &even(10, 720.0),
                &[0, 1],
                &[
                    0.6, 0.606, 0.612, 0.597, 0.609, 0.603, 0.598, 0.614, 0.607, 0.601,
                ],
            ),
            litres: 5.2,
            bore_stroke: 0.91,
            compression: 12.5,
            idle: 900.0,
            redline: 8700.0,
            breath: 1.2,
            evo: 122.0,
            evc: 380.0,
            ivo: 342.0,
            ivc: 600.0,
            header_diameter: 0.042,
            exhaust: vec![
                pipe(1.0, 0.066, 10000.0, 0.98),
                pipe(0.35, 0.125, 4500.0, 0.94),
                pipe(0.5, 0.06, 10000.0, 0.98),
            ],
            cross_after: Some(0),
            cross_mix: 0.35,
            steepness: 1.1,
            crackle: 0.6,
            in_level: 0.42,
            vmax: 325.0,
            shift_time: 0.08,
            pedal_time: 0.16,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "grand-tourer-v12",
        name: "Grand Tourer V12",
        spec: || GasSpec {
            cylinders: layout(
                &even(12, 720.0),
                &[0, 1],
                &[
                    0.575, 0.58, 0.586, 0.572, 0.588, 0.581, 0.577, 0.585, 0.583, 0.574, 0.59,
                    0.579,
                ],
            ),
            litres: 6.5,
            bore_stroke: 1.2,
            compression: 12.0,
            idle: 850.0,
            redline: 8500.0,
            breath: 1.15,
            evo: 124.0,
            evc: 378.0,
            ivo: 344.0,
            ivc: 596.0,
            header_diameter: 0.042,
            exhaust: vec![
                pipe(1.1, 0.066, 10000.0, 0.98),
                pipe(0.4, 0.13, 4500.0, 0.94),
                pipe(0.55, 0.06, 10000.0, 0.98),
            ],
            cross_after: Some(0),
            cross_mix: 0.2,
            steepness: 1.1,
            crackle: 0.4,
            in_level: 0.45,
            vmax: 340.0,
            shift_time: 0.1,
            pedal_time: 0.17,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "grand-prix-v10",
        name: "Grand Prix V10",
        spec: || GasSpec {
            cylinders: layout(
                &even(10, 720.0),
                &[0, 1],
                &[
                    0.42, 0.421, 0.422, 0.419, 0.42, 0.422, 0.421, 0.419, 0.422, 0.42,
                ],
            ),
            litres: 3.0,
            bore_stroke: 2.3,
            compression: 13.0,
            rod_ratio: 2.6,
            idle: 4200.0,
            redline: 18500.0,
            breath: 1.35,
            evo: 112.0,
            evc: 396.0,
            ivo: 324.0,
            ivc: 612.0,
            burn_variation: 0.05,
            burn_degrees: 60.0,
            friction: 1.7,
            header_diameter: 0.05,
            exhaust: vec![
                pipe(0.22, 0.074, 18000.0, 0.99),
                pipe(0.18, 0.078, 18000.0, 0.99),
            ],
            steepness: 1.4,
            exhaust_noise: 0.8,
            crackle: 0.5,
            runner_length: 0.13,
            plenum: 9.0,
            duct_length: 0.25,
            in_level: 0.4,
            mech_level: 0.14,
            gear_whine: 0.9,
            vmax: 350.0,
            shift_time: 0.045,
            block: [1400.0, 2900.0, 5200.0],
            pedal_time: 0.12,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "air-cooled-flat-six",
        name: "Air-cooled Flat-six",
        spec: || GasSpec {
            cylinders: layout(
                &even(6, 720.0),
                &[0, 1],
                &[0.4, 0.44, 0.52, 0.42, 0.47, 0.5],
            ),
            litres: 3.6,
            bore_stroke: 1.31,
            compression: 11.3,
            idle: 850.0,
            redline: 7600.0,
            evo: 122.0,
            evc: 380.0,
            ivo: 342.0,
            ivc: 596.0,
            burn_variation: 0.045,
            header_diameter: 0.044,
            exhaust: vec![
                pipe(0.55, 0.06, 9000.0, 0.97),
                pipe(0.32, 0.13, 3600.0, 0.93),
                pipe(0.35, 0.062, 9000.0, 0.97),
            ],
            cross_after: Some(1),
            cross_mix: 0.6,
            steepness: 1.1,
            crackle: 0.4,
            in_level: 0.45,
            mech_level: 0.3,
            vmax: 300.0,
            shift_time: 0.18,
            block: [1100.0, 2400.0, 4300.0],
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "turbo-straight-six",
        name: "Turbo Straight-six",
        spec: || GasSpec {
            cylinders: layout(&even(6, 720.0), &[0], &[0.45, 0.42, 0.5, 0.44, 0.52, 0.47]),
            litres: 3.0,
            compression: 8.8,
            idle: 820.0,
            redline: 7800.0,
            header_diameter: 0.044,
            exhaust: vec![
                pipe(0.18, 0.055, 3500.0, 0.82),
                pipe(1.8, 0.089, 7000.0, 0.97),
                pipe(0.45, 0.17, 3000.0, 0.94),
                pipe(0.55, 0.089, 8000.0, 0.97),
            ],
            crackle: 0.7,
            exhaust_noise: 1.2,
            aspiration: &Turbocharger,
            boost_bar: 1.4,
            spool: 1.35,
            relief: &BlowOffValve,
            whistle: 1.2,
            in_level: 0.4,
            vmax: 300.0,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "rally-five",
        name: "Rally Five-cylinder",
        spec: || GasSpec {
            cylinders: layout(&even(5, 720.0), &[0], &[0.4, 0.52, 0.46, 0.58, 0.43]),
            litres: 2.2,
            bore_stroke: 0.94,
            compression: 8.0,
            idle: 1050.0,
            redline: 8000.0,
            evo: 116.0,
            evc: 386.0,
            ivo: 334.0,
            ivc: 600.0,
            burn_variation: 0.07,
            header_diameter: 0.044,
            exhaust: vec![
                pipe(0.16, 0.055, 5000.0, 0.86),
                pipe(1.7, 0.08, 10000.0, 0.98),
                pipe(0.5, 0.076, 10000.0, 0.98),
            ],
            steepness: 1.25,
            crackle: 1.0,
            exhaust_noise: 1.2,
            aspiration: &Turbocharger,
            boost_bar: 1.5,
            spool: 1.2,
            relief: &FlutterValve,
            whistle: 1.2,
            in_level: 0.45,
            gear_whine: 0.7,
            vmax: 220.0,
            shift_time: 0.12,
            pedal_time: 0.14,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "hot-hatch-four",
        name: "Hot Hatch Four",
        spec: || GasSpec {
            cylinders: layout(&even(4, 720.0), &[0], &[0.6, 0.64, 0.62, 0.66]),
            litres: 2.0,
            compression: 11.5,
            idle: 850.0,
            redline: 8400.0,
            breath: 1.15,
            evo: 124.0,
            evc: 378.0,
            ivo: 344.0,
            ivc: 598.0,
            header_diameter: 0.042,
            exhaust: vec![
                pipe(1.9, 0.06, 8000.0, 0.97),
                pipe(0.45, 0.15, 3000.0, 0.93),
                pipe(0.4, 0.056, 8000.0, 0.97),
            ],
            crackle: 0.3,
            in_level: 0.6,
            vmax: 235.0,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "boxer-four-turbo",
        name: "Boxer Four Turbo",
        spec: || GasSpec {
            cylinders: layout(&even(4, 720.0), &[0], &[0.5, 0.58, 1.35, 1.48]),
            litres: 2.5,
            bore_stroke: 1.26,
            compression: 8.4,
            idle: 780.0,
            redline: 6900.0,
            burn_variation: 0.06,
            header_diameter: 0.044,
            exhaust: vec![
                pipe(0.22, 0.055, 3500.0, 0.88),
                pipe(1.9, 0.076, 6500.0, 0.97),
                pipe(0.45, 0.165, 2600.0, 0.94),
                pipe(0.45, 0.076, 7000.0, 0.97),
            ],
            steepness: 0.9,
            crackle: 0.6,
            aspiration: &Turbocharger,
            boost_bar: 1.0,
            spool: 0.9,
            relief: &BlowOffValve,
            in_level: 0.32,
            vmax: 250.0,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "twin-rotor-rotary",
        name: "Twin-rotor Rotary",
        spec: || GasSpec {
            cylinders: vec![
                CylinderSpec {
                    fire_degrees: 0.0,
                    bank: 0,
                    header_length: 0.56,
                    header: Some(0),
                },
                CylinderSpec {
                    fire_degrees: 360.0,
                    bank: 0,
                    header_length: 0.56,
                    header: Some(0),
                },
                CylinderSpec {
                    fire_degrees: 720.0,
                    bank: 0,
                    header_length: 0.56,
                    header: Some(0),
                },
                CylinderSpec {
                    fire_degrees: 180.0,
                    bank: 0,
                    header_length: 0.62,
                    header: Some(1),
                },
                CylinderSpec {
                    fire_degrees: 540.0,
                    bank: 0,
                    header_length: 0.62,
                    header: Some(1),
                },
                CylinderSpec {
                    fire_degrees: 900.0,
                    bank: 0,
                    header_length: 0.62,
                    header: Some(1),
                },
            ],
            cycle: &Rotary,
            litres: 1.3,
            compression: 9.4,
            idle: 1150.0,
            redline: 9200.0,
            breath: 1.1,
            evo: 112.0,
            evc: 380.0,
            ivo: 338.0,
            ivc: 592.0,
            burn_variation: 0.08,
            burn_degrees: 66.0,
            header_diameter: 0.05,
            exhaust: vec![
                pipe(1.7, 0.07, 11000.0, 0.98),
                pipe(0.35, 0.12, 6000.0, 0.95),
                pipe(0.35, 0.07, 11000.0, 0.98),
            ],
            steepness: 1.4,
            crackle: 0.8,
            exhaust_noise: 1.2,
            in_level: 0.45,
            mech_level: 0.08,
            vmax: 260.0,
            pedal_time: 0.16,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "cruiser-v-twin",
        name: "Cruiser V-twin",
        spec: || GasSpec {
            cylinders: layout(&[0.0, 315.0], &[0, 0], &[0.45, 0.62]),
            litres: 1.8,
            bore_stroke: 0.9,
            compression: 9.6,
            idle: 780.0,
            redline: 5600.0,
            evo: 116.0,
            evc: 388.0,
            ivo: 332.0,
            ivc: 604.0,
            burn_variation: 0.09,
            header_diameter: 0.046,
            exhaust: vec![
                pipe(0.5, 0.05, 12000.0, 0.98),
                pipe(0.45, 0.07, 9000.0, 0.96),
                pipe(0.08, 0.054, 12000.0, 0.99),
            ],
            steepness: 1.4,
            exhaust_noise: 1.5,
            crackle: 0.35,
            in_level: 0.35,
            mech_level: 0.22,
            runner_length: 0.16,
            plenum: 0.7,
            vmax: 185.0,
            block: [700.0, 1500.0, 3100.0],
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "superbike-four",
        name: "Superbike Four",
        spec: || GasSpec {
            cylinders: layout(&even(4, 720.0), &[0], &[0.48, 0.484, 0.478, 0.486]),
            litres: 1.0,
            bore_stroke: 1.55,
            compression: 13.0,
            rod_ratio: 2.0,
            idle: 1300.0,
            redline: 14000.0,
            breath: 1.3,
            evo: 118.0,
            evc: 386.0,
            ivo: 334.0,
            ivc: 606.0,
            friction: 1.4,
            header_diameter: 0.036,
            exhaust: vec![
                pipe(0.7, 0.052, 13000.0, 0.98),
                pipe(0.3, 0.085, 6500.0, 0.95),
                pipe(0.08, 0.052, 13000.0, 0.99),
            ],
            steepness: 1.25,
            crackle: 0.6,
            runner_length: 0.15,
            plenum: 2.2,
            duct_length: 0.3,
            in_level: 0.55,
            vmax: 299.0,
            shift_time: 0.055,
            block: [1300.0, 2700.0, 4800.0],
            pedal_time: 0.13,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "two-stroke-dirt-bike",
        name: "Two-stroke Dirt Bike",
        spec: || GasSpec {
            cylinders: layout(&[0.0], &[0], &[0.18]),
            cycle: &TwoStroke,
            litres: 0.2,
            friction: 1.5,
            bore_stroke: 0.92,
            compression: 8.5,
            idle: 1700.0,
            redline: 9200.0,
            breath: 1.6,
            evo: 86.0,
            ivo: 116.0,
            burn_variation: 0.1,
            burn_degrees: 46.0,
            header_diameter: 0.04,
            exhaust: vec![
                pipe(0.2, 0.052, 12000.0, 0.99),
                pipe(0.16, 0.078, 12000.0, 0.99),
                pipe(0.22, 0.11, 12000.0, 0.99),
                pipe(0.1, 0.06, 12000.0, 0.99),
                pipe(0.22, 0.026, 12000.0, 0.98),
                pipe(0.24, 0.036, 6500.0, 0.95),
            ],
            steepness: 1.2,
            crackle: 0.25,
            runner_length: 0.12,
            plenum: 0.6,
            duct_length: 0.25,
            in_level: 0.4,
            mech_level: 0.2,
            vmax: 125.0,
            shift_time: 0.09,
            block: [1300.0, 2800.0, 5000.0],
            pedal_time: 0.12,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "semi-truck-diesel",
        name: "Semi-truck Diesel",
        spec: || GasSpec {
            cylinders: layout(&even(6, 720.0), &[0], &[0.4, 0.45, 0.5, 0.42, 0.48, 0.52]),
            combustion: &Diesel,
            litres: 13.0,
            bore_stroke: 0.81,
            compression: 16.5,
            idle: 600.0,
            redline: 2150.0,
            evo: 126.0,
            evc: 372.0,
            ivo: 348.0,
            ivc: 580.0,
            burn_variation: 0.05,
            friction: 1.3,
            header_diameter: 0.055,
            exhaust: vec![
                pipe(0.25, 0.08, 2600.0, 0.85),
                pipe(2.2, 0.127, 5000.0, 0.97),
                pipe(0.9, 0.26, 2200.0, 0.93),
                pipe(1.6, 0.127, 5000.0, 0.97),
            ],
            steepness: 0.8,
            aspiration: &Turbocharger,
            boost_bar: 1.9,
            spool: 1.9,
            whistle: 1.8,
            plenum: 12.0,
            in_level: 0.3,
            mech_level: 0.62,
            vmax: 105.0,
            shift_time: 0.45,
            block: [620.0, 1450.0, 2700.0],
            pedal_time: 0.3,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "radial-aircraft",
        name: "Radial Aircraft",
        spec: || GasSpec {
            cylinders: layout(
                &even(9, 720.0),
                &[0],
                &[0.35, 0.48, 0.62, 0.75, 0.9, 0.42, 0.55, 0.7, 0.82],
            ),
            litres: 30.0,
            bore_stroke: 0.89,
            compression: 6.7,
            idle: 520.0,
            redline: 2400.0,
            evo: 112.0,
            evc: 390.0,
            ivo: 338.0,
            ivc: 600.0,
            burn_variation: 0.13,
            header_diameter: 0.072,
            exhaust: vec![pipe(0.6, 0.12, 9000.0, 0.98), pipe(0.4, 0.12, 9000.0, 0.98)],
            steepness: 1.1,
            crackle: 0.3,
            exhaust_noise: 0.7,
            air_cutoff: 3200.0,
            plenum: 14.0,
            runner_length: 0.6,
            in_level: 0.2,
            mech_level: 0.22,
            extra: &Propeller,
            prop_gear: 0.5625,
            prop_blades: 3,
            prop_level: 0.75,
            block: [520.0, 1200.0, 2400.0],
            pedal_time: 0.9,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "fighter-v12",
        name: "Fighter-plane V12",
        spec: || GasSpec {
            cylinders: layout(
                &even(12, 720.0),
                &[0, 11, 4, 7, 2, 9, 5, 6, 1, 10, 3, 8],
                &[0.16],
            ),
            litres: 27.0,
            bore_stroke: 0.9,
            compression: 6.0,
            idle: 600.0,
            redline: 3000.0,
            evo: 114.0,
            evc: 384.0,
            ivo: 340.0,
            ivc: 598.0,
            burn_variation: 0.1,
            header_diameter: 0.062,
            exhaust: vec![pipe(0.16, 0.066, 14000.0, 0.99)],
            steepness: 1.3,
            crackle: 0.35,
            exhaust_noise: 0.35,
            air_cutoff: 1600.0,
            plenum: 14.0,
            runner_length: 0.4,
            aspiration: &RootsBlower,
            boost_bar: 0.6,
            whistle: 0.35,
            in_level: 0.25,
            mech_level: 0.2,
            extra: &Propeller,
            prop_gear: 0.477,
            prop_blades: 4,
            prop_level: 0.5,
            block: [600.0, 1300.0, 2600.0],
            pedal_time: 0.8,
            ..GasSpec::default()
        },
    },
    GasPreset {
        id: "fart-engine",
        name: "Fart Engine",
        spec: || GasSpec {
            cylinders: layout(&[0.0], &[0], &[0.05]),
            cycle: &TwoStroke,
            litres: 0.1,
            compression: 7.0,
            idle: 1500.0,
            redline: 8000.0,
            friction: 1.5,
            breath: 1.6,
            evo: 86.0,
            ivo: 116.0,
            burn_variation: 0.25,
            burn_degrees: 60.0,
            extra: &LooseFlap,
            header_diameter: 0.04,
            exhaust: vec![
                pipe(0.1, 0.034, 2600.0, 0.9),
                pipe(0.05, 0.045, 2600.0, 0.9),
            ],
            crackle: 0.4,
            runner_length: 0.12,
            plenum: 0.6,
            duct_length: 0.25,
            in_level: 0.0,
            mech_level: 0.0,
            vmax: 40.0,
            shift_time: 0.15,
            pedal_time: 0.1,
            ..GasSpec::default()
        },
    },
];

impl GasPreset {
    /// Every preset, in the original's order.
    #[must_use]
    pub fn all() -> &'static [Self] {
        &PRESETS
    }

    #[must_use]
    pub fn by_id(id: &str) -> Option<&'static Self> {
        PRESETS.iter().find(|preset| preset.id == id)
    }

    /// The preset for an engine of which only the cylinder count is known.
    #[must_use]
    pub fn for_cylinders(cylinders: u32) -> &'static Self {
        let id = match cylinders {
            1 => "two-stroke-dirt-bike",
            2 => "cruiser-v-twin",
            5 => "rally-five",
            6 => "turbo-straight-six",
            8 => "muscle-v8",
            10 => "exotic-v10",
            12 => "grand-tourer-v12",
            _ => "hot-hatch-four",
        };
        Self::by_id(id).unwrap_or(&PRESETS[0])
    }

    #[must_use]
    pub fn id(&self) -> &'static str {
        self.id
    }

    #[must_use]
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// The engine exactly as the original has it.
    #[must_use]
    pub fn spec(&self) -> GasSpec {
        (self.spec)()
    }

    /// This preset made into the engine `facts` describe: its revs, its displacement, its
    /// turbo or lack of one, and its number of cylinders. A turbo the game has follows the
    /// game's boost; a diesel's without one spools itself.
    #[must_use]
    pub fn fitted(&self, facts: EngineFacts) -> GasSpec {
        let mut spec = self.spec();
        let n = facts.cylinders.clamp(1, 12) as usize;
        let own = spec.cylinders.len();
        let mut litres = spec.litres;
        if n != own && !spec.cycle.keeps_its_cylinders() {
            // The preset's banks and headers, round the new number at even intervals.
            let banks: Vec<usize> = spec.cylinders.iter().map(|c| c.bank).collect();
            let lengths: Vec<f64> = spec.cylinders.iter().map(|c| c.header_length).collect();
            spec.cylinders = layout(&even(n, spec.cycle.degrees()), &banks, &lengths);
            litres *= n as f64 / own as f64;
        }
        spec.litres = facts.litres.unwrap_or(litres);
        spec.idle = facts.idle_rpm;
        spec.redline = facts.redline_rpm;
        let turbo = facts.turbo || spec.combustion.always_turbocharged();
        if turbo && !spec.aspiration.turbocharged() {
            spec.aspiration = &Turbocharger;
            spec.boost_bar = ADDED_BOOST;
            spec.spool = 1.0;
            spec.relief = &BlowOffValve;
        }
        if facts.turbo {
            // The game works out the boost, so that it is heard as it is felt.
            spec.aspiration = &FollowingTurbo;
        } else if !turbo && spec.aspiration.turbocharged() {
            spec.aspiration = &NaturallyAspirated;
            spec.boost_bar = 0.0;
            spec.relief = &NoRelief;
        }
        spec
    }
}
