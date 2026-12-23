//! A standing start at full throttle on a flat road, to see how a vehicle performs: how long it
//! takes to reach 100 km/h and how fast it ends up. It is for checking vehicle data, not for
//! driving; the road and the tyres are simple.

use crate::drivetrain::Input;
use crate::error::ConfigError;
use crate::gearbox::Gear;
use crate::models::GearboxType;
use crate::vehicle::{Vehicle, VehicleParams};

/// 100 km/h in m/s.
const HUNDRED_KMH: f64 = 100.0 / 3.6;
const STEP: f64 = 1.0 / 120.0;
const GRAVITY: f64 = 9.81;
/// A tyre's grip against the weight on the driven wheels, and the share of the weight on them.
/// Without them a big engine launches at several g.
const GRIP: f64 = 1.1;
const DRIVEN_WEIGHT_SHARE: f64 = 0.55;

/// What a standing start showed.
#[derive(Clone, Debug, PartialEq)]
pub struct Trial {
    /// Seconds to 100 km/h, or `None` if it never got there.
    pub zero_to_100: Option<f64>,
    /// The fastest the vehicle went, m/s.
    pub top_speed: f64,
    /// Seconds to 90 % of that, for how quickly it settles.
    pub time_to_90_percent_of_top: f64,
    /// Once a second: the time, the speed (m/s), the gear, the engine speed (rpm) and the boost.
    pub trace: Vec<(f64, f64, Gear, f64, f64)>,
}

/// Runs `params` from a standstill at full throttle for `seconds`, with the gearbox model
/// `gearbox` (a manual is driven by nothing, so only an automatic gets away).
///
/// # Errors
/// When the vehicle cannot be built.
pub fn full_throttle_run(
    params: &VehicleParams,
    gearbox: GearboxType,
    seconds: f64,
) -> Result<Trial, ConfigError> {
    let mut vehicle = Vehicle::build_params(params, 0.0, gearbox)?;
    let radius = vehicle.wheel_radius;
    let grip_force = GRIP * vehicle.mass * GRAVITY * DRIVEN_WEIGHT_SHARE;
    let mut speed = 0.0_f64;
    let mut trial = Trial {
        zero_to_100: None,
        top_speed: 0.0,
        time_to_90_percent_of_top: 0.0,
        trace: Vec::new(),
    };
    let mut speeds = Vec::new();
    let steps = (seconds / STEP) as usize;
    for step in 0..steps {
        let input = Input {
            throttle: 1.0,
            wheel_speed: speed / radius,
            external_wheel_torque: -vehicle.resistance(speed) * radius,
            ..Input::default()
        };
        let output = vehicle.drivetrain.step(STEP, &input);
        let drive = (output.wheel_torque / radius).min(grip_force);
        let force = drive - vehicle.resistance(speed);
        speed = (speed + force / vehicle.mass * STEP).max(0.0);
        let time = (step + 1) as f64 * STEP;
        if trial.zero_to_100.is_none() && speed >= HUNDRED_KMH {
            trial.zero_to_100 = Some(time);
        }
        trial.top_speed = trial.top_speed.max(speed);
        speeds.push(speed);
        if (step + 1) % 120 == 0 {
            trial
                .trace
                .push((time, speed, output.gear, output.engine_rpm(), output.boost));
        }
    }
    let target = 0.9 * trial.top_speed;
    trial.time_to_90_percent_of_top = speeds
        .iter()
        .position(|&s| s >= target)
        .map_or(seconds, |i| (i + 1) as f64 * STEP);
    Ok(trial)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::differential::DriveLayout;
    use crate::vehicle::{
        EngineTuning, GearboxTuning, Tuning, TurboDef, VehicleClass, VehicleSpec, resolve,
    };

    fn spec() -> VehicleSpec {
        VehicleSpec {
            class: VehicleClass::Car,
            diesel: false,
            mass: 1700.0,
            first_gear_acceleration: 12.8,
            gear_top_speeds: vec![15.0, 24.6, 34.2, 43.7],
            layout: DriveLayout::Rear,
        }
    }

    #[test]
    fn a_derived_car_reaches_100_and_settles_just_under_its_stock_top_speed() {
        let params = resolve(&spec(), &Tuning::default()).unwrap();
        let trial = full_throttle_run(&params, GearboxType::HYDRAULIC_AUTOMATIC, 60.0).unwrap();
        let time = trial.zero_to_100.expect("reaches 100 km/h");
        assert!((3.0..12.0).contains(&time), "{time}");
        assert!(
            (0.9..1.0).contains(&(trial.top_speed / 43.7)),
            "{}",
            trial.top_speed
        );
        assert!(trial.time_to_90_percent_of_top < 60.0);
    }

    #[test]
    fn a_stronger_engine_is_quicker() {
        let weak = Tuning {
            engine: EngineTuning {
                torque_curve: Some(vec![(1000.0, 150.0), (3000.0, 200.0), (6500.0, 150.0)]),
                ..EngineTuning::default()
            },
            ..Tuning::default()
        };
        let strong = Tuning {
            engine: EngineTuning {
                torque_curve: Some(vec![(1000.0, 400.0), (3000.0, 520.0), (6500.0, 400.0)]),
                ..EngineTuning::default()
            },
            ..Tuning::default()
        };
        let run = |tuning: &Tuning| {
            let params = resolve(&spec(), tuning).unwrap();
            full_throttle_run(&params, GearboxType::HYDRAULIC_AUTOMATIC, 60.0).unwrap()
        };
        let (weak, strong) = (run(&weak), run(&strong));
        assert!(strong.zero_to_100.unwrap() < weak.zero_to_100.unwrap());
    }

    #[test]
    fn long_gearing_does_not_let_the_vehicle_past_its_top_speed() {
        // An overdrive top gear, where the engine's pull is still rising at the top speed.
        let tuning = Tuning {
            engine: EngineTuning {
                torque_curve: Some(vec![
                    (1000.0, 220.0),
                    (2000.0, 265.0),
                    (3000.0, 295.0),
                    (4000.0, 305.0),
                    (5000.0, 280.0),
                    (5600.0, 250.0),
                ]),
                redline_rpm: Some(5600.0),
                ..EngineTuning::default()
            },
            gearbox: GearboxTuning {
                forward: Some(vec![2.92, 1.57, 1.0, 0.7]),
                final_drive: Some(2.84),
                ..GearboxTuning::default()
            },
            ..Tuning::default()
        };
        let params = resolve(&spec(), &tuning).unwrap();
        let trial = full_throttle_run(&params, GearboxType::HYDRAULIC_AUTOMATIC, 120.0).unwrap();
        assert!(trial.top_speed < 43.7, "{}", trial.top_speed);
        assert!(trial.top_speed > 0.8 * 43.7, "{}", trial.top_speed);
    }

    #[test]
    fn a_turbo_engine_gets_its_boost_during_a_standing_start_and_not_at_once() {
        let tuning = Tuning {
            engine: EngineTuning {
                torque_curve: Some(vec![
                    (1000.0, 200.0),
                    (3000.0, 330.0),
                    (4000.0, 350.0),
                    (6500.0, 280.0),
                ]),
                turbo: Some(TurboDef {
                    boost_bar: None,
                    unboosted_curve: vec![(1000.0, 110.0), (3000.0, 160.0), (6500.0, 150.0)],
                    boost_rpm: (2200.0, 3600.0),
                    spool_time: 0.9,
                    release_time: 0.5,
                    vent_time: 0.12,
                    boost_load: crate::power::DEFAULT_BOOST_LOAD,
                }),
                ..EngineTuning::default()
            },
            ..Tuning::default()
        };
        let params = resolve(&spec(), &tuning).unwrap();
        let trial = full_throttle_run(&params, GearboxType::HYDRAULIC_AUTOMATIC, 20.0).unwrap();
        let boost_at = |second: usize| trial.trace[second - 1].4;
        assert!(boost_at(1) < 0.6, "{}", boost_at(1));
        assert!(boost_at(6) > 0.9, "{}", boost_at(6));
        // The same engine without the turbo is slower.
        let plain = Tuning {
            engine: EngineTuning {
                torque_curve: Some(vec![(1000.0, 110.0), (3000.0, 160.0), (6500.0, 150.0)]),
                ..EngineTuning::default()
            },
            ..Tuning::default()
        };
        let plain = resolve(&spec(), &plain).unwrap();
        let plain = full_throttle_run(&plain, GearboxType::HYDRAULIC_AUTOMATIC, 20.0).unwrap();
        let (a, b) = (trial.zero_to_100, plain.zero_to_100);
        assert!(a.unwrap() < b.unwrap_or(f64::INFINITY), "{a:?} vs {b:?}");
    }
}
