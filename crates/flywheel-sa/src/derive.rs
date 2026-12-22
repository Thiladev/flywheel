//! Phase 4: a drivetrain for a vehicle that has only SA's stock handling numbers.
//!
//! SA has no engine model: a car is a mass, an acceleration, and a table of the speed at which
//! each gear tops out. This reads those into a [`VehicleSpec`]; `flywheel-drivetrain` turns it
//! into the engine, clutch and gearbox, so that the car still accelerates and tops out about like
//! it does in the stock game, but through a real engine.
//!
//! Pure logic, no game memory: tested on any host.

use flywheel_drivetrain::{
    DriveLayout, GearboxType, Tuning, Vehicle, VehicleClass, VehicleSpec, resolve,
};

use crate::stock::VehicleInfo;

/// Game velocity units (metres per 1/50 s) to metres per second.
pub const UNITS_TO_MS: f64 = 50.0;

/// The class of vehicle for a `CVehicle::m_nVehicleType`, or `None` for vehicles Flywheel leaves
/// alone (boats, aircraft, trains, trailers and the BMX, which has no engine).
pub fn class_for_vehicle_type(vehicle_type: u32) -> Option<VehicleClass> {
    match vehicle_type {
        0..=2 => Some(VehicleClass::Car), // automobile, monster truck, quad
        9 => Some(VehicleClass::Bike),
        _ => None,
    }
}

/// SA's handling flag bits that make the game boost a vehicle's thrust, and how much (the thrust
/// is multiplied by `1 + boost`).
const FLAG_BIG_BOOST: u32 = 0x1;
const BIG_BOOST: f64 = 5.0;
const FLAG_BOOST: u32 = 0x2;
const BOOST: f64 = 4.0;
const NO_FLAG_BOOST: f64 = 3.0;

/// [`build_tuned`] with nothing tuned.
///
/// # Errors
/// When the stock data cannot be turned into a working drivetrain.
pub fn build(
    info: &VehicleInfo,
    class: VehicleClass,
    speed: f64,
    gearbox: GearboxType,
) -> Result<Vehicle, String> {
    build_tuned(info, class, speed, gearbox, &Tuning::default())
}

/// The vehicle's spec: what the game's stock handling says about it.
///
/// # Errors
/// When the stock data is unusable.
pub fn spec_for(info: &VehicleInfo, class: VehicleClass) -> Result<VehicleSpec, String> {
    let gears = usize::from(info.gear_count);
    let mass = f64::from(info.mass);
    let accel = f64::from(info.engine_acceleration);
    let max_velocity = f64::from(info.max_velocity) * UNITS_TO_MS;
    if !(1..=5).contains(&gears) {
        return Err(format!("{} forward gears", info.gear_count));
    }
    if ![mass, accel, max_velocity].iter().all(|v| v.is_finite())
        || mass <= 0.0
        || accel <= 0.0
        || max_velocity <= 0.0
    {
        return Err(format!(
            "mass {mass}, engine acceleration {accel}, max velocity {max_velocity}"
        ));
    }

    // The speed each gear tops out at. If the table is not usable, spread the gears the way the
    // game does when it makes up a table itself.
    let mut tops: Vec<f64> = (1..=gears)
        .map(|g| f64::from(info.gears[g][0]) * UNITS_TO_MS)
        .collect();
    let usable = tops[0] > 0.0 && tops.windows(2).all(|pair| pair[0] < pair[1]);
    if !usable {
        let half_gear = 0.5 * max_velocity / gears as f64;
        tops = (1..=gears)
            .map(|g| g as f64 * (max_velocity - half_gear) / gears as f64 + half_gear)
            .collect();
    }

    // The stock first-gear acceleration. The game's thrust is multiplied by the number of driven
    // wheels touching the ground.
    let boost = if info.handling_flags & FLAG_BIG_BOOST != 0 {
        BIG_BOOST
    } else if info.handling_flags & FLAG_BOOST != 0 {
        BOOST
    } else {
        NO_FLAG_BOOST
    };
    let driven_wheels = match (class, info.drive_type) {
        (VehicleClass::Bike, _) => 1.0,
        (VehicleClass::Car, b'4') => 4.0,
        (VehicleClass::Car, _) => 2.0,
    };
    let layout = match (class, info.drive_type) {
        (VehicleClass::Car, b'F') => DriveLayout::Front,
        (VehicleClass::Car, b'4') => DriveLayout::All { front_share: 0.5 },
        _ => DriveLayout::Rear,
    };
    Ok(VehicleSpec {
        class,
        diesel: info.engine_type == b'D',
        mass,
        first_gear_acceleration: 1000.0 * accel * (1.0 + boost) * driven_wheels,
        gear_top_speeds: tops,
        layout,
    })
}

/// Builds the vehicle for `info`, already moving at `speed` m/s along its length (negative
/// backwards), with `tuning` on top of what the stock data gives: see [`Vehicle::build_params`].
///
/// # Errors
/// When the stock data and the tuning cannot be turned into a working drivetrain.
pub fn build_tuned(
    info: &VehicleInfo,
    class: VehicleClass,
    speed: f64,
    gearbox: GearboxType,
    tuning: &Tuning,
) -> Result<Vehicle, String> {
    if !speed.is_finite() {
        return Err(format!("speed {speed}"));
    }
    let spec = spec_for(info, class)?;
    let params = resolve(&spec, tuning).map_err(|e| e.to_string())?;
    Vehicle::build_params(&params, speed, gearbox).map_err(|e| e.to_string())
}

#[cfg(test)]
pub mod fixtures {
    //! The real stock handling of cars and bikes, from the phase 2 log.

    use super::*;

    /// Builds a `VehicleInfo` from a log line's numbers. The gear table is in km/h, per gear
    /// (0 is reverse): the maximum velocity only.
    #[allow(clippy::too_many_arguments)]
    fn info(
        model: i16,
        mass: f32,
        drive_type: u8,
        engine_acceleration: f32,
        max_velocity: f32,
        table_kmh: &[f32],
    ) -> VehicleInfo {
        let mut gears = [[0.0; 3]; 6];
        for (gear, kmh) in table_kmh.iter().enumerate() {
            gears[gear][0] = kmh / 3.6 / 50.0;
        }
        VehicleInfo {
            model,
            mass,
            drag_mult: 2.0,
            velocity_frequency: 1.0,
            brake_deceleration: 0.0,
            handling_flags: 0,
            gear_count: (table_kmh.len() - 1) as u8,
            drive_type,
            engine_type: b'P',
            engine_acceleration,
            engine_inertia: 10.0,
            max_velocity,
            gears,
        }
    }

    /// Broadway: 1700 kg, rear-wheel drive, 4 gears.
    pub fn broadway() -> VehicleInfo {
        info(
            575,
            1700.0,
            b'R',
            0.0016,
            0.8747,
            &[-39.4, 54.1, 88.6, 123.0, 157.4],
        )
    }

    /// Regina: 1500 kg, front-wheel drive, 4 gears.
    pub fn regina() -> VehicleInfo {
        info(
            479,
            1500.0,
            b'F',
            0.0013,
            0.7760,
            &[-36.0, 48.0, 78.6, 109.1, 139.7],
        )
    }

    /// HPV1000: a 500 kg bike with 5 gears.
    pub fn hpv1000() -> VehicleInfo {
        info(
            523,
            500.0,
            b'R',
            0.0040,
            0.9187,
            &[-9.0, 46.3, 76.1, 105.8, 135.6, 165.4],
        )
    }
}

#[cfg(test)]
mod tests {
    use super::fixtures::*;
    use super::*;
    use flywheel_drivetrain::{Gear, rad_s_to_rpm};

    #[test]
    fn every_reference_vehicle_builds_as_an_automatic() {
        for (info, kind) in [
            (broadway(), VehicleClass::Car),
            (regina(), VehicleClass::Car),
            (hpv1000(), VehicleClass::Bike),
        ] {
            for speed in [-6.0, 0.0, 15.0, 40.0] {
                let setup = build(&info, kind, speed, GearboxType::HYDRAULIC_AUTOMATIC)
                    .unwrap_or_else(|e| panic!("{kind:?} at {speed} m/s: {e}"));
                assert_eq!(setup.gearbox, GearboxType::HYDRAULIC_AUTOMATIC);
                let gear = setup.drivetrain.gear();
                match speed {
                    s if s < -1.5 => assert_eq!(gear, Gear::Reverse),
                    s if s < 1.5 => assert_eq!(gear, Gear::Forward(1)),
                    _ => assert!(matches!(gear, Gear::Forward(_))),
                }
            }
        }
    }

    #[test]
    fn builds_for_the_real_vehicles() {
        for (info, kind) in [
            (broadway(), VehicleClass::Car),
            (regina(), VehicleClass::Car),
            (hpv1000(), VehicleClass::Bike),
        ] {
            let setup = build(&info, kind, 0.0, GearboxType::MANUAL).unwrap();
            assert_eq!(setup.forward_gears, info.gear_count);
            assert!(setup.peak_torque > 50.0, "{}", setup.peak_torque);
        }
    }

    #[test]
    fn a_nearly_stopped_vehicle_starts_in_neutral_at_idle() {
        let setup = build(&broadway(), VehicleClass::Car, 0.2, GearboxType::MANUAL).unwrap();
        assert_eq!(setup.drivetrain.gear(), Gear::Neutral);
        let rpm = rad_s_to_rpm(setup.drivetrain.engine_speed());
        assert!((700.0..1000.0).contains(&rpm), "{rpm}");
    }

    #[test]
    fn a_moving_vehicle_is_joined_in_a_gear_that_suits_its_speed() {
        let info = broadway();
        for (kmh, expected) in [(30.0, 1), (50.0, 2), (70.0, 3), (110.0, 4), (150.0, 4)] {
            let setup = build(&info, VehicleClass::Car, kmh / 3.6, GearboxType::MANUAL).unwrap();
            let Gear::Forward(g) = setup.drivetrain.gear() else {
                panic!("{kmh} km/h");
            };
            let rpm = rad_s_to_rpm(setup.drivetrain.engine_speed());
            assert!(
                (1950.0..=6200.0).contains(&rpm),
                "{kmh} km/h in gear {g}: {rpm} rpm"
            );
            assert_eq!(g, expected, "{kmh} km/h");
        }
        let backwards = build(&info, VehicleClass::Car, -5.0, GearboxType::MANUAL).unwrap();
        assert_eq!(backwards.drivetrain.gear(), Gear::Reverse);
    }

    #[test]
    fn resistance_opposes_motion_and_fades_out_at_a_standstill() {
        let setup = build(&broadway(), VehicleClass::Car, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(setup.resistance(0.0), 0.0);
        assert!(setup.resistance(0.1) > 0.0 && setup.resistance(0.1) < setup.resistance(0.5));
        assert!(setup.resistance(30.0) > setup.resistance(10.0));
        assert_eq!(setup.resistance(-10.0), -setup.resistance(10.0));
        // Highway speed: a few kN of drag, not a few N.
        assert!(setup.resistance(40.0) > 3000.0);
    }

    #[test]
    fn unusable_stock_data_is_refused() {
        let mut info = broadway();
        info.gear_count = 0;
        assert!(build(&info, VehicleClass::Car, 0.0, GearboxType::MANUAL).is_err());
        let mut info = broadway();
        info.mass = 0.0;
        assert!(build(&info, VehicleClass::Car, 0.0, GearboxType::MANUAL).is_err());
        let mut info = broadway();
        info.engine_acceleration = f32::NAN;
        assert!(build(&info, VehicleClass::Car, 0.0, GearboxType::MANUAL).is_err());
    }

    #[test]
    fn a_broken_gear_table_falls_back_to_an_even_spread() {
        let mut info = broadway();
        info.gears = [[0.0; 3]; 6];
        let setup = build(&info, VehicleClass::Car, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(setup.forward_gears, 4);
    }

    #[test]
    fn only_vehicles_with_an_engine_and_wheels_are_taken_over() {
        assert_eq!(class_for_vehicle_type(0), Some(VehicleClass::Car));
        assert_eq!(class_for_vehicle_type(9), Some(VehicleClass::Bike));
        for other in [3, 4, 5, 6, 7, 8, 10, 11, 99] {
            assert_eq!(class_for_vehicle_type(other), None, "{other}");
        }
    }
}
