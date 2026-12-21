//! Phase 4: a drivetrain for a vehicle that has only SA's stock handling numbers.
//!
//! SA has no engine model: a car is a mass, an acceleration, and a table of the speed at which
//! each gear tops out. This turns those into the parts the simulation needs, so that the car
//! still accelerates and tops out about like it does in the stock game, but through a real
//! engine, clutch and gearbox. It is a first version of what phase 6 replaces with per-vehicle
//! configuration, so every guess here is a named constant.
//!
//! Pure logic, no game memory: tested on any host.

use flywheel_drivetrain::{
    Clutch, Coupling, Curve, DriveLayout, Drivetrain, Engine, EngineSpec, Gear, GearRatios,
    ManualGearbox, reflected_vehicle_inertia, rpm_to_rad_s,
};

use crate::stock::VehicleInfo;

/// Game velocity units (metres per 1/50 s) to metres per second.
pub const UNITS_TO_MS: f64 = 50.0;

const GRAVITY: f64 = 9.81;

/// What kind of vehicle the stock transmission drives. It changes how the game applies the drive
/// force: a bike has one driven wheel, a car's thrust is applied once per driven wheel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Car,
    Bike,
}

impl Kind {
    /// The kind for a `CVehicle::m_nVehicleType`, or `None` for vehicles Flywheel leaves alone
    /// (boats, aircraft, trains, trailers and the BMX, which has no engine).
    pub fn from_vehicle_type(vehicle_type: u32) -> Option<Self> {
        match vehicle_type {
            0..=2 => Some(Self::Car), // automobile, monster truck, quad
            9 => Some(Self::Bike),
            _ => None,
        }
    }
}

// The guesses.
const CAR_WHEEL_RADIUS: f64 = 0.33;
const BIKE_WHEEL_RADIUS: f64 = 0.30;
const PETROL_REDLINE_RPM: f64 = 6500.0;
const DIESEL_REDLINE_RPM: f64 = 4500.0;
const BIKE_REDLINE_RPM: f64 = 10500.0;
const CAR_FINAL_DRIVE: f64 = 3.9;
const BIKE_FINAL_DRIVE: f64 = 2.8;
/// Reverse is this much shorter than first gear. Stock reverse tops out at about 9 km/h for
/// bikes and is not usable as a ratio.
const REVERSE_VS_FIRST: f64 = 1.5;
const DRIVETRAIN_EFFICIENCY: f64 = 0.92;
const CAR_SHIFT_TIME: f64 = 0.2;
const BIKE_SHIFT_TIME: f64 = 0.12;
const CAR_ROLLING_RESISTANCE: f64 = 0.012;
const BIKE_ROLLING_RESISTANCE: f64 = 0.015;
/// Average torque the engine gives in first gear, as a fraction of its peak.
const FIRST_GEAR_TORQUE_SHARE: f64 = 0.93;
/// The simulated top speed is this fraction of the stock top gear's speed, so that the car is
/// held back by power and drag and not by the rev limiter.
const TOP_SPEED_SHARE: f64 = 0.97;
/// Engine torque as a fraction of its peak, against engine speed as a fraction of the redline.
const TORQUE_SHAPE: [(f64, f64); 8] = [
    (0.05, 0.45),
    (0.12, 0.55),
    (0.25, 0.72),
    (0.40, 0.90),
    (0.60, 1.00),
    (0.80, 0.95),
    (1.00, 0.78),
    (1.08, 0.60),
];
const FRICTION_BASE_SHARE: f64 = 0.07;
const FRICTION_AT_REDLINE_SHARE: f64 = 0.25;
const CLUTCH_CAPACITY_SHARE: f64 = 1.8;
const STARTER_TORQUE_SHARE: f64 = 0.46;
const IDLE_SHARE: f64 = 0.13;
const STALL_SHARE: f64 = 0.062;
const CRANKING_SHARE: f64 = 0.034;
const LIMITER_HYSTERESIS_SHARE: f64 = 0.023;
const INERTIA_PER_TORQUE: f64 = 0.0005;
const MIN_ENGINE_INERTIA: f64 = 0.02;
/// Joining a moving car: the gear that puts the engine closest to this share of the redline, and
/// not past `JOIN_MAX_SHARE` of it.
const JOIN_TARGET_SHARE: f64 = 0.6;
const JOIN_MAX_SHARE: f64 = 0.95;
/// Below this speed (m/s) a car that is joined is put in neutral.
const JOIN_STANDSTILL: f64 = 1.5;
/// The rolling resistance reaches its full value at this speed (m/s) and fades out below it.
const ROLLING_FULL_SPEED: f64 = 0.5;

/// A drivetrain and the vehicle numbers around it.
pub struct Setup {
    pub drivetrain: Drivetrain,
    pub kind: Kind,
    pub mass: f64,
    pub wheel_radius: f64,
    pub redline_rpm: f64,
    pub idle_rpm: f64,
    /// For the engine sound only: a guess from the engine's size.
    pub cylinders: u32,
    pub forward_gears: u8,
    /// Air drag: the force is `drag * v * |v|`.
    drag: f64,
    /// Rolling resistance at speed, N.
    rolling: f64,
    pub peak_torque: f64,
}

impl Setup {
    /// The force that drag and rolling resistance put against forward motion at `speed` m/s, N.
    /// Negative when the vehicle rolls backwards.
    pub fn resistance(&self, speed: f64) -> f64 {
        self.drag * speed * speed.abs()
            + self.rolling * (speed / ROLLING_FULL_SPEED).clamp(-1.0, 1.0)
    }
}

/// Builds the drivetrain for `info`, with the vehicle already moving at `speed` m/s along its
/// length (negative backwards): in neutral at idle if it is nearly stopped, otherwise in the gear
/// that suits the speed with the engine turning to match.
///
/// # Errors
/// When the stock data cannot be turned into a working drivetrain.
pub fn build(info: &VehicleInfo, kind: Kind, speed: f64) -> Result<Setup, String> {
    let gears = usize::from(info.gear_count);
    let mass = f64::from(info.mass);
    let accel = f64::from(info.engine_acceleration);
    let max_velocity = f64::from(info.max_velocity) * UNITS_TO_MS;
    if !(1..=5).contains(&gears) {
        return Err(format!("{} forward gears", info.gear_count));
    }
    if ![mass, accel, max_velocity, speed]
        .iter()
        .all(|v| v.is_finite())
        || mass <= 0.0
        || accel <= 0.0
        || max_velocity <= 0.0
    {
        return Err(format!(
            "mass {mass}, engine acceleration {accel}, max velocity {max_velocity}"
        ));
    }

    let (radius, redline_rpm, final_drive, rolling_coefficient, shift_time) = match kind {
        Kind::Bike => (
            BIKE_WHEEL_RADIUS,
            BIKE_REDLINE_RPM,
            BIKE_FINAL_DRIVE,
            BIKE_ROLLING_RESISTANCE,
            BIKE_SHIFT_TIME,
        ),
        Kind::Car => (
            CAR_WHEEL_RADIUS,
            if info.engine_type == b'D' {
                DIESEL_REDLINE_RPM
            } else {
                PETROL_REDLINE_RPM
            },
            CAR_FINAL_DRIVE,
            CAR_ROLLING_RESISTANCE,
            CAR_SHIFT_TIME,
        ),
    };
    let redline = rpm_to_rad_s(redline_rpm);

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

    // Overall ratios (engine turns / wheel turns) so that each gear reaches its stock top speed
    // at the redline.
    let totals: Vec<f64> = tops.iter().map(|top| redline * radius / top).collect();
    let forward: Vec<f64> = totals.iter().map(|total| total / final_drive).collect();
    let reverse = REVERSE_VS_FIRST * totals[0] / final_drive;
    let ratios = GearRatios::new(forward, reverse, final_drive, DRIVETRAIN_EFFICIENCY)
        .map_err(|e| e.to_string())?;

    // The torque that gives the stock first-gear acceleration. The game's thrust is multiplied by
    // the number of driven wheels touching the ground.
    let boost = if info.handling_flags & 0x1 != 0 {
        5.0
    } else if info.handling_flags & 0x2 != 0 {
        4.0
    } else {
        3.0
    };
    let driven_wheels = match (kind, info.drive_type) {
        (Kind::Bike, _) => 1.0,
        (Kind::Car, b'4') => 4.0,
        (Kind::Car, _) => 2.0,
    };
    let first_gear_acceleration = 1000.0 * accel * (1.0 + boost) * driven_wheels;
    let peak = mass * first_gear_acceleration * radius
        / (totals[0] * DRIVETRAIN_EFFICIENCY)
        / FIRST_GEAR_TORQUE_SHARE;

    let curve = Curve::new(
        TORQUE_SHAPE
            .iter()
            .map(|&(rpm, torque)| (rpm * redline_rpm, torque * peak))
            .collect::<Vec<_>>(),
    )
    .map_err(|e| e.to_string())?;

    // Drag chosen so that full throttle in top gear settles just under the stock top speed.
    let top = tops[gears - 1] * TOP_SPEED_SHARE;
    let top_force =
        curve.eval(TOP_SPEED_SHARE * redline_rpm) * totals[gears - 1] * DRIVETRAIN_EFFICIENCY
            / radius;
    let rolling = rolling_coefficient * mass * GRAVITY;
    let drag = ((top_force - rolling) / (top * top)).max(0.0);

    let spec = EngineSpec {
        torque_curve: curve,
        inertia: (INERTIA_PER_TORQUE * peak).max(MIN_ENGINE_INERTIA),
        friction_base: FRICTION_BASE_SHARE * peak,
        friction_per_krpm: (FRICTION_AT_REDLINE_SHARE - FRICTION_BASE_SHARE) * peak
            / (redline_rpm / 1000.0),
        idle_rpm: IDLE_SHARE * redline_rpm,
        idle_gain: 2.0,
        idle_max_throttle: 0.45,
        limiter_rpm: redline_rpm,
        limiter_hysteresis_rpm: LIMITER_HYSTERESIS_SHARE * redline_rpm,
        stall_rpm: STALL_SHARE * redline_rpm,
        starter_torque: STARTER_TORQUE_SHARE * peak,
        cranking_rpm: CRANKING_SHARE * redline_rpm,
        start_delay: 0.4,
    };
    let engine = Engine::new(spec).map_err(|e| e.to_string())?;
    let clutch = Clutch::new(CLUTCH_CAPACITY_SHARE * peak).map_err(|e| e.to_string())?;

    // Join the vehicle in the gear that suits its speed.
    let gear = join_gear(&ratios, speed, radius, redline_rpm);
    let gearbox = match kind {
        Kind::Car => ManualGearbox::h_pattern(ratios.clone(), shift_time),
        Kind::Bike => ManualGearbox::sequential(ratios.clone(), shift_time),
    }
    .and_then(|gearbox| gearbox.in_gear(gear))
    .map_err(|e| e.to_string())?;

    let layout = match (kind, info.drive_type) {
        (Kind::Car, b'F') => DriveLayout::Front,
        (Kind::Car, b'4') => DriveLayout::All { front_share: 0.5 },
        _ => DriveLayout::Rear,
    };
    let mut drivetrain = Drivetrain::new(
        engine,
        Coupling::Clutch(clutch),
        gearbox,
        layout,
        reflected_vehicle_inertia(mass, radius),
    )
    .map_err(|e| e.to_string())?;
    drivetrain.ignite();
    let total = ratios.total(gear);
    if total != 0.0 {
        let engine_speed =
            (speed / radius * total).clamp(IDLE_SHARE * redline, JOIN_MAX_SHARE * redline);
        drivetrain.set_engine_speed(engine_speed);
    }

    Ok(Setup {
        drivetrain,
        kind,
        mass,
        wheel_radius: radius,
        redline_rpm,
        idle_rpm: IDLE_SHARE * redline_rpm,
        cylinders: cylinders_for(kind, peak),
        forward_gears: info.gear_count,
        drag,
        rolling,
        peak_torque: peak,
    })
}

/// How many cylinders the engine sound has: a guess from the torque, until phase 6 has a field
/// for it. Bikes get four, and small engines four, mid-sized six, big ones eight.
fn cylinders_for(kind: Kind, peak_torque: f64) -> u32 {
    match kind {
        Kind::Bike => 4,
        Kind::Car if peak_torque < 250.0 => 4,
        Kind::Car if peak_torque < 450.0 => 6,
        Kind::Car => 8,
    }
}

/// The gear a vehicle moving at `speed` m/s is joined in.
fn join_gear(ratios: &GearRatios, speed: f64, radius: f64, redline_rpm: f64) -> Gear {
    if speed < -JOIN_STANDSTILL {
        return Gear::Reverse;
    }
    if speed < JOIN_STANDSTILL {
        return Gear::Neutral;
    }
    let wheel_speed = speed / radius;
    let rpm =
        |g: u8| flywheel_drivetrain::rad_s_to_rpm(wheel_speed * ratios.total(Gear::Forward(g)));
    let top = ratios.forward_gears();
    (1..=top)
        .filter(|&g| rpm(g) <= JOIN_MAX_SHARE * redline_rpm)
        .min_by(|&a, &b| {
            let distance = |g: u8| (rpm(g) - JOIN_TARGET_SHARE * redline_rpm).abs();
            distance(a).total_cmp(&distance(b))
        })
        .map_or(Gear::Forward(top), Gear::Forward)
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
    use flywheel_drivetrain::rad_s_to_rpm;

    #[test]
    fn builds_for_the_real_vehicles() {
        for (info, kind) in [
            (broadway(), Kind::Car),
            (regina(), Kind::Car),
            (hpv1000(), Kind::Bike),
        ] {
            let setup = build(&info, kind, 0.0).unwrap();
            assert_eq!(setup.forward_gears, info.gear_count);
            assert!(setup.peak_torque > 50.0, "{}", setup.peak_torque);
        }
    }

    #[test]
    fn a_nearly_stopped_vehicle_starts_in_neutral_at_idle() {
        let setup = build(&broadway(), Kind::Car, 0.2).unwrap();
        assert_eq!(setup.drivetrain.gear(), Gear::Neutral);
        let rpm = rad_s_to_rpm(setup.drivetrain.engine_speed());
        assert!((700.0..1000.0).contains(&rpm), "{rpm}");
    }

    #[test]
    fn a_moving_vehicle_is_joined_in_a_gear_that_suits_its_speed() {
        let info = broadway();
        for (kmh, expected) in [(30.0, 1), (50.0, 2), (70.0, 3), (110.0, 4), (150.0, 4)] {
            let setup = build(&info, Kind::Car, kmh / 3.6).unwrap();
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
        let backwards = build(&info, Kind::Car, -5.0).unwrap();
        assert_eq!(backwards.drivetrain.gear(), Gear::Reverse);
    }

    #[test]
    fn resistance_opposes_motion_and_fades_out_at_a_standstill() {
        let setup = build(&broadway(), Kind::Car, 0.0).unwrap();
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
        assert!(build(&info, Kind::Car, 0.0).is_err());
        let mut info = broadway();
        info.mass = 0.0;
        assert!(build(&info, Kind::Car, 0.0).is_err());
        let mut info = broadway();
        info.engine_acceleration = f32::NAN;
        assert!(build(&info, Kind::Car, 0.0).is_err());
    }

    #[test]
    fn a_broken_gear_table_falls_back_to_an_even_spread() {
        let mut info = broadway();
        info.gears = [[0.0; 3]; 6];
        let setup = build(&info, Kind::Car, 0.0).unwrap();
        assert_eq!(setup.forward_gears, 4);
    }

    #[test]
    fn only_vehicles_with_an_engine_and_wheels_are_taken_over() {
        assert_eq!(Kind::from_vehicle_type(0), Some(Kind::Car));
        assert_eq!(Kind::from_vehicle_type(9), Some(Kind::Bike));
        for other in [3, 4, 5, 6, 7, 8, 10, 11, 99] {
            assert_eq!(Kind::from_vehicle_type(other), None, "{other}");
        }
    }
}
