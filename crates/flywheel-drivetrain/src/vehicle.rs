//! A whole vehicle from a few plain numbers: what it weighs, how hard it pulls away, how fast each
//! gear goes, and how it is driven. Everything else (the ratios, the engine's size and shape, the
//! drag) is worked out here, so a game only has to read its own vehicle data into a
//! [`VehicleSpec`].
//!
//! The numbers are guesses with names, in one place, until a vehicle can be configured by hand.

use crate::curve::Curve;
use crate::differential::DriveLayout;
use crate::drivetrain::Drivetrain;
use crate::error::{ConfigError, ensure, positive};
use crate::gearbox::{GearRatios, ManualKind};
use crate::models::{Fitting, GearboxType, JOIN_MAX_SHARE};
use crate::power::{Engine, EngineSpec};
use crate::units::{reflected_vehicle_inertia, rpm_to_rad_s};

const GRAVITY: f64 = 9.81;

/// What a vehicle is, as far as its drivetrain goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehicleClass {
    /// Four wheels, an H-pattern gearbox when manual.
    Car,
    /// Two wheels, a sequential gearbox when manual.
    Bike,
}

impl VehicleClass {
    /// How a manual gearbox is worked on this kind of vehicle.
    #[must_use]
    pub fn manual_kind(self) -> ManualKind {
        match self {
            Self::Car => ManualKind::HPattern,
            Self::Bike => ManualKind::Sequential,
        }
    }
}

/// The numbers a vehicle is built from.
#[derive(Clone, Debug)]
pub struct VehicleSpec {
    pub class: VehicleClass,
    /// A diesel turns over slower: a lower redline.
    pub diesel: bool,
    /// Kilograms.
    pub mass: f64,
    /// How hard the vehicle pulls away in first gear at full throttle, m/s².
    pub first_gear_acceleration: f64,
    /// The speed each forward gear tops out at, m/s, rising with the gear.
    pub gear_top_speeds: Vec<f64>,
    /// Which wheels are driven.
    pub layout: DriveLayout,
}

// The guesses.
const CAR_WHEEL_RADIUS: f64 = 0.33;
const BIKE_WHEEL_RADIUS: f64 = 0.30;
const PETROL_REDLINE_RPM: f64 = 6500.0;
const DIESEL_REDLINE_RPM: f64 = 4500.0;
const BIKE_REDLINE_RPM: f64 = 10500.0;
const CAR_FINAL_DRIVE: f64 = 3.9;
const BIKE_FINAL_DRIVE: f64 = 2.8;
/// Reverse is this much shorter than first gear.
const REVERSE_VS_FIRST: f64 = 1.5;
const DRIVETRAIN_EFFICIENCY: f64 = 0.92;
const CAR_ROLLING_RESISTANCE: f64 = 0.012;
const BIKE_ROLLING_RESISTANCE: f64 = 0.015;
/// Average torque the engine gives in first gear, as a fraction of its peak.
const FIRST_GEAR_TORQUE_SHARE: f64 = 0.93;
/// The simulated top speed is this fraction of the top gear's speed, so that the vehicle is held
/// back by power and drag and not by the rev limiter.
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
const STARTER_TORQUE_SHARE: f64 = 0.46;
const IDLE_SHARE: f64 = 0.13;
const STALL_SHARE: f64 = 0.062;
const CRANKING_SHARE: f64 = 0.034;
const LIMITER_HYSTERESIS_SHARE: f64 = 0.023;
const INERTIA_PER_TORQUE: f64 = 0.0005;
const MIN_ENGINE_INERTIA: f64 = 0.02;
/// The rolling resistance reaches its full value at this speed (m/s) and fades out below it.
const ROLLING_FULL_SPEED: f64 = 0.5;

/// A vehicle's drivetrain and the numbers around it.
pub struct Vehicle {
    pub drivetrain: Drivetrain,
    pub class: VehicleClass,
    pub mass: f64,
    pub wheel_radius: f64,
    pub redline_rpm: f64,
    pub idle_rpm: f64,
    /// For an engine sound: a guess from the engine's size.
    pub cylinders: u32,
    pub forward_gears: u8,
    pub gearbox: GearboxType,
    /// How a manual gearbox is worked on this vehicle.
    pub manual: ManualKind,
    pub peak_torque: f64,
    /// Air drag: the force is `drag * v * |v|`.
    drag: f64,
    /// Rolling resistance at speed, N.
    rolling: f64,
}

impl Vehicle {
    /// Builds the vehicle, already moving at `speed` m/s along its length (negative backwards).
    /// A manual is in neutral at idle if it is nearly stopped, otherwise in the gear that suits
    /// the speed with the engine turning to match. An automatic is in drive, or in reverse if the
    /// vehicle is rolling backwards.
    ///
    /// # Errors
    /// When the numbers cannot make a working drivetrain.
    pub fn build(
        spec: &VehicleSpec,
        speed: f64,
        gearbox: GearboxType,
    ) -> Result<Self, ConfigError> {
        let tops = &spec.gear_top_speeds;
        ensure(
            positive(spec.mass) && positive(spec.first_gear_acceleration) && speed.is_finite(),
            "mass, first gear acceleration and speed must be finite and positive",
        )?;
        ensure(!tops.is_empty(), "a vehicle needs a forward gear")?;
        ensure(
            positive(tops[0]) && tops.windows(2).all(|pair| pair[0] < pair[1]),
            "the gears must top out at rising speeds",
        )?;
        ensure(
            tops.iter().all(|top| top.is_finite()),
            "gear speeds must be finite",
        )?;
        let gears = tops.len();
        let mass = spec.mass;

        let (radius, redline_rpm, final_drive, rolling_coefficient) = match spec.class {
            VehicleClass::Bike => (
                BIKE_WHEEL_RADIUS,
                BIKE_REDLINE_RPM,
                BIKE_FINAL_DRIVE,
                BIKE_ROLLING_RESISTANCE,
            ),
            VehicleClass::Car => (
                CAR_WHEEL_RADIUS,
                if spec.diesel {
                    DIESEL_REDLINE_RPM
                } else {
                    PETROL_REDLINE_RPM
                },
                CAR_FINAL_DRIVE,
                CAR_ROLLING_RESISTANCE,
            ),
        };
        let redline = rpm_to_rad_s(redline_rpm);

        // Overall ratios (engine turns / wheel turns) so that each gear reaches its top speed at
        // the redline.
        let totals: Vec<f64> = tops.iter().map(|top| redline * radius / top).collect();
        let forward: Vec<f64> = totals.iter().map(|total| total / final_drive).collect();
        let reverse = REVERSE_VS_FIRST * totals[0] / final_drive;
        let ratios = GearRatios::new(forward, reverse, final_drive, DRIVETRAIN_EFFICIENCY)?;

        // The torque that gives the first-gear acceleration.
        let peak = mass * spec.first_gear_acceleration * radius
            / (totals[0] * DRIVETRAIN_EFFICIENCY)
            / FIRST_GEAR_TORQUE_SHARE;
        let curve = Curve::new(
            TORQUE_SHAPE
                .iter()
                .map(|&(rpm, torque)| (rpm * redline_rpm, torque * peak))
                .collect::<Vec<_>>(),
        )?;

        // Drag chosen so that full throttle in top gear settles just under the top speed.
        let top = tops[gears - 1] * TOP_SPEED_SHARE;
        let top_force =
            curve.eval(TOP_SPEED_SHARE * redline_rpm) * totals[gears - 1] * DRIVETRAIN_EFFICIENCY
                / radius;
        let rolling = rolling_coefficient * mass * GRAVITY;
        let drag = ((top_force - rolling) / (top * top)).max(0.0);

        let engine = Engine::new(EngineSpec {
            torque_curve: curve.clone(),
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
        })?;

        // The model builds the coupling and gearbox, and joins the vehicle in the gear that
        // suits its speed.
        let manual = spec.class.manual_kind();
        let built = gearbox.build(&Fitting {
            ratios: &ratios,
            speed,
            wheel_radius: radius,
            redline_rpm,
            peak_torque: peak,
            torque_curve: curve,
            manual,
        })?;
        let gear = built.gear;
        let mut drivetrain = Drivetrain::new(
            engine,
            built.coupling,
            built.gearbox,
            spec.layout,
            reflected_vehicle_inertia(mass, radius),
        )?;
        drivetrain.ignite();
        let total = ratios.total(gear);
        if total != 0.0 {
            let engine_speed =
                (speed / radius * total).clamp(IDLE_SHARE * redline, JOIN_MAX_SHARE * redline);
            drivetrain.set_engine_speed(engine_speed);
        }

        Ok(Self {
            drivetrain,
            class: spec.class,
            mass,
            wheel_radius: radius,
            redline_rpm,
            idle_rpm: IDLE_SHARE * redline_rpm,
            cylinders: cylinders_for(spec.class, peak),
            forward_gears: ratios.forward_gears(),
            gearbox,
            manual,
            peak_torque: peak,
            drag,
            rolling,
        })
    }

    /// The force that drag and rolling resistance put against forward motion at `speed` m/s, N.
    /// Negative when the vehicle rolls backwards.
    #[must_use]
    pub fn resistance(&self, speed: f64) -> f64 {
        self.drag * speed * speed.abs()
            + self.rolling * (speed / ROLLING_FULL_SPEED).clamp(-1.0, 1.0)
    }
}

/// How many cylinders an engine sound has: a guess from the torque. Bikes get four, and small
/// engines four, mid-sized six, big ones eight.
fn cylinders_for(class: VehicleClass, peak_torque: f64) -> u32 {
    match class {
        VehicleClass::Bike => 4,
        VehicleClass::Car if peak_torque < 250.0 => 4,
        VehicleClass::Car if peak_torque < 450.0 => 6,
        VehicleClass::Car => 8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A mid-sized rear-drive car.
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
    fn a_car_builds_for_either_gearbox() {
        for gearbox in GearboxType::ALL {
            let vehicle = Vehicle::build(&spec(), 0.0, gearbox).unwrap();
            assert_eq!(vehicle.forward_gears, 4);
            assert_eq!(vehicle.manual, ManualKind::HPattern);
            assert!(vehicle.peak_torque > 0.0);
        }
    }

    #[test]
    fn a_bike_has_a_sequential_box_and_a_higher_redline() {
        let bike = VehicleSpec {
            class: VehicleClass::Bike,
            mass: 500.0,
            ..spec()
        };
        let bike = Vehicle::build(&bike, 0.0, GearboxType::MANUAL).unwrap();
        let car = Vehicle::build(&spec(), 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(bike.manual, ManualKind::Sequential);
        assert!(bike.redline_rpm > car.redline_rpm);
    }

    #[test]
    fn a_diesel_has_a_lower_redline() {
        let diesel = VehicleSpec {
            diesel: true,
            ..spec()
        };
        let diesel = Vehicle::build(&diesel, 0.0, GearboxType::MANUAL).unwrap();
        let petrol = Vehicle::build(&spec(), 0.0, GearboxType::MANUAL).unwrap();
        assert!(diesel.redline_rpm < petrol.redline_rpm);
    }

    #[test]
    fn a_heavier_car_with_the_same_pull_needs_more_torque() {
        let heavy = VehicleSpec {
            mass: 3400.0,
            ..spec()
        };
        let heavy = Vehicle::build(&heavy, 0.0, GearboxType::MANUAL).unwrap();
        let light = Vehicle::build(&spec(), 0.0, GearboxType::MANUAL).unwrap();
        assert!((heavy.peak_torque / light.peak_torque - 2.0).abs() < 1e-9);
    }

    #[test]
    fn resistance_opposes_the_motion_and_grows_with_speed() {
        let vehicle = Vehicle::build(&spec(), 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(vehicle.resistance(0.0), 0.0);
        assert!(vehicle.resistance(10.0) > 0.0);
        assert!(vehicle.resistance(30.0) > 4.0 * vehicle.resistance(10.0) * 0.9);
        assert_eq!(vehicle.resistance(-10.0), -vehicle.resistance(10.0));
    }

    #[test]
    fn numbers_that_cannot_work_are_refused() {
        let build = |spec: VehicleSpec| Vehicle::build(&spec, 0.0, GearboxType::MANUAL).is_err();
        assert!(build(VehicleSpec {
            mass: 0.0,
            ..spec()
        }));
        assert!(build(VehicleSpec {
            mass: f64::NAN,
            ..spec()
        }));
        assert!(build(VehicleSpec {
            first_gear_acceleration: -1.0,
            ..spec()
        }));
        assert!(build(VehicleSpec {
            gear_top_speeds: Vec::new(),
            ..spec()
        }));
        assert!(build(VehicleSpec {
            gear_top_speeds: vec![20.0, 10.0],
            ..spec()
        }));
        assert!(Vehicle::build(&spec(), f64::NAN, GearboxType::MANUAL).is_err());
    }
}
