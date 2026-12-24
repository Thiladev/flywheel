//! Game-agnostic engine, clutch and gearbox simulation shared by all Flywheel mods.
//!
//! Everything is in SI units (metres, kilograms, seconds, newton metres, radians per second). The
//! crate knows nothing about any game: a game feeds [`Drivetrain::step`] the driver's pedals and
//! the speed of the driven wheels, and applies the wheel torque that comes back.
//!
//! ```
//! use flywheel_drivetrain::*;
//!
//! # fn main() -> Result<(), ConfigError> {
//! let motor = ElectricMotor::new(MotorSpec {
//!     peak_torque: 250.0,
//!     base_rpm: 4000.0,
//!     max_rpm: 14000.0,
//!     inertia: 0.05,
//!     regen_torque: 60.0,
//!     regen_fade_rpm: 300.0,
//! })?;
//! let gearbox = SingleSpeedGearbox::new(GearRatios::new([9.0], 9.0, 1.0, 0.97)?)?;
//! let mut drivetrain = Drivetrain::new(
//!     motor,
//!     DirectCoupling,
//!     gearbox,
//!     DriveLayout::Rear,
//!     reflected_vehicle_inertia(1800.0, 0.33),
//! )?;
//!
//! // Select drive, then press the throttle for one frame at a standstill.
//! let drive = Input { shift: ShiftRequest::Gear(Gear::Forward(1)), ..Input::default() };
//! drivetrain.step(1.0 / 60.0, &drive);
//! let output = drivetrain.step(1.0 / 60.0, &Input { throttle: 1.0, ..Input::default() });
//! assert!(output.wheel_torque > 1000.0);
//! # Ok(())
//! # }
//! ```

#![forbid(unsafe_code)]

#[cfg(feature = "config")]
mod catalog;
mod coupling;
mod curve;
mod differential;
mod drivetrain;
mod error;
mod gearbox;
mod models;
mod pedals;
mod power;
mod shaft;
mod transaxle;
mod trial;
mod units;
mod vehicle;

#[cfg(feature = "config")]
pub use catalog::{Catalog, VehicleEntry};
pub use coupling::{Clutch, Coupling, DirectCoupling, Driveline, TorqueConverter};
pub use curve::Curve;
pub use differential::{
    Differential, DifferentialType, DriveLayout, LimitedSlipDifferential, LockedDifferential,
    OpenDifferential, Rotor,
};
pub use drivetrain::{Drivetrain, Input, MAX_FRAME_TIME, MAX_SUBSTEP, Output, WheelFrame};
pub use error::ConfigError;
pub use gearbox::{
    Gear, GearRatios, Gearbox, GearboxInput, HPatternGearbox, HydraulicAutomaticGearbox,
    HydraulicAutomaticSpec, LockupSpec, SequentialGearbox, ShiftOutcome, ShiftRequest,
    SingleSpeedGearbox,
};
pub use models::{
    Built, DriverInput, Fitting, GearboxModel, GearboxType, JOIN_MAX_SHARE, JOIN_STANDSTILL,
    LeverControl, ManualPattern, Wants,
};
pub use pedals::{ClutchInput, Pedals};
pub use power::{
    ElectricMotor, Engine, EngineSpec, Exhaust, FuelMetered, Intake, MotorSpec, PowerInput,
    PowerSource, ThrottledIntake, Turbo,
};
pub use transaxle::{WheelTorques, Wheels};
pub use trial::{Trial, full_throttle_run};
pub use units::{RAD_S_PER_RPM, rad_s_to_rpm, reflected_vehicle_inertia, rpm_to_rad_s};
pub use vehicle::{
    EngineDef, EngineTuning, GearboxTuning, Tuning, TurboDef, Vehicle, VehicleClass, VehicleParams,
    VehicleSpec, resolve,
};
