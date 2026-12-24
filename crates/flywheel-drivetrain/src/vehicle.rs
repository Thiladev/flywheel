//! A whole vehicle from a few plain numbers: what it weighs, how hard it pulls away, how fast each
//! gear goes, and how it is driven. Everything else (the ratios, the engine's size and shape, the
//! drag) is worked out here, so a game only has to read its own vehicle data into a
//! [`VehicleSpec`].
//!
//! Building is two steps. [`resolve`] turns a spec and a [`Tuning`] (sparse overrides: an engine, a
//! set of ratios, a wheel size) into [`VehicleParams`], every number the vehicle needs. Whatever
//! the tuning leaves out is worked out from the spec, so every vehicle works with no tuning at
//! all. [`Vehicle::build_params`] then assembles the parts from those numbers.
//!
//! The derived numbers are guesses with names, in one place.

use crate::curve::Curve;
use crate::differential::{DifferentialType, DriveLayout};
use crate::drivetrain::Drivetrain;
use crate::error::{ConfigError, ensure, positive};
use crate::gearbox::{Gear, GearRatios};
use crate::models::{Fitting, GearboxType, JOIN_MAX_SHARE};
use crate::models::{HPattern, ManualPattern, Sequential};
use crate::power::{Engine, EngineSpec, FuelMetered, Intake, ThrottledIntake, Turbo};
use crate::units::{rad_s_to_rpm, reflected_vehicle_inertia, rpm_to_rad_s};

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
    /// How a manual gearbox's lever works on this kind of vehicle.
    #[must_use]
    pub fn manual_pattern(self) -> &'static dyn ManualPattern {
        match self {
            Self::Car => &HPattern,
            Self::Bike => &Sequential,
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
/// With the throttle shut, an engine of known size holds back with this mean pressure on its
/// pistons at rest, bar, and this much more at its redline: friction and pumping.
const BRAKING_BAR_AT_REST: f64 = 0.7;
const BRAKING_BAR_RISE: f64 = 1.5;
/// Pushing a stopped engine over a compression takes this many times the torque it takes to
/// motor it slowly.
const COMPRESSION_SHARE: f64 = 5.0;
/// One of unknown size holds back with these shares of its peak torque, at rest and at the
/// redline.
const FRICTION_BASE_SHARE: f64 = 0.07;
const FRICTION_AT_REDLINE_SHARE: f64 = 0.25;
const STARTER_TORQUE_SHARE: f64 = 0.46;
const IDLE_SHARE: f64 = 0.13;
const STALL_SHARE: f64 = 0.062;
const CRANKING_SHARE: f64 = 0.034;
const LIMITER_HYSTERESIS_SHARE: f64 = 0.023;
const INERTIA_PER_TORQUE: f64 = 0.0005;
const MIN_ENGINE_INERTIA: f64 = 0.02;
/// An engine of unknown size is taken to make this torque for each litre without boost, N·m.
const TORQUE_PER_LITRE: f64 = 90.0;
/// A wheel for one litre behind it, mm, and how it grows with more: by the litres to this power.
const WHEEL_FOR_A_LITRE: f64 = 32.0;
const WHEEL_GROWTH: f64 = 0.33;
/// How many speeds between the top speed and the redline the drag is checked at.
const DRAG_SAMPLES: u32 = 64;
/// The rolling resistance reaches its full value at this speed (m/s) and fades out below it.
const ROLLING_FULL_SPEED: f64 = 0.5;

/// A turbocharged engine as the data has it: see [`Turbo`] for what the numbers mean. The
/// engine's `torque_curve` is then what it makes at full boost.
#[derive(Clone, Debug, PartialEq)]
pub struct TurboDef {
    /// Full-throttle torque with no boost, N·m, against rpm.
    pub unboosted_curve: Vec<(f64, f64)>,
    /// The pressure at full boost, bar. Without it, what the two torque curves imply.
    pub boost_bar: Option<f64>,
    /// The compressor wheel's diameter, mm. Without it, one that suits the engine's size.
    pub wheel_mm: Option<f64>,
    /// The turbine's size, kg/s. Without it, one that suits the engine's size and fuel.
    pub turbine_flow: Option<f64>,
    /// How many turbochargers share the engine.
    pub count: u32,
}

/// An engine as the vehicle gets it: every number concrete.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineDef {
    /// What it is called.
    pub name: String,
    pub cylinders: u32,
    pub redline_rpm: f64,
    pub idle_rpm: f64,
    /// Displacement in litres: it sets the engine braking, and an engine sound uses it.
    pub litres: Option<f64>,
    /// The displacement the engine brakes as, where that is not `litres` (a rotary).
    pub breathing_litres: Option<f64>,
    /// How the pedal becomes torque.
    pub intake: &'static dyn Intake,
    /// The engine sound preset it is heard as.
    pub voice: Option<String>,
    /// Kilograms times square metres.
    pub inertia: f64,
    /// Full-throttle torque, N·m, against engine speed, rpm. With a turbo, at full boost.
    pub torque_curve: Vec<(f64, f64)>,
    pub turbo: Option<TurboDef>,
}

impl EngineDef {
    /// The most torque the engine makes, N·m.
    #[must_use]
    pub fn peak_torque(&self) -> f64 {
        self.torque_curve
            .iter()
            .map(|&(_, t)| t)
            .fold(0.0, f64::max)
    }
}

/// Overrides for the engine. A curve that is given is used as it is (the vehicle then pulls away
/// as hard as that engine does, not as hard as the stock game); without one, the derived curve
/// shape is scaled to the stock first-gear pull.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EngineTuning {
    pub name: Option<String>,
    pub cylinders: Option<u32>,
    pub redline_rpm: Option<f64>,
    pub idle_rpm: Option<f64>,
    /// Displacement in litres: it sets the engine braking, and an engine sound uses it.
    pub litres: Option<f64>,
    /// The displacement the engine brakes as, where that is not `litres` (a rotary).
    pub breathing_litres: Option<f64>,
    /// How the pedal becomes torque. Without it, what the vehicle's fuel calls for.
    pub intake: Option<&'static dyn Intake>,
    /// The engine sound preset it is heard as.
    pub voice: Option<String>,
    pub inertia: Option<f64>,
    pub torque_curve: Option<Vec<(f64, f64)>>,
    pub turbo: Option<TurboDef>,
}

impl EngineTuning {
    /// This tuning with `over` on top: what `over` sets wins.
    #[must_use]
    pub fn over(mut self, over: &Self) -> Self {
        fn pick<T: Clone>(base: &mut Option<T>, over: &Option<T>) {
            if over.is_some() {
                base.clone_from(over);
            }
        }
        pick(&mut self.name, &over.name);
        pick(&mut self.cylinders, &over.cylinders);
        pick(&mut self.redline_rpm, &over.redline_rpm);
        pick(&mut self.idle_rpm, &over.idle_rpm);
        pick(&mut self.litres, &over.litres);
        pick(&mut self.breathing_litres, &over.breathing_litres);
        pick(&mut self.intake, &over.intake);
        pick(&mut self.voice, &over.voice);
        pick(&mut self.inertia, &over.inertia);
        pick(&mut self.torque_curve, &over.torque_curve);
        pick(&mut self.turbo, &over.turbo);
        self
    }
}

/// Overrides for the gearbox's ratios. Without `forward`, the ratios are chosen so that each gear
/// tops out at its stock speed at the redline.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GearboxTuning {
    /// The ratio of each forward gear in the box, not counting the final drive.
    pub forward: Option<Vec<f64>>,
    pub reverse: Option<f64>,
    pub final_drive: Option<f64>,
}

impl GearboxTuning {
    /// This tuning with `over` on top: what `over` sets wins.
    #[must_use]
    pub fn over(mut self, over: &Self) -> Self {
        if over.forward.is_some() {
            self.forward.clone_from(&over.forward);
        }
        self.reverse = over.reverse.or(self.reverse);
        self.final_drive = over.final_drive.or(self.final_drive);
        self
    }
}

/// Everything a vehicle's author can change. Each part is sparse: what it leaves out is derived.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tuning {
    pub engine: EngineTuning,
    pub gearbox: GearboxTuning,
    /// Metres.
    pub wheel_radius: Option<f64>,
    /// Kilograms the simulation moves (a bike with its rider, say) where the game's own mass for
    /// the vehicle is not what it weighs. The stock first-gear pull that a derived engine is
    /// scaled to still uses the stock mass.
    pub mass: Option<f64>,
    /// The speed full throttle should settle at, m/s, where it is not the game's stock top speed.
    /// The drag is then chosen for this speed instead of the stock one, so a vehicle that really
    /// goes faster than the game lets it can.
    pub top_speed: Option<f64>,
    /// The differential of the driven axles, where it is not an open one.
    pub differential: Option<DifferentialType>,
}

impl Tuning {
    /// This tuning with `over` on top: what `over` sets wins.
    #[must_use]
    pub fn over(self, over: &Self) -> Self {
        Self {
            engine: self.engine.over(&over.engine),
            gearbox: self.gearbox.over(&over.gearbox),
            wheel_radius: over.wheel_radius.or(self.wheel_radius),
            mass: over.mass.or(self.mass),
            top_speed: over.top_speed.or(self.top_speed),
            differential: over.differential.or(self.differential),
        }
    }
}

/// Every number a vehicle is built from.
#[derive(Clone, Debug)]
pub struct VehicleParams {
    pub class: VehicleClass,
    pub mass: f64,
    pub layout: DriveLayout,
    pub differential: DifferentialType,
    pub wheel_radius: f64,
    pub engine: EngineDef,
    pub ratios: GearRatios,
    /// Air drag: the force is `drag * v * |v|`.
    pub drag: f64,
    /// Rolling resistance at speed, N.
    pub rolling: f64,
}

/// Works out every number for `spec`, with `tuning` on top of what is derived from it.
///
/// # Errors
/// When the numbers cannot make a working vehicle.
pub fn resolve(spec: &VehicleSpec, tuning: &Tuning) -> Result<VehicleParams, ConfigError> {
    let tops = &spec.gear_top_speeds;
    ensure(
        positive(spec.mass) && positive(spec.first_gear_acceleration),
        "mass and first gear acceleration must be finite and positive",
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
    let mass = tuning.mass.unwrap_or(spec.mass);
    ensure(positive(mass), "the mass must be positive")?;
    let engine_tuning = &tuning.engine;

    let (class_radius, class_redline, class_final_drive, rolling_coefficient) = match spec.class {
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
    ensure(
        tuning.top_speed.is_none_or(positive),
        "the top speed must be positive",
    )?;
    let radius = tuning.wheel_radius.unwrap_or(class_radius);
    let redline_rpm = engine_tuning.redline_rpm.unwrap_or(class_redline);
    ensure(
        positive(radius) && positive(redline_rpm),
        "the wheel radius and the redline must be positive",
    )?;
    let redline = rpm_to_rad_s(redline_rpm);
    let final_drive = tuning.gearbox.final_drive.unwrap_or(class_final_drive);
    ensure(positive(final_drive), "the final drive must be positive")?;

    // Overall ratios (engine turns / wheel turns). Chosen so that each gear reaches its stock top
    // speed at the redline, unless the ratios are given.
    let forward: Vec<f64> = match &tuning.gearbox.forward {
        Some(forward) => forward.clone(),
        None => tops
            .iter()
            .map(|top| redline * radius / top / final_drive)
            .collect(),
    };
    ensure(!forward.is_empty(), "a gearbox needs a forward gear")?;
    let first_total = forward[0] * final_drive;
    let reverse = tuning
        .gearbox
        .reverse
        .unwrap_or(REVERSE_VS_FIRST * forward[0]);
    let ratios = GearRatios::new(forward, reverse, final_drive, DRIVETRAIN_EFFICIENCY)?;

    // The engine's torque: as given, or the derived shape scaled to the stock first-gear pull.
    let torque_curve = match &engine_tuning.torque_curve {
        Some(points) => points.clone(),
        None => {
            let peak = spec.mass * spec.first_gear_acceleration * radius
                / (first_total * DRIVETRAIN_EFFICIENCY)
                / FIRST_GEAR_TORQUE_SHARE;
            TORQUE_SHAPE
                .iter()
                .map(|&(rpm, torque)| (rpm * redline_rpm, torque * peak))
                .collect()
        }
    };
    let curve = Curve::new(torque_curve.clone())?;
    let peak = torque_curve.iter().map(|&(_, t)| t).fold(0.0, f64::max);
    ensure(positive(peak), "the engine must make some torque")?;
    ensure(
        engine_tuning.breathing_litres.is_none_or(positive)
            && engine_tuning.litres.is_none_or(positive),
        "an engine's displacement must be positive",
    )?;
    let fuel_intake: &'static dyn Intake = if spec.diesel {
        &FuelMetered
    } else {
        &ThrottledIntake
    };
    let engine = EngineDef {
        name: engine_tuning
            .name
            .clone()
            .unwrap_or_else(|| "Stock".to_owned()),
        cylinders: engine_tuning
            .cylinders
            .unwrap_or_else(|| cylinders_for(spec.class, peak)),
        redline_rpm,
        idle_rpm: engine_tuning.idle_rpm.unwrap_or(IDLE_SHARE * redline_rpm),
        litres: engine_tuning.litres,
        breathing_litres: engine_tuning.breathing_litres,
        intake: engine_tuning.intake.unwrap_or(fuel_intake),
        voice: engine_tuning.voice.clone(),
        inertia: engine_tuning
            .inertia
            .unwrap_or_else(|| (INERTIA_PER_TORQUE * peak).max(MIN_ENGINE_INERTIA)),
        torque_curve,
        turbo: engine_tuning.turbo.clone(),
    };

    // Drag chosen so that full throttle settles just under the stock top speed: in no gear does
    // the engine's force, from that speed up to the redline, beat the resistance. With gearing
    // like the stock one only the top gear gets that far; gearing in which the engine's pull is
    // still rising at the top speed, or a lower gear that reaches it, needs more drag than the
    // stock speed alone would give.
    let top = tuning
        .top_speed
        .unwrap_or_else(|| tops[gears - 1] * TOP_SPEED_SHARE);
    let rolling = rolling_coefficient * mass * GRAVITY;
    let mut drag = 0.0_f64;
    for gear in 1..=ratios.forward_gears() {
        let total = ratios.total(Gear::Forward(gear));
        let redline_speed = redline / total * radius;
        if redline_speed <= top {
            continue;
        }
        for i in 0..=DRAG_SAMPLES {
            let speed = top + (redline_speed - top) * f64::from(i) / f64::from(DRAG_SAMPLES);
            let rpm = rad_s_to_rpm(speed / radius * total).min(redline_rpm);
            let force = curve.eval(rpm) * total * DRIVETRAIN_EFFICIENCY / radius;
            drag = drag.max((force - rolling) / (speed * speed));
        }
    }
    // A redline at or below the top speed in every gear (the usual case, with the stock gearing
    // the top gear reaches exactly the top speed): the old rule, at the top speed.
    if drag == 0.0 {
        let total = ratios.total(Gear::Forward(ratios.forward_gears()));
        let rpm = rad_s_to_rpm(top / radius * total).min(redline_rpm);
        let force = curve.eval(rpm) * total * DRIVETRAIN_EFFICIENCY / radius;
        drag = ((force - rolling) / (top * top)).max(0.0);
    }

    Ok(VehicleParams {
        class: spec.class,
        mass,
        layout: spec.layout,
        differential: tuning.differential.unwrap_or_default(),
        wheel_radius: radius,
        engine,
        ratios,
        drag,
        rolling,
    })
}

/// A vehicle's drivetrain and the numbers around it.
pub struct Vehicle {
    pub drivetrain: Drivetrain,
    pub class: VehicleClass,
    pub mass: f64,
    pub wheel_radius: f64,
    pub redline_rpm: f64,
    pub idle_rpm: f64,
    /// For an engine sound.
    pub cylinders: u32,
    pub forward_gears: u8,
    pub gearbox: GearboxType,
    /// How a manual gearbox's lever works on this vehicle.
    pub pattern: &'static dyn ManualPattern,
    pub peak_torque: f64,
    /// The engine's name.
    pub engine_name: String,
    /// The engine's displacement in litres, if known, for an engine sound.
    pub litres: Option<f64>,
    /// The engine sound preset the engine is heard as, if it names one.
    pub voice: Option<String>,
    /// For an engine with a turbo, the pressure it makes at full boost, bar.
    pub boost_bar: Option<f64>,
    /// Air drag: the force is `drag * v * |v|`.
    drag: f64,
    /// Rolling resistance at speed, N.
    rolling: f64,
}

impl Vehicle {
    /// Builds the vehicle for `spec` with nothing tuned: see [`Vehicle::build_params`].
    ///
    /// # Errors
    /// When the numbers cannot make a working drivetrain.
    pub fn build(
        spec: &VehicleSpec,
        speed: f64,
        gearbox: GearboxType,
    ) -> Result<Self, ConfigError> {
        Self::build_params(&resolve(spec, &Tuning::default())?, speed, gearbox)
    }

    /// Builds the vehicle from its numbers, already moving at `speed` m/s along its length
    /// (negative backwards). A manual is in neutral at idle if it is nearly stopped, otherwise in
    /// the gear that suits the speed with the engine turning to match. An automatic is in drive,
    /// or in reverse if the vehicle is rolling backwards.
    ///
    /// # Errors
    /// When the numbers cannot make a working drivetrain.
    pub fn build_params(
        params: &VehicleParams,
        speed: f64,
        gearbox: GearboxType,
    ) -> Result<Self, ConfigError> {
        ensure(speed.is_finite(), "the speed must be finite")?;
        let engine_def = &params.engine;
        let redline_rpm = engine_def.redline_rpm;
        let radius = params.wheel_radius;
        let peak = engine_def.peak_torque();
        let curve = Curve::new(engine_def.torque_curve.clone())?;
        let turbo = match &engine_def.turbo {
            Some(t) => Some(turbo_for(engine_def, t)?),
            None => None,
        };
        let (friction_base, friction_per_krpm) = engine_braking(engine_def);
        let boost_bar = turbo.as_ref().map(|t| t.boost_bar);
        let engine = Engine::new(EngineSpec {
            turbo,
            intake: engine_def.intake,
            torque_curve: curve.clone(),
            inertia: engine_def.inertia,
            friction_base,
            friction_per_krpm,
            compression_torque: COMPRESSION_SHARE * friction_base,
            idle_rpm: engine_def.idle_rpm,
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
        let pattern = params.class.manual_pattern();
        let built = gearbox.build(&Fitting {
            ratios: &params.ratios,
            speed,
            wheel_radius: radius,
            redline_rpm,
            peak_torque: peak,
            torque_curve: curve,
            intake: engine_def.intake,
            pattern,
        })?;
        let gear = built.gear;
        let mut drivetrain = Drivetrain::new(
            engine,
            built.coupling,
            built.gearbox,
            params.layout,
            reflected_vehicle_inertia(params.mass, radius),
        )?;
        drivetrain.set_differential(params.differential);
        drivetrain.ignite();
        let total = params.ratios.total(gear);
        if total != 0.0 {
            let engine_speed = (speed / radius * total).clamp(
                engine_def.idle_rpm * crate::units::RAD_S_PER_RPM,
                JOIN_MAX_SHARE * rpm_to_rad_s(redline_rpm),
            );
            drivetrain.set_engine_speed(engine_speed);
        }

        Ok(Self {
            drivetrain,
            class: params.class,
            mass: params.mass,
            wheel_radius: radius,
            redline_rpm,
            idle_rpm: engine_def.idle_rpm,
            cylinders: engine_def.cylinders,
            forward_gears: params.ratios.forward_gears(),
            gearbox,
            pattern,
            peak_torque: peak,
            engine_name: engine_def.name.clone(),
            litres: engine_def.litres,
            voice: engine_def.voice.clone(),
            boost_bar,
            drag: params.drag,
            rolling: params.rolling,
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

/// What the engine holds back with when the throttle is shut: N·m at rest, and N·m more for each
/// thousand rpm. Its size decides, so a turbo's extra torque does not brake; without one, its
/// torque is all there is to go by.
fn engine_braking(engine: &EngineDef) -> (f64, f64) {
    let krpm = engine.redline_rpm / 1000.0;
    match engine.breathing_litres.or(engine.litres) {
        Some(litres) => {
            // A four-stroke: mean pressure times displacement over two turns.
            let per_bar = 1e5 * litres * 1e-3 / (4.0 * core::f64::consts::PI);
            (
                BRAKING_BAR_AT_REST * per_bar,
                BRAKING_BAR_RISE * per_bar / krpm,
            )
        }
        None => {
            let peak = engine.peak_torque();
            (
                FRICTION_BASE_SHARE * peak,
                (FRICTION_AT_REDLINE_SHARE - FRICTION_BASE_SHARE) * peak / krpm,
            )
        }
    }
}

/// The turbocharging of `engine`, with what its data leaves out worked out.
fn turbo_for(engine: &EngineDef, turbo: &TurboDef) -> Result<Turbo, ConfigError> {
    let unboosted = Curve::new(turbo.unboosted_curve.clone())?;
    let most = turbo
        .unboosted_curve
        .iter()
        .map(|&(_, t)| t)
        .fold(0.0, f64::max);
    let litres = engine
        .breathing_litres
        .or(engine.litres)
        .unwrap_or(most / TORQUE_PER_LITRE);
    let each = litres / f64::from(turbo.count.max(1));
    Ok(Turbo {
        unboosted,
        // As much more air as it takes for the engine's torque over what it makes without.
        boost_bar: turbo
            .boost_bar
            .unwrap_or_else(|| (engine.peak_torque() / most.max(1.0) - 1.0).max(0.0)),
        wheel: turbo
            .wheel_mm
            .unwrap_or_else(|| WHEEL_FOR_A_LITRE * each.powf(WHEEL_GROWTH))
            / 1000.0,
        turbine: turbo
            .turbine_flow
            .unwrap_or_else(|| engine.intake.turbine_per_litre() * each),
        count: turbo.count,
        litres,
    })
}

/// How many cylinders an engine sound has when none is given: a guess from the torque. Bikes get
/// four, and small engines four, mid-sized six, big ones eight.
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
    fn a_given_top_speed_replaces_the_stock_one_in_the_drag() {
        let spec = spec();
        let stock = resolve(&spec, &Tuning::default()).unwrap();
        let faster = resolve(
            &spec,
            &Tuning {
                top_speed: Some(1.5 * 43.7),
                ..Tuning::default()
            },
        )
        .unwrap();
        // The same engine has to beat less drag to settle at a higher speed.
        assert!(faster.drag < stock.drag, "{} {}", faster.drag, stock.drag);
        let bad = resolve(
            &spec,
            &Tuning {
                top_speed: Some(0.0),
                ..Tuning::default()
            },
        );
        assert!(bad.is_err());
    }

    #[test]
    fn a_car_builds_for_either_gearbox() {
        for gearbox in GearboxType::ALL {
            let vehicle = Vehicle::build(&spec(), 0.0, gearbox).unwrap();
            assert_eq!(vehicle.forward_gears, 4);
            assert_eq!(vehicle.pattern.id(), "h_pattern");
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
        assert_eq!(bike.pattern.id(), "sequential");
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

    // ---- tuning ----

    fn big_v8() -> EngineTuning {
        EngineTuning {
            name: Some("Test V8".to_owned()),
            cylinders: Some(8),
            redline_rpm: Some(5200.0),
            idle_rpm: Some(750.0),
            litres: None,
            breathing_litres: None,
            intake: None,
            voice: None,
            inertia: Some(0.28),
            torque_curve: Some(vec![
                (1000.0, 420.0),
                (2000.0, 560.0),
                (3200.0, 640.0),
                (4400.0, 590.0),
                (5200.0, 470.0),
            ]),
            turbo: None,
        }
    }

    fn tuned(engine: EngineTuning) -> Tuning {
        Tuning {
            engine,
            ..Tuning::default()
        }
    }

    #[test]
    fn an_engine_that_is_given_is_used_as_it_is_and_not_scaled_to_the_stock_pull() {
        let params = resolve(&spec(), &tuned(big_v8())).unwrap();
        assert_eq!(params.engine.name, "Test V8");
        assert_eq!(params.engine.peak_torque(), 640.0);
        assert_eq!(params.engine.cylinders, 8);
        assert_eq!(params.engine.idle_rpm, 750.0);
        let vehicle = Vehicle::build_params(&params, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(vehicle.peak_torque, 640.0);
        assert_eq!(vehicle.redline_rpm, 5200.0);
        assert_eq!(vehicle.cylinders, 8);
        assert_eq!(vehicle.engine_name, "Test V8");
    }

    #[test]
    fn engine_braking_goes_by_the_size_and_not_by_the_torque() {
        let braking = |litres: Option<f64>, breathing_litres: Option<f64>| {
            let tuning = tuned(EngineTuning {
                litres,
                breathing_litres,
                ..big_v8()
            });
            engine_braking(&resolve(&spec(), &tuning).unwrap().engine)
        };
        let small = braking(Some(2.0), None);
        let big = braking(Some(6.0), None);
        assert!((big.0 / small.0 - 3.0).abs() < 1e-9 && (big.1 / small.1 - 3.0).abs() < 1e-9);
        // 5 litres at 0.7 bar.
        assert!((braking(Some(5.0), None).0 - 27.85).abs() < 0.1);
        assert_eq!(braking(Some(2.0), Some(6.0)), big);
        // Size unknown: from the 640 N·m peak.
        assert_eq!(braking(None, None).0, FRICTION_BASE_SHARE * 640.0);
    }

    #[test]
    fn the_intake_follows_the_fuel_unless_the_engine_names_one() {
        let intake = |diesel: bool, named: Option<&'static dyn Intake>| {
            let spec = VehicleSpec { diesel, ..spec() };
            let tuning = tuned(EngineTuning {
                intake: named,
                ..EngineTuning::default()
            });
            resolve(&spec, &tuning).unwrap().engine.intake.id()
        };
        assert_eq!(intake(false, None), "throttle");
        assert_eq!(intake(true, None), "fuel-metered");
        assert_eq!(intake(false, Some(&FuelMetered)), "fuel-metered");
    }

    #[test]
    fn without_a_curve_the_derived_one_is_scaled_to_the_stock_pull() {
        let derived = resolve(&spec(), &Tuning::default()).unwrap();
        let engine = EngineTuning {
            redline_rpm: Some(7000.0),
            ..EngineTuning::default()
        };
        let revvier = resolve(&spec(), &tuned(engine)).unwrap();
        // A different redline gives different ratios, and the torque is chosen for the first
        // gear's pull, so it follows.
        assert_ne!(derived.engine.redline_rpm, revvier.engine.redline_rpm);
        let first = |p: &VehicleParams| p.ratios.total(Gear::Forward(1));
        let pull = |p: &VehicleParams| p.engine.peak_torque() * first(p);
        assert!((pull(&derived) / pull(&revvier) - 1.0).abs() < 0.2);
    }

    #[test]
    fn ratios_that_are_given_are_used_and_the_top_speed_still_comes_from_the_stock_one() {
        let tuning = Tuning {
            engine: big_v8(),
            gearbox: GearboxTuning {
                forward: Some(vec![2.5, 1.6, 1.0]),
                reverse: Some(2.2),
                final_drive: Some(3.42),
            },
            wheel_radius: Some(0.34),
            ..Tuning::default()
        };
        let params = resolve(&spec(), &tuning).unwrap();
        assert_eq!(params.ratios.forward_gears(), 3);
        assert_eq!(params.wheel_radius, 0.34);
        assert!((params.ratios.total(Gear::Forward(1)) - 2.5 * 3.42).abs() < 1e-9);
        let vehicle = Vehicle::build_params(&params, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(vehicle.forward_gears, 3);
        // Drag still settles the top gear near the stock top speed: at that speed the
        // resistance balances the engine's force there.
        let top = spec().gear_top_speeds[3] * TOP_SPEED_SHARE;
        assert!(vehicle.resistance(top) > 0.0);
    }

    #[test]
    fn tuning_layers_with_the_later_one_winning_field_by_field() {
        let archetype = Tuning {
            engine: EngineTuning {
                cylinders: Some(6),
                redline_rpm: Some(6000.0),
                ..EngineTuning::default()
            },
            gearbox: GearboxTuning {
                final_drive: Some(3.0),
                ..GearboxTuning::default()
            },
            wheel_radius: Some(0.3),
            mass: Some(300.0),
            top_speed: Some(50.0),
            differential: Some(DifferentialType::LIMITED_SLIP),
        };
        let vehicle = Tuning {
            engine: EngineTuning {
                redline_rpm: Some(7000.0),
                ..EngineTuning::default()
            },
            gearbox: GearboxTuning {
                reverse: Some(2.0),
                ..GearboxTuning::default()
            },
            ..Tuning::default()
        };
        let merged = archetype.over(&vehicle);
        assert_eq!(merged.engine.cylinders, Some(6));
        assert_eq!(merged.engine.redline_rpm, Some(7000.0));
        assert_eq!(merged.gearbox.final_drive, Some(3.0));
        assert_eq!(merged.gearbox.reverse, Some(2.0));
        assert_eq!(merged.wheel_radius, Some(0.3));
        assert_eq!(merged.differential, Some(DifferentialType::LIMITED_SLIP));
        assert_eq!(merged.mass, Some(300.0));
    }

    #[test]
    fn a_bad_tuning_is_refused() {
        let bad = |tuning: Tuning| resolve(&spec(), &tuning).is_err();
        assert!(bad(Tuning {
            wheel_radius: Some(0.0),
            ..Tuning::default()
        }));
        assert!(bad(tuned(EngineTuning {
            redline_rpm: Some(-1.0),
            ..EngineTuning::default()
        })));
        assert!(bad(tuned(EngineTuning {
            torque_curve: Some(vec![(3000.0, 100.0), (2000.0, 120.0)]),
            ..EngineTuning::default()
        })));
        assert!(bad(tuned(EngineTuning {
            torque_curve: Some(vec![(1000.0, 0.0), (2000.0, 0.0)]),
            ..EngineTuning::default()
        })));
        assert!(bad(Tuning {
            gearbox: GearboxTuning {
                forward: Some(Vec::new()),
                ..GearboxTuning::default()
            },
            ..Tuning::default()
        }));
        assert!(bad(Tuning {
            gearbox: GearboxTuning {
                final_drive: Some(f64::NAN),
                ..GearboxTuning::default()
            },
            ..Tuning::default()
        }));
    }

    #[test]
    fn a_mass_that_is_given_is_the_mass_the_vehicle_moves() {
        let tuning = Tuning {
            engine: big_v8(),
            mass: Some(850.0),
            ..Tuning::default()
        };
        let light = resolve(&spec(), &tuning).unwrap();
        assert_eq!(light.mass, 850.0);
        let vehicle = Vehicle::build_params(&light, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(vehicle.mass, 850.0);
        // The engine is not rescaled by it: only the stock mass is behind a derived engine.
        let heavy = resolve(&spec(), &tuned(big_v8())).unwrap();
        assert_eq!(heavy.engine.peak_torque(), light.engine.peak_torque());
        let bad = Tuning {
            mass: Some(-1.0),
            ..Tuning::default()
        };
        assert!(resolve(&spec(), &bad).is_err());
    }

    #[test]
    fn an_engine_with_a_turbo_builds_with_it_and_without_one_it_does_not() {
        let turbo = TurboDef {
            unboosted_curve: vec![(1000.0, 200.0), (3000.0, 260.0), (5200.0, 280.0)],
            boost_bar: None,
            wheel_mm: None,
            turbine_flow: None,
            count: 1,
        };
        let with = EngineTuning {
            turbo: Some(turbo),
            ..big_v8()
        };
        let params = resolve(&spec(), &tuned(with)).unwrap();
        assert!(params.engine.turbo.is_some());
        let mut vehicle = Vehicle::build_params(&params, 0.0, GearboxType::MANUAL).unwrap();
        // 640 N·m boosted over 280 without.
        assert!((vehicle.boost_bar.unwrap() - (640.0 / 280.0 - 1.0)).abs() < 1e-9);
        let mut given = params.clone();
        given.engine.turbo.as_mut().unwrap().boost_bar = Some(1.4);
        let given = Vehicle::build_params(&given, 0.0, GearboxType::MANUAL).unwrap();
        assert_eq!(given.boost_bar, Some(1.4));
        assert!(vehicle.drivetrain.step(0.01, &Default::default()).boost < 0.01);
        let plain = resolve(&spec(), &tuned(big_v8())).unwrap();
        assert!(plain.engine.turbo.is_none());
        // A turbo whose numbers cannot work is refused when it is built.
        let mut bad = params.clone();
        bad.engine.turbo.as_mut().unwrap().wheel_mm = Some(0.0);
        assert!(Vehicle::build_params(&bad, 0.0, GearboxType::MANUAL).is_err());
    }
}
