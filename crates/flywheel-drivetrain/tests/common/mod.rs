//! Reference parts and a minimal vehicle to drive them in the scenario tests.
#![allow(dead_code)]

use flywheel_drivetrain::*;

pub const FRAME: f64 = 1.0 / 60.0;
pub const WHEEL_RADIUS: f64 = 0.31;
pub const MASS: f64 = 1300.0;

/// A 2.0 litre naturally aspirated petrol engine, around 155 hp.
pub fn engine_spec() -> EngineSpec {
    EngineSpec {
        turbo: None,
        // Straight from the pedal, so the scenarios judge the rest on its own.
        intake: &FuelMetered,
        torque_curve: Curve::new([
            (800.0, 100.0),
            (1000.0, 120.0),
            (2000.0, 150.0),
            (3000.0, 175.0),
            (4000.0, 190.0),
            (5000.0, 195.0),
            (6000.0, 185.0),
            (6500.0, 170.0),
            (7000.0, 140.0),
        ])
        .unwrap(),
        inertia: 0.2,
        friction_base: 15.0,
        friction_per_krpm: 5.0,
        compression_torque: 100.0,
        idle_rpm: 850.0,
        idle_gain: 2.0,
        idle_max_throttle: 0.45,
        limiter_rpm: 6800.0,
        limiter_hysteresis_rpm: 150.0,
        stall_rpm: 400.0,
        starter_torque: 90.0,
        cranking_rpm: 220.0,
        start_delay: 0.4,
    }
}

pub fn engine() -> Engine {
    Engine::new(engine_spec()).unwrap()
}

pub fn manual_ratios() -> GearRatios {
    GearRatios::new([3.6, 2.1, 1.45, 1.1, 0.9], 3.5, 3.9, 0.92).unwrap()
}

pub fn vehicle_inertia() -> f64 {
    reflected_vehicle_inertia(MASS, WHEEL_RADIUS)
}

/// A rear-wheel-drive manual car with an engine that is running, in neutral.
pub fn manual_car() -> (Drivetrain, Car) {
    let mut drivetrain = Drivetrain::new(
        engine(),
        Clutch::new(350.0).unwrap(),
        HPatternGearbox::new(manual_ratios(), 0.2).unwrap(),
        DriveLayout::Rear,
        vehicle_inertia(),
    )
    .unwrap();
    drivetrain.ignite();
    (drivetrain, Car::new())
}

/// The same car with the gear already selected, and the car moving at the speed that matches the
/// engine's idle speed in that gear.
pub fn manual_car_in(gear: Gear) -> (Drivetrain, Car) {
    let mut drivetrain = Drivetrain::new(
        engine(),
        Clutch::new(350.0).unwrap(),
        HPatternGearbox::new(manual_ratios(), 0.2)
            .unwrap()
            .in_gear(gear)
            .unwrap(),
        DriveLayout::Rear,
        vehicle_inertia(),
    )
    .unwrap();
    drivetrain.ignite();
    let ratio = manual_ratios().total(gear);
    let mut car = Car::new();
    if ratio != 0.0 {
        car.speed = drivetrain.engine_speed() / ratio * WHEEL_RADIUS;
    }
    (drivetrain, car)
}

/// The manual car in `gear`, rolling at the speed where the engine turns at `rpm`, clutch out.
pub fn manual_car_at(gear: Gear, rpm: f64) -> (Drivetrain, Car) {
    let (mut drivetrain, mut car) = manual_car_in(gear);
    let engine_speed = rpm_to_rad_s(rpm);
    drivetrain.set_engine_speed(engine_speed);
    car.speed = engine_speed / manual_ratios().total(gear) * WHEEL_RADIUS;
    (drivetrain, car)
}

/// A driver letting the clutch out: from the start of the bite zone to fully engaged over
/// `seconds`.
pub fn clutch_release(time: f64, seconds: f64) -> f64 {
    (0.7 - 0.55 * time / seconds).max(0.15)
}

pub fn auto_car() -> (Drivetrain, Car) {
    auto_car_with(false)
}

/// The automatic car, with or without a lock-up clutch on its converter. The clutch holds 210 N·m
/// (a little over the engine's peak) and is applied from third gear up, above 1800 rpm, with the
/// pedal under 60 %; it lets go over 80 % below the top gear.
pub fn auto_car_with(lockup: bool) -> (Drivetrain, Car) {
    auto_car_shifting(lockup, 0.0, 1.0)
}

/// The automatic car with shifts that take `shift_time` seconds, and the share of the pedal the
/// engine is given through each one.
pub fn auto_car_shifting(lockup: bool, shift_time: f64, shift_throttle: f64) -> (Drivetrain, Car) {
    let converter = TorqueConverter::from_stall(190.0, 2800.0).unwrap();
    let converter = if lockup {
        converter.with_lockup(210.0).unwrap()
    } else {
        converter
    };
    let mut drivetrain = Drivetrain::new(
        engine(),
        converter,
        HydraulicAutomaticGearbox::new(
            GearRatios::new([3.6, 2.1, 1.45, 1.0, 0.75], 3.5, 3.6, 0.9).unwrap(),
            HydraulicAutomaticSpec {
                upshift_rpm: (2200.0, 6200.0),
                downshift_rpm: (1000.0, 3000.0),
                engine_torque: engine_spec().torque_curve,
                intake: engine_spec().intake,
                redline_rpm: engine_spec().limiter_rpm,
                upshift_load_margin: 1.25,
                pedal_exponent: 1.0,
                min_shift_interval: 0.7,
                shift_time,
                shift_throttle,
                lockup: lockup.then_some(LockupSpec {
                    min_gear: 3,
                    min_input_rpm: 1800.0,
                    release_pedal: 0.8,
                    apply_pedal: 0.6,
                    apply_time: 0.5,
                    release_time: 0.15,
                    settle_time: 1.0,
                }),
            },
        )
        .unwrap(),
        DriveLayout::Rear,
        vehicle_inertia(),
    )
    .unwrap();
    drivetrain.ignite();
    (drivetrain, Car::new())
}

pub fn electric_car() -> (Drivetrain, Car) {
    let motor = ElectricMotor::new(MotorSpec {
        peak_torque: 250.0,
        base_rpm: 4000.0,
        max_rpm: 14000.0,
        inertia: 0.05,
        regen_torque: 60.0,
        regen_fade_rpm: 300.0,
    })
    .unwrap();
    let drivetrain = Drivetrain::new(
        motor,
        DirectCoupling,
        SingleSpeedGearbox::new(GearRatios::new([9.0], 9.0, 1.0, 0.97).unwrap()).unwrap(),
        DriveLayout::Rear,
        reflected_vehicle_inertia(1800.0, WHEEL_RADIUS),
    )
    .unwrap();
    (drivetrain, Car::with_mass(1800.0))
}

/// A point mass on a straight road, with air drag and rolling resistance.
pub struct Car {
    pub mass: f64,
    /// Half rho Cd A, so drag force is `drag * v * |v|`.
    pub drag: f64,
    /// Rolling resistance, N.
    pub rolling: f64,
    /// Speed, m/s.
    pub speed: f64,
    /// The brakes hold the car still.
    pub hold: bool,
    /// Road slope, rise over run (0.1 is a 10 % grade).
    pub grade: f64,
    /// Tell the drivetrain about the road's resistance (as `external_wheel_torque`). Off, it has
    /// to find out for itself from the wheel speed, as it will in the game.
    pub report_resistance: bool,
}

impl Car {
    pub fn new() -> Self {
        Self::with_mass(MASS)
    }

    pub fn with_mass(mass: f64) -> Self {
        Self {
            mass,
            drag: 0.4,
            rolling: 0.012 * mass * 9.81,
            speed: 0.0,
            hold: false,
            grade: 0.0,
            report_resistance: true,
        }
    }

    pub fn wheel_speed(&self) -> f64 {
        self.speed / WHEEL_RADIUS
    }

    pub fn kmh(&self) -> f64 {
        self.speed * 3.6
    }

    /// Resistance force opposing the motion, N: drag, rolling resistance and the slope.
    pub fn resistance(&self) -> f64 {
        self.drag * self.speed * self.speed.abs()
            + self.rolling * (self.speed / 0.05).clamp(-1.0, 1.0)
            + self.mass * 9.81 * self.grade.atan().sin()
    }

    /// Runs one game frame: tells the drivetrain the wheel speed, applies the torque it returns.
    pub fn frame(&mut self, drivetrain: &mut Drivetrain, dt: f64, input: Input) -> Output {
        let input = Input {
            wheel_speed: self.wheel_speed(),
            external_wheel_torque: if self.hold || !self.report_resistance {
                0.0
            } else {
                -self.resistance() * WHEEL_RADIUS
            },
            ..input
        };
        let output = drivetrain.step(dt, &input);
        if self.hold {
            self.speed = 0.0;
        } else {
            let force = output.wheel_torque / WHEEL_RADIUS - self.resistance();
            self.speed += force / self.mass * dt;
        }
        output
    }
}

/// Runs `seconds` of frames with the same input, returning the last output.
pub fn run(drivetrain: &mut Drivetrain, car: &mut Car, seconds: f64, input: Input) -> Output {
    let frames = (seconds / FRAME).round() as usize;
    let mut last = None;
    for _ in 0..frames {
        last = Some(car.frame(drivetrain, FRAME, input));
    }
    last.unwrap()
}

pub fn throttle(value: f64) -> Input {
    Input {
        throttle: value,
        ..Input::default()
    }
}

/// Selects `gear` the way a driver does: clutch in, request, wait out the shift, clutch out.
pub fn select(drivetrain: &mut Drivetrain, car: &mut Car, gear: Gear) {
    let pressed = Input {
        clutch: 1.0,
        ..Input::default()
    };
    car.frame(
        drivetrain,
        FRAME,
        Input {
            shift: ShiftRequest::Gear(gear),
            ..pressed
        },
    );
    run(drivetrain, car, 0.4, pressed);
}
