//! The drivetrain: a power source, a clutch or converter, a gearbox and a differential, stepped at
//! a fixed internal rate.

use crate::coupling::{Coupling, Driveline};
use crate::differential::DriveLayout;
use crate::error::{ConfigError, ensure, positive};
use crate::gearbox::{Gear, Gearbox, GearboxInput, ShiftOutcome, ShiftRequest};
use crate::power::{PowerInput, PowerSource};
use crate::shaft::Shaft;
use crate::units::rad_s_to_rpm;

/// The longest internal step, seconds (1 kHz). A game frame is cut into steps no longer than this,
/// whatever its length, so the clutch behaves the same at 25 and 120 frames per second.
pub const MAX_SUBSTEP: f64 = 0.001;

/// Frames longer than this (a hitch, a pause) are clamped, seconds.
pub const MAX_FRAME_TIME: f64 = 0.1;

/// Time constant of the road load estimate, seconds.
const ROAD_LOAD_FILTER_TIME: f64 = 0.5;

/// One frame's road load sample is clamped to this, N·m, so a crash cannot swamp the estimate.
const ROAD_LOAD_SAMPLE_LIMIT: f64 = 5000.0;

/// Everything the driver and the game feed the drivetrain for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Input {
    /// Throttle pedal, 0 to 1.
    pub throttle: f64,
    /// Clutch pedal, 0 released to 1 fully pressed. Ignored with a torque converter or a direct
    /// coupling.
    pub clutch: f64,
    /// The driver's one-shot gear request. Pass it for one frame only.
    pub shift: ShiftRequest,
    /// The starter button is held.
    pub starter: bool,
    /// The speed of the driven wheels as the game has it at the start of the frame, rad/s, forward
    /// positive.
    pub wheel_speed: f64,
    /// Torque the world puts on the driven wheels besides the drivetrain (brakes, drag, rolling
    /// resistance), N·m, forward positive. Optional: zero if the game applies those itself. It only
    /// matters for deciding when the clutch grips.
    pub external_wheel_torque: f64,
}

/// What the drivetrain did over one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Output {
    /// Mean torque the drivetrain put on the driven wheels over the frame, N·m (negative in reverse
    /// and when engine braking slows the car).
    pub wheel_torque: f64,
    /// The part of `wheel_torque` on the front axle, N·m.
    pub front_torque: f64,
    /// The part of `wheel_torque` on the rear axle, N·m.
    pub rear_torque: f64,
    /// Engine (or motor) speed at the end of the frame, rad/s.
    pub engine_speed: f64,
    /// False when the engine is stalled or not started.
    pub engine_running: bool,
    /// The rev limiter is cutting fuel.
    pub limiter_active: bool,
    /// The turbo's boost, 0 (none, or no turbo) to 1 (full).
    pub boost: f64,
    /// The turbo's shaft speed, rpm.
    pub turbo_rpm: f64,
    /// The same as a share of the speed that makes full boost.
    pub turbo_speed: f64,
    /// The throttle the engine was given, 0 to 1: the pedal, less what the gearbox takes off
    /// through a shift. Without what the idle controller adds, and the limiter's cut is
    /// `limiter_active`.
    pub throttle: f64,
    /// The gear the box is in. Neutral during a shift.
    pub gear: Gear,
    /// The gear being shifted into, or the current gear.
    pub target_gear: Gear,
    /// The range selected on a gearbox that has them (an automatic's drive, 3, 2 and 1): the
    /// highest gear it may use. `None` for any other gearbox.
    pub range_limit: Option<u8>,
    /// The clutch is gripping: engine and gearbox turn as one.
    pub clutch_locked: bool,
    /// Engine speed minus the gearbox input speed, rad/s. Zero when locked or in neutral.
    pub slip_speed: f64,
    /// What came of this frame's [`ShiftRequest`].
    pub shift: ShiftOutcome,
    /// The drivetrain's estimate of the torque the road puts against the driven wheels, N·m,
    /// positive when it resists forward motion (uphill, drag, brakes). See [`Drivetrain`].
    pub road_load: f64,
}

impl Output {
    /// The engine speed in RPM.
    #[must_use]
    pub fn engine_rpm(&self) -> f64 {
        rad_s_to_rpm(self.engine_speed)
    }
}

/// An engine, its clutch or converter, a gearbox and a differential, ready to be stepped.
///
/// The game owns the vehicle's motion. Each frame it tells the drivetrain how fast the driven
/// wheels are turning and gets back the torque to apply to them. Inside the frame the drivetrain
/// steps at 1 kHz and moves its own copy of the wheel speed with the vehicle's `vehicle_inertia`,
/// so a gripping clutch drags the engine along and a stalled engine stops the car. The wheel speed
/// is taken from the game again at the start of the next frame.
///
/// Comparing the wheel speed the game reports with the one the drivetrain predicted from its own
/// torque tells it how much torque the road took off the wheels that it was not told about (a
/// slope, drag, the brakes). That estimate, smoothed over half a second, is the road load an
/// automatic gearbox shifts by.
pub struct Drivetrain {
    power: Box<dyn PowerSource>,
    coupling: Box<dyn Coupling>,
    gearbox: Box<dyn Gearbox>,
    layout: DriveLayout,
    vehicle_inertia: f64,
    wheel_speed: f64,
    locked: bool,
    last_ratio: f64,
    road_load: f64,
    last_dt: f64,
    last_external: f64,
    /// The share of the engine's torque that the last sub-step passed on to the driveline.
    load: f64,
    /// The throttle the last sub-step gave the engine.
    throttle: f64,
    /// Between the gearbox and the wheels.
    shaft: Shaft,
}

impl Drivetrain {
    /// Assembles a drivetrain, with the engine stopped and the gearbox as it was built.
    ///
    /// `vehicle_inertia` is the vehicle's inertia as seen at the driven wheels, kg·m². See
    /// [`reflected_vehicle_inertia`](crate::reflected_vehicle_inertia).
    ///
    /// # Errors
    /// When the inertia or the layout is invalid, or a [`DirectCoupling`](crate::DirectCoupling) is paired with a power
    /// source that cannot turn backwards.
    pub fn new(
        power: impl PowerSource + 'static,
        coupling: impl Coupling + 'static,
        gearbox: impl Gearbox + 'static,
        layout: DriveLayout,
        vehicle_inertia: f64,
    ) -> Result<Self, ConfigError> {
        ensure(
            positive(vehicle_inertia),
            "vehicle inertia must be positive",
        )?;
        layout.validate()?;
        ensure(
            !coupling.needs_reversible_source() || power.can_reverse(),
            "a direct coupling needs a power source that can turn backwards",
        )?;
        Ok(Self {
            power: Box::new(power),
            coupling: Box::new(coupling),
            gearbox: Box::new(gearbox),
            layout,
            vehicle_inertia,
            wheel_speed: 0.0,
            locked: false,
            last_ratio: 0.0,
            road_load: 0.0,
            last_dt: 0.0,
            last_external: 0.0,
            load: 0.0,
            throttle: 0.0,
            shaft: Shaft::default(),
        })
    }

    /// Starts the engine instantly, at idle.
    pub fn ignite(&mut self) {
        self.power.ignite();
    }

    /// Sets the engine speed, rad/s. For joining a car that is already moving: the engine starts
    /// at the speed that matches the wheels instead of winding up through the clutch.
    pub fn set_engine_speed(&mut self, speed: f64) {
        self.power.set_speed(speed);
    }

    /// Engine speed, rad/s.
    #[must_use]
    pub fn engine_speed(&self) -> f64 {
        self.power.speed()
    }

    /// The gear the box is in.
    #[must_use]
    pub fn gear(&self) -> Gear {
        self.gearbox.gear()
    }

    /// Advances the drivetrain by one game frame of `dt` seconds and returns what it did.
    pub fn step(&mut self, dt: f64, input: &Input) -> Output {
        let dt = if dt.is_finite() {
            dt.clamp(0.0, MAX_FRAME_TIME)
        } else {
            0.0
        };
        let input = sanitize(input);

        if dt == 0.0 {
            return self.output(0.0, ShiftOutcome::None);
        }

        self.update_road_load(dt, &input);
        self.wheel_speed = input.wheel_speed;
        // Locked means the engine follows the wheels, so take its speed from them again.
        if self.locked {
            let engine_speed = self.last_ratio * self.wheel_speed;
            if self.last_ratio != 0.0 && (self.power.can_reverse() || engine_speed >= 0.0) {
                self.power.set_speed(engine_speed);
            } else {
                self.locked = false;
            }
        }

        // `dt` is at most MAX_FRAME_TIME, so this is at most 100.
        let steps = (dt / MAX_SUBSTEP).ceil().max(1.0);
        let h = dt / steps;
        let mut impulse = 0.0;
        let mut outcome = ShiftOutcome::None;
        let mut shift = input.shift;
        let mut remaining = steps;
        while remaining > 0.0 {
            let (torque, step_outcome) = self.substep(h, &input, shift);
            impulse += torque * h;
            if shift != ShiftRequest::None {
                outcome = step_outcome;
                shift = ShiftRequest::None;
            }
            remaining -= 1.0;
        }
        self.last_dt = dt;
        self.last_external = input.external_wheel_torque;
        self.output(impulse / dt, outcome)
    }

    /// Folds the torque the last frame did not account for into the road load estimate. The
    /// drivetrain predicted the wheel speed from its own torque and the external torque it was
    /// told about; the game's speed differs by what the road did on top of that.
    fn update_road_load(&mut self, dt: f64, input: &Input) {
        if self.last_dt <= 0.0 {
            return;
        }
        let unaccounted =
            self.vehicle_inertia * (input.wheel_speed - self.wheel_speed) / self.last_dt;
        let sample = (-(self.last_external + unaccounted))
            .clamp(-ROAD_LOAD_SAMPLE_LIMIT, ROAD_LOAD_SAMPLE_LIMIT);
        let weight = 1.0 - (-dt / ROAD_LOAD_FILTER_TIME).exp();
        self.road_load += (sample - self.road_load) * weight;
    }

    fn output(&self, wheel_torque: f64, shift: ShiftOutcome) -> Output {
        let (front_torque, rear_torque) = self.layout.split(wheel_torque);
        let ratio = self.last_ratio;
        Output {
            wheel_torque,
            front_torque,
            rear_torque,
            engine_speed: self.power.speed(),
            engine_running: self.power.running(),
            limiter_active: self.power.limiter_active(),
            boost: self.power.boost(),
            turbo_rpm: self.power.turbo_rpm(),
            turbo_speed: self.power.turbo_speed(),
            throttle: self.throttle,
            gear: self.gearbox.gear(),
            target_gear: self.gearbox.target(),
            range_limit: self.gearbox.range_limit(),
            clutch_locked: self.locked,
            slip_speed: if ratio == 0.0 || self.locked {
                0.0
            } else {
                self.power.speed() - ratio * self.wheel_speed
            },
            shift,
            road_load: self.road_load,
        }
    }

    /// One internal step. Returns the torque put on the wheels and what the gearbox made of the
    /// shift request.
    fn substep(&mut self, h: f64, input: &Input, shift: ShiftRequest) -> (f64, ShiftOutcome) {
        let outcome = self.gearbox.update(
            h,
            &GearboxInput {
                shift,
                clutch: input.clutch,
                throttle: input.throttle,
                engine_speed: self.power.speed(),
                wheel_speed: self.wheel_speed,
                road_load: self.road_load,
            },
        );
        let ratio = self.gearbox.ratio();
        let efficiency = self.gearbox.efficiency();
        if ratio != self.last_ratio {
            self.locked = false;
            self.last_ratio = ratio;
        }
        if ratio != 0.0 && self.coupling.always_locked() && !self.locked {
            self.locked = true;
            self.power.set_speed(ratio * self.wheel_speed);
        }

        let vehicle = self.vehicle_inertia;
        let external = input.external_wheel_torque;
        self.throttle = input.throttle.min(self.gearbox.throttle_limit());
        let engine_torque = self.power.torque(
            &PowerInput {
                throttle: self.throttle,
                starter: input.starter,
                load: self.load,
            },
            h,
        );
        let inertia = self.power.inertia();
        let can_reverse = self.power.can_reverse();
        let engine_speed = self.power.speed();
        let wheel_speed = self.wheel_speed;

        let wheel_torque;
        let new_engine_speed;
        let new_wheel_speed;

        if ratio == 0.0 {
            // Neutral, or in the middle of a shift: the engine is free and the gearbox carries nothing.
            self.locked = false;
            wheel_torque = 0.0;
            self.shaft.relax();
            self.load = 0.0;
            new_engine_speed = engine_speed + h * engine_torque / inertia;
            new_wheel_speed = wheel_speed + h * external / vehicle;
        } else {
            let input_speed = ratio * wheel_speed;
            let solution =
                locked_solution(engine_torque, inertia, vehicle, ratio, external, efficiency);

            if self.coupling.lockable() {
                let capacity = self
                    .coupling
                    .holding_torque(input.clutch, self.gearbox.lockup());
                let feasible = can_reverse || input_speed >= 0.0;
                let required = solution.clutch_torque.abs();
                if self.locked {
                    if required > capacity || !feasible {
                        self.locked = false;
                    }
                } else if feasible
                    && capacity > 0.0
                    && (engine_speed - input_speed).abs() <= self.coupling.slip_speed()
                    && required <= capacity
                {
                    self.locked = true;
                }
            }

            if self.locked {
                self.load = load_share(engine_torque, solution.clutch_torque);
                let mut speed = engine_speed + h * solution.engine_accel;
                if !can_reverse {
                    speed = speed.max(0.0);
                }
                new_engine_speed = speed;
                new_wheel_speed = speed / ratio;
                wheel_torque = solution.efficiency * ratio * solution.clutch_torque;
            } else {
                let clutch_torque = self.coupling.slipping_torque(
                    &Driveline {
                        engine_speed,
                        input_speed,
                        engine_torque,
                        engine_inertia: inertia,
                        vehicle_inertia: vehicle,
                        ratio,
                        external,
                        efficiency,
                    },
                    input.clutch,
                    self.gearbox.lockup(),
                    h,
                );
                self.load = load_share(engine_torque, clutch_torque);
                let efficiency = if clutch_torque >= 0.0 {
                    efficiency
                } else {
                    1.0 / efficiency
                };
                wheel_torque = efficiency * ratio * clutch_torque;
                let mut speed = engine_speed + h * (engine_torque - clutch_torque) / inertia;
                if !can_reverse {
                    speed = speed.max(0.0);
                }
                new_engine_speed = speed;
                new_wheel_speed = wheel_speed + h * (wheel_torque + external) / vehicle;
            }
        }

        // The engine and the wheels are moved as if joined stiffly; what the wheels are given
        // comes through the springy shaft, and adds up to the same push.
        // Not with the engine stopped: holding a car still through a spring that lags turns
        // into a wobble that walks it along, up a slope too.
        let delivered = if ratio == 0.0 {
            wheel_torque
        } else if self.power.running()
            && self.coupling.winds_up(input.clutch, self.gearbox.lockup())
        {
            self.shaft.carry(wheel_torque, ratio, h)
        } else {
            self.shaft.pass(wheel_torque)
        };
        self.power.set_speed(new_engine_speed);
        self.wheel_speed = new_wheel_speed;
        self.power.settle(h);
        (delivered, outcome)
    }
}

/// The share of the engine's torque that goes into the driveline: nothing for a free engine,
/// all of it when the engine and the vehicle turn as one and the engine is driving.
fn load_share(engine_torque: f64, carried: f64) -> f64 {
    if engine_torque > 1.0 {
        (carried / engine_torque).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Replaces non-finite or out-of-range inputs with safe values.
fn sanitize(input: &Input) -> Input {
    let finite = |value: f64| if value.is_finite() { value } else { 0.0 };
    Input {
        throttle: finite(input.throttle).clamp(0.0, 1.0),
        clutch: finite(input.clutch).clamp(0.0, 1.0),
        shift: input.shift,
        starter: input.starter,
        wheel_speed: finite(input.wheel_speed),
        external_wheel_torque: finite(input.external_wheel_torque),
    }
}

/// The engine and the wheels turning as one.
struct LockedSolution {
    /// Angular acceleration of the engine (and, through the ratio, of the wheels), rad/s².
    engine_accel: f64,
    /// Torque the coupling must carry to hold them together, N·m (positive: engine drives wheels).
    clutch_torque: f64,
    /// The efficiency that applies to this direction of power flow.
    efficiency: f64,
}

/// Solves the engine and vehicle as one rigid body. With the wheel speed `w` and engine speed
/// `ratio * w`, the engine obeys `Ie a = Te - Tc` and the wheels `Jv a / ratio = e ratio Tc + Text`,
/// where `e` is the efficiency (or its inverse when the wheels drive the engine).
fn locked_solution(
    engine_torque: f64,
    engine_inertia: f64,
    vehicle_inertia: f64,
    ratio: f64,
    external: f64,
    efficiency: f64,
) -> LockedSolution {
    let solve = |e: f64| {
        let accel = (engine_torque + external / (e * ratio))
            / (engine_inertia + vehicle_inertia / (e * ratio * ratio));
        (accel, engine_torque - engine_inertia * accel)
    };
    // Find which way the power flows with no losses, then apply the losses for that direction.
    let (_, lossless_torque) = solve(1.0);
    let e = if lossless_torque >= 0.0 {
        efficiency
    } else {
        1.0 / efficiency
    };
    let (engine_accel, clutch_torque) = solve(e);
    LockedSolution {
        engine_accel,
        clutch_torque,
        efficiency: e,
    }
}
