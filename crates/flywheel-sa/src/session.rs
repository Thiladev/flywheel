//! Phase 4: Flywheel driving the player's car. One [`Session`] per vehicle: it turns what the
//! game tells `CalculateDriveAcceleration` (gas pedal, speed) and what the driver does (clutch,
//! gear keys) into the velocity change the game applies to the driven wheels.
//!
//! For a car whose wheels the vehicle physics turns, a frame goes in three parts instead: the
//! pedals ([`Session::begin_wheels`]), then the engine stepped against the four wheels as the
//! tyres are (the session is their [`WheelDrive`]), then [`Session::finish_wheels`].
//!
//! Pure logic, no game memory: tested on any host.

use flywheel_audio::GasPreset;
use flywheel_chassis::{Spinner, WheelDrive};
use flywheel_drivetrain::{
    ClutchInput, DriverInput, Gear, GearboxType, Input, Output, Pedals, Rotor, ShiftOutcome,
    ShiftRequest, Tuning, Vehicle, VehicleClass, Wants, WheelFrame,
};

use crate::derive::{UNITS_TO_MS, build_tuned};
use crate::hud::{Boost, Dashboard};
use crate::stock::VehicleInfo;
use flywheel_camera::Cues;

/// The largest air resistance a vehicle can plausibly have (the stock cars are around 0.002). A
/// value outside 0 to this is not read as air resistance, and nothing is given back for it.
const MAX_AIR_RESISTANCE: f32 = 0.01;
/// The most velocity change one call may return, per driven wheel (game units per frame). It is
/// far above anything real; it only stops a bug from launching the car.
const MAX_RETURNED: f64 = 0.02;
/// Above this speed (m/s) the game's coast braking must be switched off.
const MOVING: f64 = 0.5;
/// A gas pedal pushed this far (either way) is asking for a direction.
const PEDAL_DIRECTION: f64 = 0.2;
/// The smallest gas pedal value that is not "released" to the game's wheel code (it brakes
/// below 0.01).
pub const GAS_FLOOR: f32 = 0.011;

/// The engine note: the pitch of the idle loop is 0.85 in stock SA at a standstill and 1.5 flat
/// out. Here it follows the revs, from `PITCH_BASE` at zero to `PITCH_BASE + PITCH_SPAN` at the
/// redline.
const PITCH_BASE: f64 = 0.75;
const PITCH_SPAN: f64 = 1.05;
/// Louder with revs and with the throttle: this many decibels either side of what the game would
/// play, from quiet (idle, off the throttle) to loud (full throttle at the redline).
const VOLUME_SWING: f64 = 2.5;
/// Below this speed (rpm) the engine makes no sound: a stalled engine winds down to silence.
const SILENT_BELOW_RPM: f64 = 50.0;

/// How fast (seconds) the estimate of the game's unexplained deceleration follows.
const RESIDUAL_FILTER_TIME: f64 = 0.3;

const NOTICE_SECONDS: f64 = 2.5;
const LOG_EVERY_FRAMES: u32 = 10;

/// What the driver is doing this frame, apart from the gas pedal the game already knows about.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controls {
    /// The clutch is a button: pressed or not, and the pedal moves gradually.
    pub clutch: bool,
    /// The clutch is an axis (a pedal), 0 released to 1 pressed. Used as it is, and wins over the
    /// button.
    pub clutch_axis: Option<f64>,
    pub starter: bool,
    /// A gear request made since the last frame.
    pub shift: ShiftRequest,
}

/// How the player's engine should sound this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sound {
    /// Playback speed of the engine loop (1.0 is as recorded).
    pub pitch: f32,
    /// Decibels to add to the volume the game would use.
    pub volume_offset: f32,
    /// No sound at all: the engine is not turning.
    pub silent: bool,
}

/// What the engine sound needs from the simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Voice {
    pub rpm: f64,
    pub load: f64,
    /// The turbo's boost as the drivetrain has it, 0 to 1.
    pub boost: f64,
    /// Its shaft's speed, as a share of the one that makes full boost.
    pub shaft: f64,
    pub running: bool,
    pub limiter: bool,
    pub cylinders: u32,
    pub idle_rpm: f64,
    pub redline_rpm: f64,
    /// The starter is held.
    pub starter: bool,
    /// The gear engaged, 0 for none.
    pub gear: u8,
    /// The car's speed, m/s.
    pub speed: f64,
    /// Displacement, if the engine's data has it.
    pub litres: Option<f64>,
    pub turbo: bool,
    /// The sound preset the engine's data names.
    pub preset: Option<&'static GasPreset>,
}

/// What the game needs back from one call.
#[derive(Clone, Debug, PartialEq)]
pub struct Response {
    /// The velocity change for this frame, per driven wheel touching the ground. Where the
    /// original function would return its value.
    pub returned: f32,
    /// What to write to `m_nCurrentGear`.
    pub gear_byte: u8,
    /// The game's own coast braking (a constant deceleration when the gas is near zero) must be
    /// switched off, because the simulation provides engine braking and drag.
    pub defeat_coast_brake: bool,
    pub log: Vec<String>,
}

/// What the tyres did to the driven wheels over a wheel frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Driven {
    /// What their tyres pushed the car forward with, N.
    pub force: f64,
    /// What their brakes held them back with, N·m.
    pub brake_torque: f64,
    /// How fast the fastest and the slowest of the four turn at their rims, m/s, for the log.
    pub rims: (f64, f64),
}

/// A wheel frame between its start and its end.
struct Turning {
    frame: WheelFrame,
    dt: f64,
}

/// Flywheel's state for one vehicle.
pub struct Session {
    setup: Vehicle,
    /// The gears the game's own tables have: the gear byte written back never goes past it, even
    /// if the vehicle's tuning has more.
    game_gears: u8,
    pedals: Pedals,
    last: Option<Output>,
    speed: f64,
    /// The starter was held at the last frame.
    starter: bool,
    returned: f64,
    frames: u32,
    notice: Option<(String, f64)>,
    logged_gear: Option<u8>,
    was_running: bool,
    gas: f64,
    /// The last call's velocity and the velocity change the simulation asked for then, in game
    /// units, to see what the game did with it.
    previous: Option<(f64, f64)>,
    /// Deceleration the game adds that the simulation did not ask for, m/s² (negative slows).
    residual: f64,
    /// The air resistance the game was taking from the vehicle at the last frame.
    air_resistance: f32,
    turning: Option<Turning>,
    /// The speed a wheel frame ended at, m/s, to see how fast the car is gathering speed.
    ended: Option<f64>,
    rims: (f64, f64),
}

impl Session {
    /// Starts driving a vehicle that is moving at `speed` m/s along its length, with nothing
    /// tuned.
    ///
    /// # Errors
    /// When the vehicle's stock data cannot be turned into a drivetrain.
    #[cfg(test)]
    pub fn new(
        info: &VehicleInfo,
        class: VehicleClass,
        speed: f64,
        gearbox: GearboxType,
    ) -> Result<Self, String> {
        Self::with_tuning(info, class, speed, gearbox, &Tuning::default())
    }

    /// Starts driving a vehicle with the engine, ratios and wheels of `tuning` where it has them.
    ///
    /// # Errors
    /// When the vehicle's stock data and the tuning cannot be turned into a drivetrain.
    pub fn with_tuning(
        info: &VehicleInfo,
        class: VehicleClass,
        speed: f64,
        gearbox: GearboxType,
        tuning: &Tuning,
    ) -> Result<Self, String> {
        Ok(Self {
            setup: build_tuned(info, class, speed, gearbox, tuning)?,
            game_gears: info.gear_count,
            pedals: Pedals::default(),
            last: None,
            speed,
            returned: 0.0,
            frames: 0,
            notice: None,
            logged_gear: None,
            was_running: true,
            starter: false,
            gas: 0.0,
            previous: None,
            residual: 0.0,
            air_resistance: 0.0,
            turning: None,
            ended: None,
            rims: (0.0, 0.0),
        })
    }

    /// The engine's state for the sound. `None` before the first frame.
    pub fn voice(&self) -> Option<Voice> {
        let output = self.last.as_ref()?;
        Some(Voice {
            rpm: output.engine_rpm(),
            load: output.throttle,
            boost: output.boost,
            shaft: output.turbo_speed,
            running: output.engine_running,
            limiter: output.limiter_active,
            cylinders: self.setup.cylinders,
            idle_rpm: self.setup.idle_rpm,
            redline_rpm: self.setup.redline_rpm,
            starter: self.starter,
            gear: match output.gear {
                Gear::Neutral => 0,
                Gear::Reverse => 1,
                Gear::Forward(n) => n,
            },
            speed: self.speed.abs(),
            litres: self.setup.litres,
            turbo: self.setup.boost_bar.is_some(),
            preset: self.setup.voice.as_deref().and_then(GasPreset::by_id),
        })
    }

    /// The engine note for the audio code, from the last frame. `None` before the first one.
    pub fn sound(&self) -> Option<Sound> {
        let output = self.last.as_ref()?;
        let revs = (output.engine_rpm() / self.setup.redline_rpm).clamp(0.0, 1.2);
        let loudness = (0.25 + 0.4 * revs + 0.35 * self.pedals.throttle()).clamp(0.0, 1.0);
        Some(Sound {
            pitch: (PITCH_BASE + PITCH_SPAN * revs) as f32,
            volume_offset: (VOLUME_SWING * (2.0 * loudness - 1.0)) as f32,
            silent: output.engine_rpm() < SILENT_BELOW_RPM,
        })
    }

    /// How the driver changes gear in this session.
    pub fn gearbox(&self) -> GearboxType {
        self.setup.gearbox
    }

    /// The engine's name: "Stock" when it is derived from the stock handling.
    pub fn engine_name(&self) -> &str {
        &self.setup.engine_name
    }

    /// The engine's peak torque, N·m.
    pub fn peak_torque(&self) -> f64 {
        self.setup.peak_torque
    }

    /// The frame's length, s, and the car's speed, m/s, from the game's terms.
    fn frame_of(time_step: f32, velocity: f32) -> (f64, f64) {
        let dt = f64::from(time_step) / UNITS_TO_MS;
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let speed = f64::from(velocity) * UNITS_TO_MS;
        let speed = if speed.is_finite() { speed } else { 0.0 };
        (dt, speed)
    }

    /// Turn what the driver does this frame into what the drivetrain is given: the pedals and
    /// the gear request.
    fn controls_input(&mut self, dt: f64, speed: f64, gas: f32, controls: &Controls) -> Input {
        self.speed = speed;

        // The accelerator pushes the way the gear goes. With the manual pedals the gas is never
        // negative; with the game's own pedals the reverse key at a standstill is a negative gas,
        // which drives reverse gear and is only the brake going forward.
        let gas = f64::from(gas);
        let gas = if gas.is_finite() { gas } else { 0.0 };
        let target = self
            .last
            .map_or(self.setup.drivetrain.gear(), |o| o.target_gear);
        // The gearbox model turns what the driver did, and the pedals, into the gearbox's request.
        let model = self.setup.gearbox;
        let wants = if gas < -PEDAL_DIRECTION {
            Wants::Reverse
        } else if gas > PEDAL_DIRECTION {
            Wants::Forward
        } else {
            Wants::Nothing
        };
        let shift = model.request(&DriverInput {
            requested: controls.shift,
            gear: target,
            range: self.last.and_then(|o| o.range_limit),
            forward_gears: self.setup.forward_gears,
            wants,
            speed,
        });
        let demand = match target {
            Gear::Reverse | Gear::Neutral => gas.abs(),
            Gear::Forward(_) => gas,
        }
        .clamp(0.0, 1.0);
        self.pedals.press_throttle(demand, dt);
        self.pedals.press_clutch(
            ClutchInput {
                button: controls.clutch,
                axis: controls.clutch_axis,
            },
            dt,
        );
        self.gas = gas;
        self.starter = controls.starter;
        if model.has_clutch_pedal() {
            self.pedals
                .update_assist(self.last.as_ref(), speed, self.setup.idle_rpm, dt);
        }
        Input {
            throttle: self.pedals.throttle(),
            // A gearbox without a clutch pedal has a converter or the like to do the job.
            clutch: if model.has_clutch_pedal() {
                self.pedals.clutch_command()
            } else {
                0.0
            },
            shift,
            starter: controls.starter,
            wheel_speed: speed / self.setup.wheel_radius,
            external_wheel_torque: -self.setup.resistance(speed) * self.setup.wheel_radius,
        }
    }

    /// The gear byte the game is to hold.
    fn gear_byte(&self, gear: Gear) -> u8 {
        match gear {
            Gear::Reverse => 0,
            Gear::Neutral => 1,
            Gear::Forward(n) => n.min(self.game_gears),
        }
    }

    /// The rolling radius of the wheels, m.
    pub fn wheel_radius(&self) -> f64 {
        self.setup.wheel_radius
    }

    /// Start a frame in which the vehicle physics turns the wheels, from what
    /// `CalculateDriveAcceleration` was told. Returns the gear byte as it stands.
    pub fn begin_wheels(
        &mut self,
        time_step: f32,
        gas: f32,
        velocity: f32,
        air_resistance: f32,
        controls: &Controls,
    ) -> u8 {
        let (dt, speed) = Self::frame_of(time_step, velocity);
        let input = self.controls_input(dt, speed, gas, controls);
        self.air_resistance = air_resistance;
        self.previous = None;
        self.returned = 0.0;
        self.turning = Some(Turning {
            frame: self.setup.drivetrain.begin_wheels(&input),
            dt,
        });
        let gear = self
            .last
            .map_or(self.setup.drivetrain.gear(), |o| o.target_gear);
        self.gear_byte(gear)
    }

    /// Whether a wheel frame has begun and not ended.
    pub fn is_turning(&self) -> bool {
        self.turning.is_some()
    }

    /// What drag and rolling resistance change the car's speed by along its length this frame,
    /// m/s, given the game's `velocity` and `time_step`. The game's own air resistance is given
    /// back: the simulation has a drag of its own, fitted to the stock top speed.
    pub fn push(&self, time_step: f32, velocity: f32) -> f64 {
        let (dt, speed) = Self::frame_of(time_step, velocity);
        let drag = self.setup.resistance(speed) / self.setup.mass * dt;
        // Never past rest.
        let drag = drag.clamp(-speed.abs(), speed.abs());
        air_resistance_loss(velocity, self.air_resistance, time_step) * UNITS_TO_MS - drag
    }

    /// End the wheel frame. `driven` is what the tyres did to the driven wheels and `velocity`
    /// the speed the car ended at, game units.
    pub fn finish_wheels(&mut self, driven: Driven, velocity: f32) -> Option<Response> {
        let turning = self.turning.take()?;
        let (_, speed) = Self::frame_of(0.0, velocity);
        let radius = self.setup.wheel_radius;
        let dt = turning.dt;
        // What the road puts against the driven wheels: what they push with, less what goes into
        // gathering speed, and what the brakes hold back.
        let gathering = match self.ended {
            Some(before) if dt > 0.0 => (speed - before) / dt,
            _ => 0.0,
        };
        let road_load = (driven.force - self.setup.mass * gathering) * radius + driven.brake_torque;
        self.ended = Some(speed);
        self.speed = speed;
        self.rims = driven.rims;
        let output = self.setup.drivetrain.end_wheels(turning.frame, road_load);
        self.last = Some(output);
        self.watch(&output, dt);
        let gear_byte = self.gear_byte(output.target_gear);
        let log = self.log_lines(&output, gear_byte);
        Some(Response {
            returned: 0.0,
            gear_byte,
            defeat_coast_brake: false,
            log,
        })
    }

    /// One call of `CalculateDriveAcceleration`.
    ///
    /// `time_step` is the game's frame time (1.0 is 1/50 s), `gas` the gas pedal (negative to
    /// reverse), `velocity` the forward speed in game units, `wheels_on_ground` the number of
    /// driven wheels in contact with the road and `air_resistance` the vehicle's own
    /// (`CPhysical::m_fAirResistance`), whose slowing the thrust makes up for.
    pub fn drive(
        &mut self,
        time_step: f32,
        gas: f32,
        velocity: f32,
        wheels_on_ground: u8,
        air_resistance: f32,
        controls: &Controls,
    ) -> Response {
        let (dt, speed) = Self::frame_of(time_step, velocity);
        let radius = self.setup.wheel_radius;
        let input = self.controls_input(dt, speed, gas, controls);
        self.turning = None;
        self.ended = None;

        // What the game did with the last frame's thrust, for the log.
        let velocity_units = f64::from(velocity);
        if let Some((before, pushed)) = self.previous
            && time_step > 0.0
            && velocity_units.is_finite()
        {
            let seen = (velocity_units - before - pushed) * UNITS_TO_MS * UNITS_TO_MS
                / f64::from(time_step);
            let blend = dt / (RESIDUAL_FILTER_TIME + dt);
            self.residual += blend * (seen - self.residual);
        }
        let output = self.setup.drivetrain.step(dt, &input);
        self.last = Some(output);

        // Wheel torque to the net force on the vehicle to the velocity change of this frame, in
        // the game's units. The game applies the thrust once for each driven wheel in contact
        // with the road (once for a bike), so the share of one wheel is returned.
        let force = output.wheel_torque / radius - self.setup.resistance(speed);
        let delta_v = force / self.setup.mass * dt / UNITS_TO_MS;
        let wheels = match self.setup.class {
            VehicleClass::Bike => 1.0,
            VehicleClass::Car => f64::from(wheels_on_ground.max(1)),
        };
        // The game slows the vehicle by its own air resistance after this thrust. The simulation
        // has its own drag, fitted to the stock top speed, so the game's is given back.
        self.air_resistance = air_resistance;
        let given_back = air_resistance_loss(velocity, air_resistance, time_step);
        let delta_v = delta_v + given_back;
        let returned = if delta_v.is_finite() {
            (delta_v / wheels).clamp(-MAX_RETURNED, MAX_RETURNED)
        } else {
            0.0
        };
        self.returned = returned;
        let wheels_pushing = if self.setup.class == VehicleClass::Bike {
            1.0
        } else {
            wheels
        };
        // What the log compares the game's next speed against is the thrust the simulation wanted,
        // so the share that only makes up for the game's own air resistance is left out: the
        // residual is then about zero when the give-back matches what the game takes.
        self.previous = Some((velocity_units, returned * wheels_pushing - given_back));

        self.watch(&output, dt);
        let gear_byte = self.gear_byte(output.target_gear);
        let log = self.log_lines(&output, gear_byte);
        Response {
            returned: returned as f32,
            gear_byte,
            defeat_coast_brake: speed.abs() > MOVING || returned != 0.0,
            log,
        }
    }

    fn watch(&mut self, output: &Output, dt: f64) {
        if let Some((_, left)) = &mut self.notice {
            *left -= dt;
        }
        if self.notice.as_ref().is_some_and(|(_, left)| *left <= 0.0) {
            self.notice = None;
        }
        if output.shift == ShiftOutcome::Rejected {
            let text = self
                .setup
                .gearbox
                .refusal(self.setup.pattern, self.pedals.clutch());
            self.notice = Some((text.to_owned(), NOTICE_SECONDS));
        }
        if self.was_running && !output.engine_running {
            self.notice = Some(("Engine stalled".to_owned(), NOTICE_SECONDS * 2.0));
        }
        if !self.was_running && output.engine_running {
            self.notice = None;
        }
        self.was_running = output.engine_running;
    }

    /// A log line every few frames and whenever the gear changes.
    fn log_lines(&mut self, output: &Output, gear_byte: u8) -> Vec<String> {
        self.frames = self.frames.wrapping_add(1);
        let changed = self.logged_gear != Some(gear_byte);
        self.logged_gear = Some(gear_byte);
        if !changed && !self.frames.is_multiple_of(LOG_EVERY_FRAMES) {
            return Vec::new();
        }
        vec![format!(
            "flywheel rpm={:.0} gear={:?} clutch={:.2} throttle={:.2} speed_kmh={:.1} \
             wheel_torque={:.0} returned={:.5} locked={} running={} gas={:.2} assist={:.2} \
             game_decel={:.1} air={:.5} boost={:.2} turbo_rpm={:.0} limiter={} slip={:.0} \
             rims_kmh={:.0}..{:.0}",
            output.engine_rpm(),
            output.target_gear,
            self.pedals.clutch(),
            self.pedals.throttle(),
            self.speed * 3.6,
            output.wheel_torque,
            self.returned,
            output.clutch_locked,
            output.engine_running,
            self.gas,
            self.pedals.assist(),
            self.residual,
            self.air_resistance,
            output.boost,
            output.turbo_rpm,
            output.limiter_active,
            output.slip_speed * 9.549,
            self.rims.1 * 3.6,
            self.rims.0 * 3.6,
        )]
    }

    /// What the driver should know right now.
    fn message(&self, output: &Output) -> Option<String> {
        if !output.engine_running {
            Some("STALLED: hold F8 to start".to_owned())
        } else if self.pedals.assisting() {
            Some("Stall assist: clutch held. Rev the engine to drive on".to_owned())
        } else {
            self.notice.as_ref().map(|(text, _)| text.clone())
        }
    }

    /// What the camera motion feels of the drivetrain. `None` before the first frame.
    pub fn cues(&self) -> Option<Cues> {
        let output = self.last.as_ref()?;
        Some(Cues {
            gear: output.target_gear,
            engine_running: output.engine_running,
            limiter: output.limiter_active,
        })
    }

    /// What the HUD shows. `None` before the first frame.
    pub fn dashboard(&self) -> Option<Dashboard> {
        let output = self.last.as_ref()?;
        let model = self.setup.gearbox;
        Some(Dashboard {
            rpm: if output.engine_running {
                output.engine_rpm()
            } else {
                0.0
            },
            redline_rpm: self.setup.redline_rpm,
            gear: model.gear_label(
                output.target_gear,
                output.range_limit,
                self.setup.forward_gears,
            ),
            speed: self.speed * 3.6,
            throttle: self.pedals.throttle(),
            clutch: model.has_clutch_pedal().then(|| self.pedals.clutch()),
            limiter: output.limiter_active,
            boost: self.setup.boost_bar.map(|full_bar| Boost {
                bar: output.boost * full_bar,
                full_bar,
            }),
            gearbox: model.id().replace('_', " ").to_uppercase(),
            message: self.message(output),
        })
    }

    /// Text for the overlay.
    pub fn overlay(&self) -> Vec<String> {
        let model = self.setup.gearbox;
        let mut lines = vec![format!(
            "FLYWHEEL  {}",
            model.id().replace('_', " ").to_uppercase()
        )];
        let Some(output) = &self.last else {
            return lines;
        };
        let gear = model.gear_label(
            output.target_gear,
            output.range_limit,
            self.setup.forward_gears,
        );
        let rpm = if output.engine_running {
            format!("{:.0}", output.engine_rpm())
        } else {
            "off".to_owned()
        };
        lines.push(if model.has_clutch_pedal() {
            format!(
                "{rpm} / {:.0} rpm   gear {gear}   clutch {:.0}%   throttle {:.0}%",
                self.setup.redline_rpm,
                self.pedals.clutch() * 100.0,
                self.pedals.throttle() * 100.0,
            )
        } else {
            format!(
                "{rpm} / {:.0} rpm   gear {gear}   throttle {:.0}%",
                self.setup.redline_rpm,
                self.pedals.throttle() * 100.0,
            )
        });
        lines.push(format!(
            "{:.0} km/h   wheel torque {:.0} Nm{}",
            self.speed * 3.6,
            output.wheel_torque,
            if output.limiter_active {
                "   LIMITER"
            } else {
                ""
            },
        ));
        lines.extend(self.message(output));
        lines
    }

    /// The gear and rpm for tests and diagnostics.
    #[cfg(test)]
    fn output(&self) -> Output {
        self.last.expect("driven at least once")
    }
}

/// The drivetrain, stepped with the tyres. The physics' wheels are front left, rear left, front
/// right, rear right; the drivetrain's are front then rear, each left then right.
impl WheelDrive for Session {
    fn torques(&mut self, h: f64, wheels: &[Spinner; 4]) -> [f64; 4] {
        let Some(turning) = &mut self.turning else {
            return [0.0; 4];
        };
        let rotor = |i: usize| Rotor {
            speed: wheels[i].speed,
            inertia: wheels[i].inertia,
            torque: wheels[i].torque,
        };
        let [front, rear] = self.setup.drivetrain.turn_wheels(
            &mut turning.frame,
            h,
            &[[rotor(0), rotor(2)], [rotor(1), rotor(3)]],
        );
        [front[0], rear[0], front[1], rear[1]]
    }
}

/// The velocity (game units, signed like `velocity`) the game takes off a vehicle in one frame
/// with its air resistance: `CPhysical::ApplyAirResistance` multiplies the speed by
/// `(1 - |speed| * air_resistance) ^ time_step`.
fn air_resistance_loss(velocity: f32, air_resistance: f32, time_step: f32) -> f64 {
    if !(air_resistance > 0.0 && air_resistance <= MAX_AIR_RESISTANCE)
        || !velocity.is_finite()
        || !(time_step > 0.0 && time_step.is_finite())
    {
        return 0.0;
    }
    let speed = f64::from(velocity.abs());
    let factor = (1.0 - speed * f64::from(air_resistance)).clamp(0.0, 1.0);
    f64::from(velocity.signum()) * speed * (1.0 - factor.powf(f64::from(time_step)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derive::fixtures::*;
    use flywheel_chassis::{Axes, Body, Inertia, Tyre, Vec3, Wheel, WheelState, step_tyres};

    /// 60 frames per second, in the game's time step units.
    const STEP: f32 = 50.0 / 60.0;
    const DT: f64 = 1.0 / 60.0;

    /// A car in the game's terms: velocity in game units, advanced by what the session returns
    /// the way the game does (thrust once per driven wheel).
    struct World {
        session: Session,
        /// Game units per frame.
        velocity: f32,
        wheels: u8,
        gas: f32,
        controls: Controls,
        last: Response,
        /// Extra slowing the game adds that the simulation did not ask for, m/s2.
        extra_decel: f32,
        /// The vehicle's air resistance, which the game applies every frame.
        air_resistance: f32,
        /// Whether the plugin is told the air resistance (it always is, in the game).
        told_air_resistance: bool,
    }

    impl World {
        fn new(info: &VehicleInfo, kind: VehicleClass, kmh: f64) -> Self {
            Self::with_gearbox(info, kind, kmh, GearboxType::MANUAL)
        }

        fn automatic(info: &VehicleInfo, kind: VehicleClass, kmh: f64) -> Self {
            Self::with_gearbox(info, kind, kmh, GearboxType::HYDRAULIC_AUTOMATIC)
        }

        fn with_gearbox(
            info: &VehicleInfo,
            kind: VehicleClass,
            kmh: f64,
            gearbox: GearboxType,
        ) -> Self {
            let session = Session::new(info, kind, kmh / 3.6, gearbox).unwrap();
            Self {
                session,
                velocity: (kmh / 3.6 / UNITS_TO_MS) as f32,
                wheels: if kind == VehicleClass::Bike { 1 } else { 2 },
                gas: 0.0,
                controls: Controls::default(),
                last: Response {
                    returned: 0.0,
                    gear_byte: 1,
                    defeat_coast_brake: false,
                    log: Vec::new(),
                },
                extra_decel: 0.0,
                air_resistance: 0.0,
                told_air_resistance: true,
            }
        }

        fn frame(&mut self) {
            let response = self.session.drive(
                STEP,
                self.gas,
                self.velocity,
                self.wheels,
                if self.told_air_resistance {
                    self.air_resistance
                } else {
                    0.0
                },
                &self.controls,
            );
            self.velocity += response.returned * f32::from(self.wheels);
            // What `CPhysical::ApplyAirResistance` does to a vehicle.
            let factor = (1.0 - self.velocity.abs() * self.air_resistance).max(0.0);
            self.velocity *= factor.powf(STEP);
            if self.velocity > 0.0 {
                let slowing = self.extra_decel * STEP / (UNITS_TO_MS * UNITS_TO_MS) as f32;
                self.velocity = (self.velocity - slowing).max(0.0);
            }
            self.controls.shift = ShiftRequest::None;
            self.last = response;
        }

        fn run(&mut self, seconds: f64) {
            for _ in 0..(seconds / DT).round() as usize {
                self.frame();
            }
        }

        fn kmh(&self) -> f64 {
            f64::from(self.velocity) * UNITS_TO_MS * 3.6
        }

        fn rpm(&self) -> f64 {
            self.session.output().engine_rpm()
        }

        /// Clutch in, request, wait for the shift, clutch out slowly.
        fn select(&mut self, gear: Gear) {
            self.controls.clutch = true;
            self.run(0.3);
            if self.session.setup.class == VehicleClass::Bike {
                // Sequential: up from neutral, once per gear.
                let ups = match gear {
                    Gear::Forward(n) => n,
                    _ => 0,
                };
                for _ in 0..ups {
                    self.controls.shift = ShiftRequest::Up;
                    self.frame();
                    self.run(0.3);
                }
            } else {
                self.controls.shift = ShiftRequest::Gear(gear);
                self.frame();
                self.run(0.3);
            }
            self.controls.clutch = false;
        }

        /// Full throttle, upshifting at `shift_rpm`, until `seconds` have passed or `kmh` is
        /// reached; returns the time it took.
        fn accelerate_to(&mut self, kmh: f64, shift_rpm: f64, seconds: f64) -> f64 {
            self.gas = 1.0;
            let mut time = 0.0;
            // The engine is still dragged down through the clutch for a while after a shift.
            let mut since_shift = 10.0;
            while time < seconds && self.kmh() < kmh {
                since_shift += DT;
                if self.rpm() > shift_rpm
                    && since_shift > 1.0
                    && let Gear::Forward(g) = self.session.output().target_gear
                    && g < self.session.setup.forward_gears
                {
                    self.controls.clutch = true;
                    self.run(0.12);
                    self.controls.shift = ShiftRequest::Up;
                    self.frame();
                    self.run(0.25);
                    self.controls.clutch = false;
                    time += 0.12 + 0.25 + DT;
                    since_shift = 0.0;
                }
                self.frame();
                time += DT;
            }
            time
        }
    }

    /// A car whose wheels the physics turns, on a flat road: a body carried by the tyres alone,
    /// its loads fixed at what it rests on.
    struct Road {
        session: Session,
        body: Body,
        wheels: [Wheel; 4],
        gas: f32,
        brake: f64,
        controls: Controls,
        states: [WheelState; 4],
        gear_byte: u8,
        /// The tyres' friction coefficient.
        grip: f64,
        /// What a slope pulls the car back with, m/s².
        slope: f64,
        /// The rear brakes are let go.
        burnout: bool,
    }

    impl Road {
        fn new(info: &VehicleInfo, gearbox: GearboxType) -> Self {
            let session = Session::new(info, VehicleClass::Car, 0.0, gearbox).unwrap();
            let radius = session.wheel_radius();
            let mass = f64::from(info.mass);
            Self {
                body: Body {
                    mass,
                    inertia: Inertia {
                        pitch: 2.0 * mass,
                        roll: 0.5 * mass,
                        yaw: 2.0 * mass,
                    },
                    axes: Axes {
                        right: Vec3::new(1.0, 0.0, 0.0),
                        forward: Vec3::new(0.0, 1.0, 0.0),
                        up: Vec3::UP,
                    },
                    velocity: Vec3::ZERO,
                    angular_velocity: Vec3::ZERO,
                },
                wheels: [Wheel {
                    speed: 0.0,
                    radius,
                    inertia: 1.2,
                    brake: 0.0,
                    locked: false,
                }; 4],
                session,
                gas: 0.0,
                brake: 0.0,
                controls: Controls::default(),
                states: [WheelState::Rolling; 4],
                gear_byte: 1,
                grip: 0.9,
                slope: 0.0,
                burnout: false,
            }
        }

        fn velocity(&self) -> f32 {
            (self.body.velocity.y / UNITS_TO_MS) as f32
        }

        fn kmh(&self) -> f64 {
            self.body.velocity.y * 3.6
        }

        fn rear_rim_kmh(&self) -> f64 {
            self.wheels[1].speed * self.wheels[1].radius * 3.6
        }

        fn frame(&mut self) {
            let velocity = self.velocity();
            self.session
                .begin_wheels(STEP, self.gas, velocity, 0.0, &self.controls);
            self.body.velocity.y += self.session.push(STEP, velocity) - self.slope * DT;
            let load = self.body.mass * 20.0 / 4.0;
            let tyres: [Option<Tyre>; 4] = std::array::from_fn(|i| {
                Some(Tyre {
                    arm: Vec3::new(
                        if i < 2 { -0.75 } else { 0.75 },
                        if i % 2 == 0 { 1.35 } else { -1.35 },
                        0.0,
                    ),
                    forward: Vec3::new(0.0, 1.0, 0.0),
                    left: Vec3::new(-1.0, 0.0, 0.0),
                    ground_velocity: Vec3::ZERO,
                    load,
                    static_load: load,
                    grip: self.grip,
                    sliding: 0.75,
                })
            });
            for (i, wheel) in self.wheels.iter_mut().enumerate() {
                let rear = i % 2 == 1;
                wheel.brake = if self.burnout && rear {
                    0.0
                } else {
                    self.brake
                };
            }
            let stepped = step_tyres(
                &mut self.body,
                &tyres,
                &mut self.wheels,
                &mut self.session,
                DT,
            )
            .unwrap();
            self.states = stepped.states;
            let driven = Driven {
                force: stepped.forward_force[1] + stepped.forward_force[3],
                brake_torque: stepped.brake_torque[1] + stepped.brake_torque[3],
                rims: (0.0, 0.0),
            };
            let velocity = self.velocity();
            let response = self.session.finish_wheels(driven, velocity).unwrap();
            self.gear_byte = response.gear_byte;
            self.controls.shift = ShiftRequest::None;
        }

        fn run(&mut self, seconds: f64) {
            for _ in 0..(seconds / DT).round() as usize {
                self.frame();
            }
        }

        /// Full throttle until `kmh`; the time it took, or `limit`.
        fn time_to(&mut self, kmh: f64, limit: f64) -> f64 {
            self.gas = 1.0;
            let mut time = 0.0;
            while time < limit && self.kmh() < kmh {
                self.frame();
                time += DT;
            }
            time
        }
    }

    #[test]
    fn with_turning_wheels_an_automatic_pulls_away_shifts_and_reaches_its_top_speed() {
        let info = broadway();
        let stock_top = f64::from(info.max_velocity) * UNITS_TO_MS * 3.6;
        let mut road = Road::new(&info, GearboxType::HYDRAULIC_AUTOMATIC);
        // Sticky enough not to spin: the same car pushed by thrust alone then takes about as
        // long.
        road.grip = 2.5;
        road.run(1.0);
        let launch = road.time_to(100.0, 30.0);
        let mut thrust = World::automatic(&info, VehicleClass::Car, 0.0);
        thrust.run(1.0);
        let thrust_launch = thrust.accelerate_to(100.0, f64::INFINITY, 30.0);
        assert!(
            (launch / thrust_launch - 1.0).abs() < 0.2,
            "0 to 100 km/h took {launch} s, {thrust_launch} s by thrust"
        );
        road.run(60.0);
        let top = road.kmh();
        assert!(
            (0.9 * stock_top..1.01 * stock_top).contains(&top),
            "top speed {top} km/h against the stock {stock_top}"
        );
        assert_eq!(road.gear_byte, 4);
        // Cruising, the wheels turn with the road.
        assert!((road.rear_rim_kmh() - top).abs() < 0.03 * top);
    }

    #[test]
    fn lifting_off_and_braking_slow_the_car_and_it_holds_still() {
        let mut road = Road::new(&broadway(), GearboxType::HYDRAULIC_AUTOMATIC);
        road.time_to(80.0, 30.0);
        road.gas = 0.0;
        road.run(2.0);
        let coasting = road.kmh();
        assert!((60.0..78.0).contains(&coasting), "{coasting}");
        road.brake = 2000.0;
        road.run(4.0);
        assert!(road.kmh().abs() < 0.5, "{}", road.kmh());
        road.run(5.0);
        assert!(road.kmh().abs() < 0.5, "{}", road.kmh());
        assert!(road.session.output().engine_running);
    }

    #[test]
    fn dumping_the_clutch_at_high_revs_spins_the_driven_wheels() {
        let mut road = Road::new(&broadway(), GearboxType::MANUAL);
        road.controls.clutch = true;
        road.run(0.3);
        road.controls.shift = ShiftRequest::Gear(Gear::Forward(1));
        road.frame();
        road.gas = 1.0;
        road.brake = 0.0;
        road.run(1.0);
        road.controls.clutch = false;
        let mut spun = false;
        let mut fastest: f64 = 0.0;
        for _ in 0..90 {
            road.frame();
            spun |= road.states[1] == WheelState::Spinning;
            fastest = fastest.max(road.rear_rim_kmh() - road.kmh());
        }
        assert!(spun, "slip {fastest} km/h at {}", road.kmh());
        assert_eq!(road.states[0], WheelState::Rolling);
    }

    #[test]
    fn braking_to_a_stop_in_gear_stops_the_car_and_the_wheels_and_holds_them() {
        let mut road = Road::new(&broadway(), GearboxType::MANUAL);
        road.controls.clutch = true;
        road.run(0.3);
        road.controls.shift = ShiftRequest::Gear(Gear::Forward(1));
        road.frame();
        road.gas = 0.5;
        road.run(0.5);
        road.controls.clutch = false;
        road.run(3.0);
        assert!(road.kmh() > 10.0, "{}", road.kmh());
        road.gas = 0.0;
        road.brake = 3000.0;
        road.run(5.0);
        assert!(road.kmh().abs() < 0.5, "{}", road.kmh());
        assert!(
            road.wheels[1].speed.abs() < 0.01,
            "{}",
            road.wheels[1].speed
        );
        // The stall assist takes the clutch, as it does without the physics.
        assert!(road.session.output().engine_running);
    }

    #[test]
    fn a_stalled_engine_in_gear_holds_the_wheels_on_a_slope_and_neutral_does_not() {
        // Facing up it and down it, in first and in reverse. A positive slope pulls the car
        // backwards. Compression is good for 2 m/s² either way; against the gear, an engine
        // that cannot turn backwards holds what the tyres can; with it, a steep slope turns
        // the engine over.
        let first = Gear::Forward(1);
        let cases = [
            (first, 2.0, true),
            (first, -2.0, true),
            (first, 6.0, true),
            (first, -9.0, false),
            (Gear::Reverse, 2.0, true),
            (Gear::Reverse, -2.0, true),
            (Gear::Reverse, -6.0, true),
            (Gear::Reverse, 9.0, false),
        ];
        for (gear, slope, holds) in cases {
            let mut road = Road::new(&broadway(), GearboxType::MANUAL);
            road.controls.clutch = true;
            road.run(0.3);
            road.controls.shift = ShiftRequest::Gear(gear);
            road.frame();
            // Let in with the brake on, so that nothing moves for the stall assist to save.
            road.brake = 3000.0;
            road.controls.clutch = false;
            road.run(2.0);
            assert!(!road.session.output().engine_running);
            road.brake = 0.0;
            road.slope = slope;
            road.run(10.0);
            let case = format!("{gear:?}, slope {slope}: {} km/h", road.kmh());
            if holds {
                assert!(road.kmh().abs() < 0.5, "{case}");
            } else {
                assert!(road.kmh().abs() > 5.0, "{case}");
            }

            road.controls.clutch = true;
            road.run(2.0);
            assert!(road.kmh() * slope < -5.0, "{case}");
        }
    }

    #[test]
    fn standing_on_the_brake_and_the_gas_burns_out_and_letting_go_drives_off() {
        let mut road = Road::new(&broadway(), GearboxType::HYDRAULIC_AUTOMATIC);
        road.run(1.0);
        road.gas = 1.0;
        road.brake = 3000.0;
        road.burnout = true;
        road.run(3.0);
        assert!(road.kmh().abs() < 10.0, "{} km/h", road.kmh());
        assert!(road.rear_rim_kmh() > 30.0, "{}", road.rear_rim_kmh());
        assert_eq!(road.states[1], WheelState::Spinning);
        road.brake = 0.0;
        road.burnout = false;
        road.run(3.0);
        assert!(road.kmh() > 40.0, "{}", road.kmh());
    }

    #[test]
    fn with_turning_wheels_the_reverse_key_still_backs_up() {
        let mut road = Road::new(&broadway(), GearboxType::HYDRAULIC_AUTOMATIC);
        road.run(1.0);
        road.gas = -1.0;
        road.run(3.0);
        assert!(road.kmh() < -10.0, "{} km/h", road.kmh());
        assert!(road.rear_rim_kmh() < -10.0, "{}", road.rear_rim_kmh());
        assert_eq!(road.gear_byte, 0);
    }

    #[test]
    fn on_road_tyres_first_gear_spins_the_rear_wheels_and_takes_longer() {
        let launch = |grip| {
            let mut road = Road::new(&broadway(), GearboxType::HYDRAULIC_AUTOMATIC);
            road.grip = grip;
            road.run(1.0);
            let mut spun = false;
            road.gas = 1.0;
            for _ in 0..90 {
                road.frame();
                spun |= road.states[1] == WheelState::Spinning;
            }
            (road.kmh(), spun)
        };
        let (gripping, spun) = launch(2.5);
        assert!(!spun);
        let (spinning, spun) = launch(0.6);
        assert!(spun && spinning < 0.8 * gripping, "{spinning} {gripping}");
    }

    #[test]
    fn the_sound_hears_the_throttle_the_box_takes_off_an_upshift() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.gas = 1.0;
        world.run(1.0);
        let mut least: f64 = 1.0;
        for _ in 0..(10.0 / DT) as usize {
            world.frame();
            least = least.min(world.session.voice().unwrap().load);
        }
        assert!(world.session.output().target_gear != Gear::Forward(1));
        assert!(least < 0.5, "{least}");
    }

    #[test]
    fn a_car_pulls_away_shifts_through_the_gears_and_reaches_its_stock_top_speed() {
        let info = broadway();
        let stock_top = f64::from(info.max_velocity) * UNITS_TO_MS * 3.6;
        let mut world = World::new(&info, VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        let launch = world.accelerate_to(100.0, 6000.0, 20.0);
        assert!(
            (3.0..11.0).contains(&launch),
            "0 to 100 km/h took {launch} s"
        );
        assert_eq!(world.session.output().target_gear, Gear::Forward(3));

        world.accelerate_to(500.0, 6200.0, 60.0);
        let top = world.kmh();
        assert!(
            (0.9 * stock_top..1.01 * stock_top).contains(&top),
            "top speed {top} km/h against the stock {stock_top}"
        );
        assert_eq!(world.session.output().target_gear, Gear::Forward(4));
        assert_eq!(world.last.gear_byte, 4);
    }

    #[test]
    fn a_bike_reaches_its_stock_top_speed_too() {
        let info = hpv1000();
        let stock_top = f64::from(info.max_velocity) * UNITS_TO_MS * 3.6;
        let mut world = World::new(&info, VehicleClass::Bike, 0.0);
        world.select(Gear::Forward(1));
        world.accelerate_to(500.0, 10_000.0, 90.0);
        let top = world.kmh();
        assert!(
            (0.9 * stock_top..1.01 * stock_top).contains(&top),
            "top speed {top} km/h against the stock {stock_top}"
        );
    }

    #[test]
    fn first_gear_pulls_about_as_hard_as_the_stock_game() {
        // Stock: 1000 * engine acceleration * (1 + 3) m/s2 per driven wheel, so about 12.8 for
        // the Broadway's two driven wheels. The simulation also has to spin up the engine, which
        // in first gear weighs like extra mass, so it launches a little softer.
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.gas = 1.0;
        world.run(1.0);
        let v1 = f64::from(world.velocity) * UNITS_TO_MS;
        world.run(1.0);
        let v2 = f64::from(world.velocity) * UNITS_TO_MS;
        let accel = v2 - v1;
        assert!((6.0..16.0).contains(&accel), "{accel} m/s2");
    }

    #[test]
    fn the_games_air_resistance_is_given_back_so_the_car_goes_as_simulated() {
        let info = broadway();
        let speed_after = |air_resistance: f32, told: bool| {
            let mut world = World::automatic(&info, VehicleClass::Car, 0.0);
            world.air_resistance = air_resistance;
            world.told_air_resistance = told;
            world.gas = 1.0;
            world.run(14.0);
            world.kmh()
        };
        let simulated = speed_after(0.0, true);
        let compensated = speed_after(0.0014, true);
        let ignored = speed_after(0.0014, false);
        assert!(simulated > 60.0, "{simulated}");
        // Told about it, the plugin makes the game's drag disappear (to a fraction of a km/h)...
        assert!(
            (compensated - simulated).abs() < 1.5,
            "{simulated} {compensated}"
        );
        // ...and not told, the car is much slower than the simulation says it should be.
        assert!(ignored < simulated - 6.0, "{simulated} {ignored}");
    }

    #[test]
    fn an_air_resistance_that_cannot_be_right_is_not_given_back() {
        for bad in [-0.002, 0.0, 0.05, 1.0, f32::NAN, f32::INFINITY] {
            assert_eq!(air_resistance_loss(0.5, bad, 0.83), 0.0, "{bad}");
        }
        assert_eq!(air_resistance_loss(f32::NAN, 0.002, 0.83), 0.0);
        assert_eq!(air_resistance_loss(0.5, 0.002, 0.0), 0.0);
        // A moving vehicle loses speed in the direction it moves, and a standing one nothing.
        let ahead = air_resistance_loss(0.5, 0.002, 1.0);
        assert!((ahead - 0.5 * 0.5 * 0.002).abs() < 1e-9, "{ahead}");
        assert_eq!(air_resistance_loss(-0.5, 0.002, 1.0), -ahead);
        assert_eq!(air_resistance_loss(0.0, 0.002, 1.0), 0.0);
    }

    #[test]
    fn the_returned_thrust_is_shared_between_the_driven_wheels_in_contact() {
        let info = broadway();
        let drive = |wheels: u8| {
            let mut session =
                Session::new(&info, VehicleClass::Car, 20.0, GearboxType::MANUAL).unwrap();
            let mut response = None;
            for _ in 0..30 {
                response = Some(session.drive(STEP, 1.0, 0.4, wheels, 0.0, &Controls::default()));
            }
            f64::from(response.unwrap().returned)
        };
        let (two, one) = (drive(2), drive(1));
        assert!((one / two - 2.0).abs() < 1e-3, "{one} against {two}");
        // A car in the air gets no division by zero.
        assert!(drive(0).is_finite());
    }

    #[test]
    fn a_bike_does_not_divide_its_thrust() {
        let info = hpv1000();
        let drive = |wheels: u8| {
            let mut session =
                Session::new(&info, VehicleClass::Bike, 20.0, GearboxType::MANUAL).unwrap();
            let mut response = None;
            for _ in 0..30 {
                response = Some(session.drive(STEP, 1.0, 0.4, wheels, 0.0, &Controls::default()));
            }
            f64::from(response.unwrap().returned)
        };
        assert_eq!(drive(1), drive(2));
    }

    #[test]
    fn releasing_the_clutch_in_gear_at_a_standstill_stalls_the_engine() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.gas = 0.0;
        world.run(3.0);
        assert!(!world.session.output().engine_running);
        assert!(
            world
                .session
                .overlay()
                .iter()
                .any(|l| l.contains("STALLED"))
        );
        assert!(world.kmh().abs() < 1.0);

        // The starter brings it back, with the clutch in.
        world.controls.clutch = true;
        world.controls.starter = true;
        world.run(2.0);
        world.controls.starter = false;
        world.run(0.5);
        assert!(world.session.output().engine_running);
    }

    #[test]
    fn the_engine_idles_in_neutral_and_the_car_does_not_move() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.run(3.0);
        let rpm = world.rpm();
        assert!((700.0..1100.0).contains(&rpm), "{rpm}");
        assert_eq!(world.velocity, 0.0);
        assert_eq!(world.last.returned, 0.0);
        assert!(!world.last.defeat_coast_brake);
        assert_eq!(world.last.gear_byte, 1);
    }

    #[test]
    fn gear_keys_move_between_reverse_neutral_and_the_gears() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.controls.clutch = true;
        world.run(0.3);
        for (request, byte) in [
            (ShiftRequest::Down, 0),
            (ShiftRequest::Up, 1),
            (ShiftRequest::Up, 1),
            (ShiftRequest::Up, 2),
            (ShiftRequest::Gear(Gear::Neutral), 1),
        ] {
            world.controls.shift = request;
            world.frame();
            world.run(0.4);
            assert_eq!(world.last.gear_byte, byte, "after {request:?}");
        }
    }

    #[test]
    fn a_gear_without_the_clutch_is_refused_and_the_driver_is_told() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.controls.shift = ShiftRequest::Gear(Gear::Forward(1));
        world.frame();
        assert_eq!(world.session.output().shift, ShiftOutcome::Rejected);
        assert!(
            world
                .session
                .overlay()
                .iter()
                .any(|l| l.contains("hold the clutch"))
        );
        // The notice goes away by itself.
        world.run(3.0);
        assert!(
            !world
                .session
                .overlay()
                .iter()
                .any(|l| l.contains("hold the clutch"))
        );
        assert_eq!(world.session.output().target_gear, Gear::Neutral);
    }

    #[test]
    fn the_dashboard_has_what_the_hud_shows() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 72.0);
        assert_eq!(world.session.dashboard(), None);
        world.frame();
        let dashboard = world.session.dashboard().unwrap();
        assert_eq!(dashboard.gearbox, "MANUAL");
        assert!((dashboard.speed - 72.0).abs() < 2.0, "{}", dashboard.speed);
        assert!(dashboard.redline_rpm > dashboard.rpm && dashboard.rpm > 0.0);
        assert!(dashboard.clutch.is_some());
        assert_eq!(dashboard.message, None);
        // No turbo on this one.
        assert_eq!(dashboard.boost, None);

        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.frame();
        assert_eq!(world.session.dashboard().unwrap().clutch, None);
    }

    #[test]
    fn reverse_goes_backwards_on_the_reverse_key() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Reverse);
        world.gas = -1.0;
        world.run(4.0);
        assert!(world.kmh() < -10.0, "{} km/h", world.kmh());
        assert_eq!(world.last.gear_byte, 0);
        // With the manual pedals the accelerator itself drives reverse gear.
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Reverse);
        world.gas = 1.0;
        world.run(4.0);
        assert!(world.kmh() < -10.0, "{} km/h", world.kmh());
        // In a forward gear a negative gas (the game's reverse key) does nothing.
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.gas = -1.0;
        world.run(4.0);
        assert!(
            world.kmh() > -1.0 && world.kmh() < 6.0,
            "{} km/h",
            world.kmh()
        );
    }

    #[test]
    fn lifting_off_in_gear_slows_the_car_through_engine_braking_and_drag() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 100.0);
        world.gas = 0.0;
        world.run(0.5);
        assert!(world.last.returned < 0.0);
        assert!(world.last.defeat_coast_brake);
        let start = world.kmh();
        world.run(2.0);
        let drop = start - world.kmh();
        // Roughly 0.2 g, not stock's constant 7 m/s2 (25 km/h per second).
        assert!((4.0..30.0).contains(&drop), "lost {drop} km/h in 2 s");
    }

    #[test]
    fn with_the_clutch_in_the_car_coasts_on_drag_alone() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 100.0);
        world.controls.clutch = true;
        world.run(1.0);
        let start = world.kmh();
        world.run(2.0);
        let drop = start - world.kmh();
        assert!((1.0..15.0).contains(&drop), "lost {drop} km/h in 2 s");
        assert!(world.session.output().engine_running);
    }

    #[test]
    fn the_stock_coast_brake_is_only_left_on_when_stopped() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.run(1.0);
        assert!(!world.last.defeat_coast_brake);
        let mut world = World::new(&broadway(), VehicleClass::Car, 40.0);
        world.run(0.2);
        assert!(world.last.defeat_coast_brake);
    }

    #[test]
    fn frame_rate_does_not_change_the_car() {
        let info = broadway();
        let speed_after = |fps: f64| {
            let mut session =
                Session::new(&info, VehicleClass::Car, 0.0, GearboxType::MANUAL).unwrap();
            let mut velocity = 0.0f32;
            let step = (50.0 / fps) as f32;
            let controls = |clutch| Controls {
                clutch,
                ..Controls::default()
            };
            for _ in 0..(0.3 * fps) as usize {
                session.drive(step, 0.0, velocity, 2, 0.0, &controls(true));
            }
            session.drive(
                step,
                0.0,
                velocity,
                2,
                0.0,
                &Controls {
                    shift: ShiftRequest::Gear(Gear::Forward(1)),
                    ..controls(true)
                },
            );
            for _ in 0..(0.3 * fps) as usize {
                session.drive(step, 0.0, velocity, 2, 0.0, &controls(true));
            }
            for _ in 0..(3.0 * fps) as usize {
                let response = session.drive(step, 1.0, velocity, 2, 0.0, &controls(false));
                velocity += response.returned * 2.0;
            }
            f64::from(velocity) * UNITS_TO_MS * 3.6
        };
        let (a, b) = (speed_after(30.0), speed_after(120.0));
        assert!(
            (a - b).abs() < 0.1 * a.max(b),
            "{a} km/h at 30 fps, {b} at 120"
        );
    }

    #[test]
    fn nonsense_from_the_game_does_not_reach_the_result() {
        let mut session =
            Session::new(&broadway(), VehicleClass::Car, 0.0, GearboxType::MANUAL).unwrap();
        for (step, gas, velocity) in [
            (f32::NAN, 1.0, 0.0),
            (0.0, 1.0, 0.0),
            (-3.0, 1.0, 0.0),
            (0.8, f32::NAN, 0.0),
            (0.8, 1.0, f32::INFINITY),
            (500.0, 1.0, 0.0),
        ] {
            let response = session.drive(step, gas, velocity, 2, 0.0, &Controls::default());
            assert!(response.returned.is_finite(), "{step} {gas} {velocity}");
            assert!(f64::from(response.returned.abs()) <= MAX_RETURNED);
        }
    }

    #[test]
    fn the_overlay_shows_rpm_gear_and_clutch() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 60.0);
        world.controls.clutch = true;
        world.run(0.5);
        let text = world.session.overlay().join("\n");
        assert!(text.contains("FLYWHEEL"));
        assert!(text.contains("gear 2"), "{text}");
        assert!(text.contains("clutch 100%"), "{text}");
        assert!(text.contains("rpm"));
    }

    #[test]
    fn it_logs_on_a_gear_change_and_then_every_few_frames() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        let mut lines = 0;
        for _ in 0..60 {
            world.frame();
            lines += world.last.log.len();
        }
        // The first frame, then 5 more in the next 59.
        assert!((6..=8).contains(&lines), "{lines}");
    }

    #[test]
    fn the_engine_note_follows_the_revs() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        assert!(world.session.sound().is_none());
        world.run(2.0);
        let idle = world.session.sound().unwrap();
        assert!(!idle.silent);
        assert!(
            (0.8..1.0).contains(&f64::from(idle.pitch)),
            "{}",
            idle.pitch
        );

        // Revving in neutral raises the pitch and the volume.
        world.gas = 1.0;
        world.run(1.5);
        let revving = world.session.sound().unwrap();
        assert!(
            revving.pitch > idle.pitch + 0.5,
            "{} then {}",
            idle.pitch,
            revving.pitch
        );
        assert!(revving.volume_offset > idle.volume_offset);

        // It drops as the throttle is released.
        world.gas = 0.0;
        world.run(2.0);
        assert!(world.session.sound().unwrap().pitch < revving.pitch - 0.5);
    }

    #[test]
    fn a_shift_is_audible_as_the_pitch_dropping() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.gas = 1.0;
        world.run(3.0);
        let before = world.session.sound().unwrap().pitch;
        world.controls.clutch = true;
        world.gas = 0.0;
        world.run(0.3);
        world.controls.shift = ShiftRequest::Up;
        world.frame();
        world.run(0.3);
        world.controls.clutch = false;
        world.run(2.0);
        let after = world.session.sound().unwrap().pitch;
        assert!(after < before - 0.3, "{before} then {after}");
    }

    #[test]
    fn on_a_slope_a_stalled_engine_in_gear_holds_the_car_and_nothing_else_does() {
        // 10 % up and down: 2 m/s² backwards or forwards, against nothing but what the session
        // returns.
        for slope in [2.0, -2.0] {
            let gravity = (slope * DT / UNITS_TO_MS) as f32;
            let metres_after = |world: &mut World, gravity: f32, seconds: f64| {
                let mut moved = 0.0;
                for _ in 0..(seconds / DT).round() as usize {
                    world.velocity -= gravity;
                    world.frame();
                    moved += world.kmh() / 3.6 * DT;
                }
                moved
            };

            // Let go of the clutch at a standstill on the flat: the engine stalls and stays in
            // gear.
            let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
            world.select(Gear::Forward(1));
            world.velocity = 0.0;
            metres_after(&mut world, 0.0, 2.0);
            assert!(!world.session.output().engine_running);
            let moved = metres_after(&mut world, gravity, 20.0);
            assert!(moved.abs() < 0.2, "slope {slope}: {moved} m");

            // With the clutch held it is free.
            world.controls.clutch = true;
            let moved = metres_after(&mut world, gravity, 5.0);
            assert!(moved * slope < -20.0, "slope {slope}: {moved} m");
        }
    }

    #[test]
    fn a_stalled_engine_dies_away_to_silence() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.run(0.2);
        assert!(!world.session.sound().unwrap().silent);
        world.run(4.0);
        assert!(!world.session.output().engine_running);
        assert!(world.session.sound().unwrap().silent);
    }

    #[test]
    fn rolling_to_a_stop_in_gear_does_not_stall_the_engine_on_the_way() {
        // The game slows the car by more than the idle governor can hold, as it did in the
        // real game: 2nd gear, throttle released, from 40 km/h.
        let mut world = World::new(&broadway(), VehicleClass::Car, 40.0);
        world.extra_decel = 4.0;
        for _ in 0..(8.0 * 60.0) as usize {
            world.frame();
            let moving = world.kmh() > 1.0;
            let output = world.session.output();
            assert!(
                output.engine_running || !moving,
                "stalled at {:.1} km/h, {:.0} rpm",
                world.kmh(),
                output.engine_rpm()
            );
        }
        assert!(world.kmh() < 1.0);
    }

    #[test]
    fn the_assist_does_not_interfere_with_normal_driving_or_a_standstill() {
        // Cruising, accelerating and shifting never trigger it.
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(1));
        world.accelerate_to(120.0, 6000.0, 30.0);
        assert!(!world.session.pedals.assisting());

        // Dumping the clutch at a standstill still stalls.
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.select(Gear::Forward(2));
        world.run(3.0);
        assert!(!world.session.output().engine_running);
        assert!(!world.session.pedals.assisting());
    }

    #[test]
    fn after_the_assist_the_driver_can_pull_away_again_by_pressing_the_throttle() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 40.0);
        world.extra_decel = 4.0;
        world.run(5.0);
        assert!(world.session.pedals.assisting());
        assert!(world.session.output().engine_running);
        world.gas = 1.0;
        world.run(4.0);
        assert!(!world.session.pedals.assisting());
        assert!(world.kmh() > 20.0, "{} km/h", world.kmh());
    }

    #[test]
    fn a_clutch_pedal_axis_is_used_as_it_is() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.controls.clutch_axis = Some(0.55);
        world.frame();
        assert_eq!(world.session.pedals.clutch(), 0.55);
        world.controls.clutch_axis = Some(0.0);
        world.frame();
        assert_eq!(world.session.pedals.clutch(), 0.0);
        // Pressed and let out in a frame, where a button would take a while.
        world.controls.clutch_axis = Some(1.0);
        world.frame();
        assert_eq!(world.session.pedals.clutch(), 1.0);
        world.controls.clutch_axis = Some(f64::NAN);
        world.controls.clutch = false;
        world.run(1.0);
        assert!(world.session.pedals.clutch() < 0.01);
    }

    #[test]
    fn a_pedal_can_feather_the_clutch_into_a_smooth_start() {
        let mut world = World::new(&broadway(), VehicleClass::Car, 0.0);
        world.controls.clutch_axis = Some(1.0);
        world.run(0.3);
        world.controls.shift = ShiftRequest::Gear(Gear::Forward(1));
        world.frame();
        world.run(0.3);
        world.gas = 0.3;
        // Let the pedal out through the bite, slowly.
        for i in 0..180 {
            world.controls.clutch_axis = Some((0.7 - 0.55 * f64::from(i) / 180.0).max(0.15));
            world.frame();
        }
        world.controls.clutch_axis = Some(0.0);
        world.run(3.0);
        assert!(world.session.output().engine_running);
        assert!(world.kmh() > 5.0, "{} km/h", world.kmh());
    }

    // ---- automatic ----

    fn gear_of(world: &World) -> Gear {
        world.session.output().target_gear
    }

    #[test]
    fn an_automatic_is_in_drive_and_shifts_itself_up_to_the_stock_top_speed() {
        let info = broadway();
        let stock_top = f64::from(info.max_velocity) * UNITS_TO_MS * 3.6;
        let mut world = World::automatic(&info, VehicleClass::Car, 0.0);
        world.run(0.2);
        assert_eq!(gear_of(&world), Gear::Forward(1));
        world.gas = 1.0;
        let mut time = 0.0;
        while world.kmh() < 100.0 && time < 20.0 {
            world.frame();
            time += DT;
        }
        assert!((3.0..12.0).contains(&time), "0 to 100 km/h took {time} s");
        assert!(
            matches!(gear_of(&world), Gear::Forward(g) if g >= 3),
            "{:?}",
            gear_of(&world)
        );
        world.run(60.0);
        assert!(
            (0.85 * stock_top..1.02 * stock_top).contains(&world.kmh()),
            "top speed {} km/h, stock {stock_top}",
            world.kmh()
        );
        assert_eq!(world.last.gear_byte, info.gear_count);
    }

    #[test]
    fn an_automatic_creeps_and_does_not_stall_held_still_by_the_brakes() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        // The brakes hold the car, as a foot would at a light.
        world.extra_decel = 6.0;
        world.run(10.0);
        assert!(world.session.output().engine_running);
        assert!(
            world.rpm() > 0.8 * world.session.setup.idle_rpm,
            "{} rpm",
            world.rpm()
        );
        // Let go of the brake: it creeps away without the throttle.
        world.extra_decel = 0.0;
        world.run(4.0);
        assert!(
            world.kmh() > 1.0 && world.kmh() < 12.0,
            "{} km/h",
            world.kmh()
        );
    }

    #[test]
    fn an_automatic_slowing_to_a_stop_downshifts_and_never_stalls() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 80.0);
        world.run(0.5);
        world.gas = 0.0;
        world.extra_decel = 3.0;
        for _ in 0..(40.0 / DT) as usize {
            world.frame();
            assert!(
                world.session.output().engine_running,
                "stalled at {} km/h",
                world.kmh()
            );
        }
        assert!(world.kmh() < 1.0);
        assert_eq!(gear_of(&world), Gear::Forward(1));
    }

    #[test]
    fn an_automatic_goes_into_reverse_on_the_reverse_key_and_back_to_drive_on_the_accelerator() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.run(0.5);
        // The reverse key at a standstill is a negative gas in the stock game.
        world.gas = -1.0;
        world.run(4.0);
        assert_eq!(gear_of(&world), Gear::Reverse);
        assert!(world.kmh() < -3.0, "{} km/h", world.kmh());
        // The brake brings it to a stop (the game turns the accelerator into the brake while
        // rolling back), and then the accelerator is a positive gas again.
        world.velocity = 0.0;
        world.gas = 1.0;
        world.run(3.0);
        assert!(matches!(gear_of(&world), Gear::Forward(_)));
        assert!(world.kmh() > 3.0, "{} km/h", world.kmh());
    }

    /// The lever's position as the overlay shows it.
    fn lever(world: &World) -> String {
        let output = world.session.output();
        world.session.setup.gearbox.gear_label(
            output.target_gear,
            output.range_limit,
            world.session.setup.forward_gears,
        )
    }

    fn press(world: &mut World, request: ShiftRequest) {
        world.controls.shift = request;
        world.frame();
        world.run(0.5);
    }

    #[test]
    fn the_lever_goes_through_drive_3_2_1_and_back() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.run(0.5);
        // The Broadway has four gears: drive is the fourth.
        assert!(lever(&world).starts_with('D'), "{}", lever(&world));
        for range in [3, 2, 1] {
            press(&mut world, ShiftRequest::Down);
            assert_eq!(world.session.output().range_limit, Some(range));
            assert!(
                lever(&world).starts_with(&range.to_string()),
                "{}",
                lever(&world)
            );
        }
        // 1 is the last position.
        press(&mut world, ShiftRequest::Down);
        assert_eq!(world.session.output().range_limit, Some(1));
        for range in [2, 3, 4] {
            press(&mut world, ShiftRequest::Up);
            assert_eq!(world.session.output().range_limit, Some(range));
        }
        press(&mut world, ShiftRequest::Up);
        assert_eq!(world.session.output().range_limit, Some(4));
        // Nothing was refused on the way.
        assert!(world.session.notice.is_none());
    }

    #[test]
    fn neutral_and_reverse_are_their_own_keys_and_up_leaves_them_for_drive() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.run(0.5);
        press(&mut world, ShiftRequest::Gear(Gear::Neutral));
        assert_eq!(gear_of(&world), Gear::Neutral);
        // In neutral the throttle revs the engine and nothing reaches the wheels.
        world.gas = 1.0;
        world.run(1.0);
        assert!(world.rpm() > 3000.0, "{} rpm", world.rpm());
        assert_eq!(world.session.output().wheel_torque, 0.0);
        world.gas = 0.0;
        world.velocity = 0.0;
        press(&mut world, ShiftRequest::Down);
        assert_eq!(gear_of(&world), Gear::Reverse);
        world.velocity = 0.0;
        press(&mut world, ShiftRequest::Up);
        assert_eq!(gear_of(&world), Gear::Neutral);
        press(&mut world, ShiftRequest::Up);
        assert!(matches!(gear_of(&world), Gear::Forward(_)));
        assert!(lever(&world).starts_with('D'));
        // A gear key (an H-pattern shifter, bound to gear 2) selects that range.
        press(&mut world, ShiftRequest::Gear(Gear::Forward(2)));
        assert_eq!(world.session.output().range_limit, Some(2));
        assert!(world.session.notice.is_none());
    }

    #[test]
    fn an_automatic_refuses_reverse_at_speed_with_a_clear_message() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 60.0);
        world.run(0.3);
        world.controls.shift = ShiftRequest::Gear(Gear::Reverse);
        world.frame();
        world.run(0.1);
        assert!(matches!(gear_of(&world), Gear::Forward(_)));
        let text = world.session.overlay().join("\n");
        assert!(text.contains("Stop before changing direction"), "{text}");
    }

    #[test]
    fn an_automatic_ignores_the_clutch() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 0.0);
        world.controls.clutch = true;
        world.gas = 1.0;
        world.run(3.0);
        assert!(world.kmh() > 5.0, "{} km/h", world.kmh());
        assert!(!world.session.overlay().join("\n").contains("clutch"));
    }

    #[test]
    fn a_vehicle_joined_while_rolling_is_in_drive_with_the_engine_matching() {
        let world = World::automatic(&broadway(), VehicleClass::Car, 90.0);
        assert!(matches!(world.session.setup.drivetrain.gear(), Gear::Forward(g) if g >= 2));
        let backwards = World::automatic(&broadway(), VehicleClass::Car, -8.0);
        assert_eq!(backwards.session.setup.drivetrain.gear(), Gear::Reverse);
    }

    #[test]
    fn an_automatic_bike_and_a_diesel_work_too() {
        let mut bike = World::automatic(&hpv1000(), VehicleClass::Bike, 0.0);
        bike.run(0.3);
        bike.gas = 1.0;
        bike.run(8.0);
        assert!(bike.kmh() > 100.0, "{} km/h", bike.kmh());
        let mut regina = World::automatic(&regina(), VehicleClass::Car, 0.0);
        regina.run(0.3);
        regina.gas = 1.0;
        regina.run(15.0);
        assert!(regina.kmh() > 80.0, "{} km/h", regina.kmh());
    }

    #[test]
    fn on_a_lift_off_drive_holds_its_gear_until_the_engine_would_fall_to_about_idle() {
        // What hydraulic-era automatics do (their coast-down shifts come near idle speed), and it
        // is why they had a lever with 3, 2 and 1.
        for (info, kind) in [
            (broadway(), VehicleClass::Car),
            (regina(), VehicleClass::Car),
            (hpv1000(), VehicleClass::Bike),
        ] {
            let top = info.gear_count;
            let mut world = World::automatic(&info, kind, 100.0);
            world.run(1.0);
            world.gas = 1.0;
            world.run(20.0);
            assert_eq!(gear_of(&world), Gear::Forward(top));
            world.gas = 0.0;
            let idle = world.session.setup.idle_rpm;
            let redline = world.session.setup.redline_rpm;
            let mut first = None;
            for _ in 0..(90.0 / DT) as usize {
                world.frame();
                if first.is_none() && gear_of(&world) != Gear::Forward(top) {
                    first = Some(world.rpm());
                }
            }
            let rpm = first.expect("it never downshifted");
            assert!(
                (idle..0.25 * redline).contains(&rpm),
                "{kind:?}: first downshift with the engine at {rpm:.0} rpm (idle {idle:.0}, redline {redline:.0})"
            );
            assert!(world.session.output().engine_running);
            assert_eq!(gear_of(&world), Gear::Forward(1));
        }
    }

    #[test]
    fn a_lower_range_gives_engine_braking() {
        let slowed_after = |range_presses: usize| {
            let mut world = World::automatic(&broadway(), VehicleClass::Car, 70.0);
            world.run(1.0);
            world.gas = 0.0;
            for _ in 0..range_presses {
                press(&mut world, ShiftRequest::Down);
            }
            let before = world.kmh();
            world.run(3.0);
            (before - world.kmh(), gear_of(&world))
        };
        let (drive, _) = slowed_after(0);
        let (second, gear) = slowed_after(2);
        assert_eq!(gear, Gear::Forward(2));
        // Over 3 s: about half a metre per second squared more (the engine's friction through an
        // unlocked converter; a lock-up clutch would add to it).
        assert!(
            second > drive + 3.0,
            "range 2 slowed {second:.1} km/h, drive {drive:.1}"
        );
    }

    #[test]
    fn a_lower_range_chosen_too_fast_waits_for_the_speed_and_never_over_revs() {
        let mut world = World::automatic(&broadway(), VehicleClass::Car, 140.0);
        world.run(1.0);
        world.gas = 0.0;
        let redline = world.session.setup.redline_rpm;
        for _ in 0..3 {
            press(&mut world, ShiftRequest::Down);
        }
        assert_eq!(world.session.output().range_limit, Some(1));
        // It is still in a high gear: first would scream.
        assert!(
            matches!(gear_of(&world), Gear::Forward(g) if g >= 3),
            "{:?}",
            gear_of(&world)
        );
        let mut highest = 0.0f64;
        for _ in 0..(40.0 / DT) as usize {
            world.frame();
            highest = highest.max(world.rpm());
        }
        assert!(highest < 1.02 * redline, "reached {highest:.0} rpm");
        assert_eq!(gear_of(&world), Gear::Forward(1));
    }
}
