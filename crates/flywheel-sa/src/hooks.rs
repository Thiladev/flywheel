//! The hooks: `CalculateDriveAcceleration` and `CHud::Draw` (per-frame work and the overlay).
//!
//! For the player's car, while Flywheel is switched on, the drive hook replaces the original
//! function: the [`Session`] decides the thrust and the gear. Every other car, and the player's
//! when Flywheel is off, goes through the original, which is also observed for the log.

use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, MutexGuard, OnceLock, PoisonError},
    time::Instant,
};

use flywheel_camera::Cues;
use flywheel_drivetrain::GearboxType;
use retour::GenericDetour;

use crate::{
    api,
    camera::CameraSettings,
    camera_hook,
    chassis::PhysicsSettings,
    chassis_hook,
    derive::{UNITS_TO_MS, class_for_vehicle_type},
    devices::Devices,
    game::{Transmission, Vehicle},
    game_canvas::GameCanvas,
    hud::{self, HudSettings},
    input::{self, Action, Bindings, DEFAULT_CONFIG, Mapper},
    session::{Controls, GAS_FLOOR, Response, Session, Sound},
    sound,
    sound_settings::SoundSettings,
    stock::{Sample, Tracker, VehicleInfo},
    vehicles::Vehicles,
};

const CALCULATE_DRIVE_ACCELERATION: usize = 0x6D05E0;
const HUD_DRAW: usize = 0x58FAE0;

/// `cTransmission::CalculateDriveAcceleration`, which is `thiscall`: `this` in ECX and the
/// rest on the stack, callee cleans up. That is exactly `fastcall` with an extra
/// do-nothing argument in EDX, and `retour` supports `fastcall` on stable Rust.
///
/// Arguments after `edx`: gas pedal, current gear, gear change count, velocity, two inertia
/// floats, wheels on ground, handling cheat.
type DriveFn = unsafe extern "fastcall" fn(
    *mut Transmission,
    usize,
    *const f32,
    *mut u8,
    *mut f32,
    *mut f32,
    *mut f32,
    *mut f32,
    u8,
    u8,
) -> f32;

/// `static void CHud::Draw()`.
type HudDrawFn = unsafe extern "C" fn();

static DRIVE: OnceLock<GenericDetour<DriveFn>> = OnceLock::new();
static HUD: OnceLock<GenericDetour<HudDrawFn>> = OnceLock::new();
static TRACKER: Mutex<Tracker> = Mutex::new(Tracker::new());
static FLYWHEEL: Mutex<Flywheel> = Mutex::new(Flywheel::new());

fn tracker() -> MutexGuard<'static, Tracker> {
    TRACKER.lock().unwrap_or_else(PoisonError::into_inner)
}

fn flywheel() -> MutexGuard<'static, Flywheel> {
    FLYWHEEL.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The settings file, next to the game's exe.
const CONFIG_FILE: &str = "FlywheelSA.toml";
/// The folder next to the game's exe where the user's engines and vehicles go.
const DATA_FOLDER: &str = "flywheel";

/// The engines and vehicles, loaded the first time a vehicle is taken over.
fn vehicles() -> &'static Vehicles {
    static VEHICLES: std::sync::OnceLock<Vehicles> = std::sync::OnceLock::new();
    VEHICLES.get_or_init(|| {
        let dir = std::env::current_exe()
            .ok()
            .map(|exe| exe.with_file_name(DATA_FOLDER));
        let vehicles = Vehicles::load(dir.as_deref());
        for warning in &vehicles.warnings {
            tracing::warn!("{DATA_FOLDER}: {warning}");
        }
        tracing::info!(
            "{} vehicle models have an entry (built-in data, and the files in the {DATA_FOLDER} folder)",
            vehicles.count()
        );
        vehicles
    })
}

/// The devices and the bindings, set up the first time they are needed.
struct Input {
    devices: Devices,
    mapper: Mapper,
    hud: HudSettings,
    camera: CameraSettings,
    sound: SoundSettings,
    physics: PhysicsSettings,
}

impl Input {
    /// Read `FlywheelSA.toml`, writing the default one if there is none.
    fn load() -> Self {
        let path = std::env::current_exe()
            .ok()
            .map(|exe| exe.with_file_name(CONFIG_FILE));
        let text = match path.as_ref().map(std::fs::read_to_string) {
            Some(Ok(text)) => text,
            Some(Err(error)) if error.kind() == std::io::ErrorKind::NotFound => {
                if let Some(path) = &path {
                    match std::fs::write(path, DEFAULT_CONFIG) {
                        Ok(()) => tracing::info!("wrote the default {CONFIG_FILE}"),
                        Err(error) => tracing::warn!("could not write {CONFIG_FILE}: {error}"),
                    }
                }
                DEFAULT_CONFIG.to_owned()
            }
            Some(Err(error)) => {
                tracing::warn!("could not read {CONFIG_FILE}: {error}; using the defaults");
                DEFAULT_CONFIG.to_owned()
            }
            None => DEFAULT_CONFIG.to_owned(),
        };
        let (bindings, warnings) = Bindings::parse(&text);
        let (hud, hud_warnings) = HudSettings::parse(&text);
        let (camera, camera_warnings) = CameraSettings::parse(&text);
        let (sound, sound_warnings) = SoundSettings::parse(&text);
        let (physics, physics_warnings) = PhysicsSettings::parse(&text);
        for warning in warnings
            .into_iter()
            .chain(hud_warnings)
            .chain(camera_warnings)
            .chain(sound_warnings)
            .chain(physics_warnings)
        {
            tracing::warn!("{CONFIG_FILE}: {warning}");
        }
        tracing::info!(
            "controls: clutch {}, gear up {}, gear down {}, neutral {}, reverse {}, start {}, toggle {}; joystick {:?}; manual pedals {}",
            bindings.describe(Action::Clutch),
            bindings.describe(Action::GearUp),
            bindings.describe(Action::GearDown),
            bindings.describe(Action::Neutral),
            bindings.describe(Action::Reverse),
            bindings.describe(Action::Starter),
            bindings.describe(Action::Toggle),
            bindings.joystick,
            bindings.manual_pedals,
        );
        Self {
            devices: Devices::new(),
            mapper: Mapper::new(bindings),
            hud,
            camera,
            sound,
            physics,
        }
    }
}

/// Flywheel's state: the switch, the devices, and the session of the player's car.
struct Flywheel {
    enabled: bool,
    input: Option<Input>,
    /// The driver's controls, with the gear request kept until the drive hook takes it.
    controls: Controls,
    /// The controller's left bumper is held: its left trigger is the clutch, not the brake.
    brake_masked: bool,
    pad_connected: bool,
    /// The gearbox chosen with the switch key, if it was used; otherwise the setting's.
    gearbox: Option<GearboxType>,
    session: Option<Active>,
    /// A car the session could not be built for, so that the attempt is not repeated every frame.
    failed: Option<(usize, i16)>,
}

struct Active {
    car: usize,
    model: i16,
    session: Session,
}

impl Flywheel {
    /// The gearbox the next vehicle gets: the driver's choice, else the setting's.
    fn gearbox(&self) -> GearboxType {
        self.gearbox.unwrap_or_else(|| {
            self.input
                .as_ref()
                .map_or(GearboxType::HYDRAULIC_AUTOMATIC, |input| {
                    input.mapper.bindings().transmission
                })
        })
    }

    const fn new() -> Self {
        Self {
            enabled: true,
            input: None,
            controls: Controls {
                clutch: false,
                clutch_axis: None,
                starter: false,
                shift: flywheel_drivetrain::ShiftRequest::None,
            },
            brake_masked: false,
            pad_connected: false,
            gearbox: None,
            session: None,
            failed: None,
        }
    }
}

/// What the camera motion needs while Flywheel drives the player's car.
pub(crate) struct CameraScene {
    pub(crate) settings: CameraSettings,
    pub(crate) car: *mut Vehicle,
    pub(crate) cues: Cues,
}

pub(crate) fn camera_scene() -> Option<CameraScene> {
    let car = api::find_player_vehicle();
    let flywheel = flywheel();
    let settings = flywheel.input.as_ref()?.camera;
    let active = flywheel
        .session
        .as_ref()
        .filter(|active| active.car == car as usize)?;
    Some(CameraScene {
        settings,
        car,
        cues: active.session.cues()?,
    })
}

/// The `[physics]` settings, if Flywheel is on and they apply to the car of `model`.
pub(crate) fn physics_settings(model: i16) -> Option<PhysicsSettings> {
    let flywheel = flywheel();
    let physics = &flywheel.input.as_ref()?.physics;
    (flywheel.enabled && physics.applies_to(model)).then(|| physics.clone())
}

/// Install the hooks. Call once, from the game's address space.
pub fn install() -> Result<(), retour::Error> {
    // SAFETY: the addresses are the 1.0 US functions with exactly these signatures, and
    // the detours below keep them.
    unsafe {
        let drive = GenericDetour::<DriveFn>::new(
            std::mem::transmute::<usize, DriveFn>(CALCULATE_DRIVE_ACCELERATION),
            drive_detour,
        )?;
        let hud = GenericDetour::<HudDrawFn>::new(
            std::mem::transmute::<usize, HudDrawFn>(HUD_DRAW),
            hud_detour,
        )?;

        // Store before enabling: a detour must find its original as soon as it can run.
        let (Ok(()), Ok(())) = (DRIVE.set(drive), HUD.set(hud)) else {
            unreachable!("hooks are installed once");
        };
        if let Some(drive) = DRIVE.get() {
            drive.enable()?;
        }
        if let Some(hud) = HUD.get() {
            hud.enable()?;
        }
    }
    camera_hook::install()
}

unsafe extern "fastcall" fn drive_detour(
    this: *mut Transmission,
    edx: usize,
    gas: *const f32,
    gear: *mut u8,
    gear_change_count: *mut f32,
    velocity: *mut f32,
    inertia1: *mut f32,
    inertia2: *mut f32,
    wheels_on_ground: u8,
    handling_cheat: u8,
) -> f32 {
    let Some(hook) = DRIVE.get() else {
        return 0.0;
    };
    // The original may change these, and the velocity is wanted as it came in.
    // SAFETY: the game passes valid references.
    let (gas_in, velocity_in) = unsafe { (*gas, *velocity) };

    // Flywheel's own drivetrain for the player's car. A bug in it falls back to the original.
    let ours = panic::catch_unwind(AssertUnwindSafe(|| {
        drive_with_flywheel(this, gas_in, gear, velocity_in, wheels_on_ground)
    }))
    .unwrap_or(None);
    let returned = if let Some(response) = ours {
        response.returned
    } else {
        // SAFETY: same arguments the game gave us.
        unsafe {
            hook.call(
                this,
                edx,
                gas,
                gear,
                gear_change_count,
                velocity,
                inertia1,
                inertia2,
                wheels_on_ground,
                handling_cheat,
            )
        }
    };

    // A bug in the observing must never reach the game.
    let _ = panic::catch_unwind(AssertUnwindSafe(|| {
        observe(this, gas_in, gear, gear_change_count, velocity_in, returned);
    }));
    returned
}

/// Run a wheel frame with the session that began one for `car` this frame, if one did, and see
/// to what comes of its end: the log and the sound.
pub(crate) fn with_turning_session<R>(
    car: *mut Vehicle,
    run: impl FnOnce(Option<&mut Session>) -> (R, Option<Response>),
) -> R {
    let mut flywheel = flywheel();
    let settings = flywheel
        .input
        .as_ref()
        .map_or_else(SoundSettings::default, |input| input.sound);
    let mut session = flywheel
        .session
        .as_mut()
        .filter(|active| active.car == car as usize && active.session.is_turning())
        .map(|active| &mut active.session);
    let (result, response) = run(session.as_deref_mut());
    if let (Some(response), Some(session)) = (response, session) {
        for line in &response.log {
            tracing::info!("{line}");
        }
        if let Some(voice) = session.voice() {
            sound::update(&voice, settings);
        }
    }
    result
}

/// How `vehicle` should sound, if it is the player's car and Flywheel is driving it.
pub fn engine_sound(vehicle: *mut Vehicle) -> Option<Sound> {
    if vehicle.is_null() || vehicle != api::find_player_vehicle() {
        return None;
    }
    let flywheel = flywheel();
    let active = flywheel.session.as_ref()?;
    if active.car != vehicle as usize {
        return None;
    }
    // Our engine sound replaces the game's engine note, which is then silent.
    let mut note = active.session.sound()?;
    if sound::is_playing() {
        note.silent = true;
    }
    Some(note)
}

/// Runs the simulation for the player's car, if Flywheel is on and the call is for that car.
/// Writes the gear back and switches the game's coast braking off. `None` means "let the
/// original function do it".
fn drive_with_flywheel(
    this: *mut Transmission,
    gas: f32,
    gear: *mut u8,
    velocity: f32,
    wheels_on_ground: u8,
) -> Option<Response> {
    let player = api::find_player_vehicle();
    if player.is_null() {
        return None;
    }
    // SAFETY: `gear` is the `m_nCurrentGear` of the vehicle being processed.
    let car = unsafe { Vehicle::from_current_gear(gear) };
    if car != player {
        return None;
    }

    let mut flywheel = flywheel();
    if !flywheel.enabled {
        return None;
    }
    // SAFETY: `car` is the live player vehicle.
    let (model, vehicle_type) = unsafe { ((*car).model_index, (*car).vehicle_type) };
    let kind = class_for_vehicle_type(vehicle_type)?;
    let key = (car as usize, model);
    if flywheel.failed == Some(key) {
        return None;
    }

    if !flywheel
        .session
        .as_ref()
        .is_some_and(|active| (active.car, active.model) == key)
    {
        // The player is in a new vehicle, or just switched Flywheel on: take over the car as it
        // is, which may be moving.
        // SAFETY: `car` is the live player vehicle and `this` its transmission.
        let info = unsafe { vehicle_info(car, this) };
        let speed = f64::from(velocity) * UNITS_TO_MS;
        let gearbox = flywheel.gearbox();
        let tuning = vehicles().tuning_for(model);
        match Session::with_tuning(
            &info,
            kind,
            speed,
            gearbox,
            &tuning.clone().unwrap_or_default(),
        ) {
            Ok(session) => {
                tracing::info!(
                    "flywheel takes over vehicle {model} ({kind:?}, {gearbox:?}) at {:.0} km/h, engine {}, peak torque {:.0} Nm, game air resistance {:.5}{}",
                    speed * 3.6,
                    session.engine_name(),
                    session.peak_torque(),
                    // SAFETY: `car` is the live player vehicle.
                    unsafe { (*car).air_resistance },
                    if tuning.is_some() {
                        ""
                    } else {
                        " (no entry: derived from the stock handling)"
                    },
                );
                flywheel.session = Some(Active {
                    car: key.0,
                    model,
                    session,
                });
            }
            Err(reason) => {
                tracing::warn!("flywheel cannot drive vehicle {model}: {reason}");
                flywheel.failed = Some(key);
                return None;
            }
        }
    }

    let controls = flywheel.controls;
    flywheel.controls.shift = flywheel_drivetrain::ShiftRequest::None;
    let active = flywheel.session.as_mut()?;
    // SAFETY: `car` is the live player vehicle.
    let air_resistance = unsafe { (*car).air_resistance } * api::extra_air_resistance();
    // Where the physics turns the wheels, the wheel pair hook does the work: the engine has to
    // step along with the tyres. Only the pedals are taken here.
    if chassis_hook::wheels_simulated(car as usize) {
        let gear_byte =
            active
                .session
                .begin_wheels(api::time_step(), gas, velocity, air_resistance, &controls);
        // SAFETY: `gear` is the car's `m_nCurrentGear`.
        unsafe { *gear = gear_byte };
        return Some(Response {
            returned: 0.0,
            gear_byte,
            defeat_coast_brake: false,
            log: Vec::new(),
        });
    }
    let response = active.session.drive(
        api::time_step(),
        gas,
        velocity,
        wheels_on_ground,
        air_resistance,
        &controls,
    );
    for line in &response.log {
        tracing::info!("{line}");
    }
    if let Some(voice) = active.session.voice() {
        let settings = flywheel
            .input
            .as_ref()
            .map_or_else(SoundSettings::default, |input| input.sound);
        sound::update(&voice, settings);
    }

    // SAFETY: `car` is the live player vehicle, `gear` its `m_nCurrentGear`.
    unsafe {
        *gear = response.gear_byte;
        // Below 0.01 the game's wheels brake the car by a fixed amount (about 7 m/s2). The
        // simulation has engine braking and drag of its own.
        if response.defeat_coast_brake && (*car).gas_pedal.abs() < GAS_FLOOR {
            (*car).gas_pedal = GAS_FLOOR;
        }
    }
    Some(response)
}

fn observe(
    this: *mut Transmission,
    gas: f32,
    gear: *mut u8,
    gear_change_count: *mut f32,
    velocity: f32,
    returned: f32,
) {
    let player = api::find_player_vehicle();
    if player.is_null() {
        return;
    }
    // SAFETY: `gear` is the `m_nCurrentGear` of the vehicle being processed.
    let car = unsafe { Vehicle::from_current_gear(gear) };
    if car != player {
        return;
    }

    // SAFETY: `car` is the live player vehicle; `gear` and `gear_change_count` are valid.
    let sample = unsafe {
        Sample {
            frame: api::frame_counter(),
            timestep: api::time_step(),
            gas,
            brake: (*car).brake_pedal,
            gear: *gear,
            gear_change_count: *gear_change_count,
            steer: (*car).steer_angle,
            yaw_rate: (*car).turn_speed[2],
            handbrake: (*car).handbrake_on(),
            velocity,
            returned,
        }
    };
    // SAFETY: `car` is the live player vehicle and `this` its transmission.
    let lines = tracker().observe(car as usize, sample, || unsafe { vehicle_info(car, this) });
    for line in lines {
        tracing::info!("{line}");
    }
}

/// # Safety
/// `car` must be a live vehicle and `transmission` its transmission.
unsafe fn vehicle_info(car: *const Vehicle, transmission: *const Transmission) -> VehicleInfo {
    // SAFETY: promised by the caller.
    unsafe {
        let handling = (*car).handling;
        let (mass, drag_mult, brake_deceleration) = if handling.is_null() {
            (0.0, 0.0, 0.0)
        } else {
            (
                (*handling).mass,
                (*handling).drag_mult,
                (*handling).brake_deceleration,
            )
        };
        let t = &*transmission;
        VehicleInfo {
            model: (*car).model_index,
            mass,
            drag_mult,
            velocity_frequency: (*car).velocity_frequency,
            brake_deceleration,
            handling_flags: t.handling_flags,
            gear_count: t.number_of_gears,
            drive_type: t.drive_type,
            engine_type: t.engine_type,
            engine_acceleration: t.engine_acceleration,
            engine_inertia: t.engine_inertia,
            max_velocity: t.max_gear_velocity,
            gears: std::array::from_fn(|i| {
                let g = &t.gears[i];
                [g.max_velocity, g.change_up_velocity, g.change_down_velocity]
            }),
        }
    }
}

unsafe extern "C" fn hud_detour() {
    if let Some(hook) = HUD.get() {
        // SAFETY: the original takes no arguments.
        unsafe { hook.call() };
    }
    let _ = panic::catch_unwind(draw_overlay);
}

/// Per-frame work, then the overlay on top of the HUD.
fn draw_overlay() {
    let frame = api::frame_counter();
    let player = api::find_player_vehicle();
    let (car, model) = if player.is_null() {
        (0, 0)
    } else {
        // SAFETY: the player's vehicle is live.
        (player as usize, unsafe { (*player).model_index })
    };

    let (mut lines, dashboard, settings) = {
        let mut flywheel = flywheel();
        let input_frame = {
            let input = flywheel.input.get_or_insert_with(Input::load);
            if Devices::game_has_focus() {
                let joystick = input.mapper.joystick();
                let snapshot = input.devices.poll(joystick);
                input.mapper.frame(&snapshot)
            } else {
                input.mapper.release_all();
                crate::input::Frame::default()
            }
        };
        if input_frame.clutch_analog {
            flywheel.controls.clutch_axis = Some(input_frame.clutch);
            flywheel.controls.clutch = input_frame.clutch > 0.5;
        } else {
            flywheel.controls.clutch_axis = None;
            flywheel.controls.clutch = input_frame.clutch > 0.5;
        }
        flywheel.brake_masked = input_frame.brake_masked;
        flywheel.pad_connected = input_frame.pad_connected;
        flywheel.controls.starter = input_frame.starter;
        if input_frame.shift != flywheel_drivetrain::ShiftRequest::None {
            flywheel.controls.shift = input_frame.shift;
        }
        if input_frame.switch_gearbox {
            let next = flywheel.gearbox().next();
            flywheel.gearbox = Some(next);
            flywheel.session = None;
            tracing::info!("gearbox switched to {next:?}");
        }
        if input_frame.toggle {
            flywheel.enabled = !flywheel.enabled;
            flywheel.session = None;
            flywheel.failed = None;
            tracing::info!("flywheel {}", if flywheel.enabled { "on" } else { "off" });
        }
        // On foot, or in another car than the session's: forget it.
        if flywheel
            .session
            .as_ref()
            .is_some_and(|active| (active.car, active.model) != (car, model))
        {
            flywheel.session = None;
        }
        if car == 0 {
            flywheel.failed = None;
        }

        let settings = flywheel
            .input
            .as_ref()
            .map_or_else(HudSettings::default, |input| input.hud);
        let dashboard = flywheel
            .session
            .as_ref()
            .and_then(|active| active.session.dashboard());
        let driving = flywheel.session.as_ref().map(|active| {
            let mut lines = active.session.overlay();
            let model = active.session.gearbox();
            if flywheel.pad_connected {
                lines.push(input::pad_help(model));
            }
            if let Some(input) = &flywheel.input {
                let bindings = input.mapper.bindings();
                let describe = |actions: &[Action]| {
                    actions
                        .iter()
                        .map(|&action| bindings.describe(action))
                        .collect::<Vec<_>>()
                        .join("/")
                };
                // What the model uses, then what every model has.
                let mut help: Vec<String> = model
                    .controls()
                    .iter()
                    .map(|(label, controls)| {
                        let actions: Vec<Action> = controls
                            .iter()
                            .flat_map(|&control| Action::for_control(control).iter().copied())
                            .collect();
                        format!("{label} {}", describe(&actions))
                    })
                    .collect();
                help.push(format!("Gearbox {}", describe(&[Action::SwitchGearbox])));
                help.push(format!("Stock {}", describe(&[Action::Toggle])));
                lines.push(help.join("  "));
            }
            lines
        });
        let lines = driving.unwrap_or_else(|| {
            let mut lines = Vec::new();
            if car != 0 {
                lines.push(if flywheel.enabled {
                    "Flywheel: not for this vehicle".to_owned()
                } else {
                    "Flywheel off".to_owned()
                });
            }
            lines
        });
        (lines, dashboard, settings)
    };

    let (verdict, tracker_lines) = {
        let mut tracker = tracker();
        (tracker.tick(frame, car, model), tracker.overlay(frame, car))
    };
    if let Some(verdict) = verdict {
        tracing::info!("{verdict}");
    }
    // The game lays text out for 640x448 and stretches it to the real resolution.
    let (width, height) = api::screen_size();
    let (sx, sy) = (width / 640.0, height / 448.0);
    if settings.text {
        // The stock observation fills the rest of the text when Flywheel is not driving.
        if lines.len() <= 1 {
            lines.extend(tracker_lines);
        }
        api::font::print_lines(
            &lines,
            10.0 * sx,
            100.0 * sy,
            (0.4 * sx, 0.8 * sy),
            15.0 * sy,
        );
    }
    if settings.show
        && let Some(dashboard) = dashboard
        && api::hud_visible()
    {
        static START: OnceLock<Instant> = OnceLock::new();
        let seconds = START.get_or_init(Instant::now).elapsed().as_secs_f64();
        hud::draw(
            &mut GameCanvas,
            &settings,
            &dashboard,
            (width, height),
            seconds,
        );
    }
}

/// Whether the pedals of `car` follow the pad directly: Flywheel drives it, and the settings
/// ask for the game's reverse-and-brake logic to be bypassed. `Some(mask_brake)` when they do;
/// `mask_brake` is set while the controller's trigger is being used as the clutch.
pub fn manual_pedals_for(car: *mut Vehicle) -> Option<bool> {
    let flywheel = flywheel();
    // A gearbox that picks the direction itself (an automatic) keeps the game's own pedals: the
    // reverse key selects reverse at a standstill.
    let manual = flywheel.enabled
        && flywheel.session.as_ref().is_some_and(|active| {
            active.car == car as usize && !active.session.gearbox().picks_direction_from_pedals()
        })
        && flywheel
            .input
            .as_ref()
            .is_some_and(|input| input.mapper.bindings().manual_pedals);
    manual.then_some(flywheel.brake_masked)
}
