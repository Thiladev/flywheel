//! The hooks: `CalculateDriveAcceleration` and `CHud::Draw` (per-frame work and the overlay).
//!
//! For the player's car, while Flywheel is switched on, the drive hook replaces the original
//! function: the [`Session`] decides the thrust and the gear. Every other car, and the player's
//! when Flywheel is off, goes through the original, which is also observed for the log.

use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, MutexGuard, OnceLock, PoisonError},
};

use retour::GenericDetour;

use crate::{
    api,
    derive::{Kind, UNITS_TO_MS},
    game::{Transmission, Vehicle},
    keys::Keys,
    session::{Controls, GAS_FLOOR, Response, Session, Sound},
    sound,
    stock::{Sample, Tracker, VehicleInfo},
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

/// Flywheel's state: the switch, the keys, and the session of the player's car.
struct Flywheel {
    enabled: bool,
    keys: Keys,
    /// The driver's controls, with the gear request kept until the drive hook takes it.
    controls: Controls,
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
    const fn new() -> Self {
        Self {
            enabled: true,
            keys: Keys::new(),
            controls: Controls {
                clutch: false,
                starter: false,
                shift: flywheel_drivetrain::ShiftRequest::None,
            },
            session: None,
            failed: None,
        }
    }
}

/// Install both hooks. Call once, from the game's address space.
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
    Ok(())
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
    // The synthesized engine replaces the game's engine note, which is then silent.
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
    let kind = Kind::from_vehicle_type(vehicle_type)?;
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
        match Session::new(&info, kind, speed) {
            Ok(session) => {
                tracing::info!(
                    "flywheel takes over vehicle {model} ({kind:?}) at {:.0} km/h, peak torque {:.0} Nm",
                    speed * 3.6,
                    session.peak_torque()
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
    let response =
        active
            .session
            .drive(api::time_step(), gas, velocity, wheels_on_ground, &controls);
    for line in &response.log {
        tracing::info!("{line}");
    }
    if let Some(voice) = active.session.voice() {
        sound::update(&voice);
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
            yaw_rate: (*car).turn_speed_z,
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

    let mut lines = {
        let mut flywheel = flywheel();
        let keyboard = flywheel.keys.poll();
        flywheel.controls.clutch = keyboard.clutch;
        flywheel.controls.starter = keyboard.starter;
        if keyboard.shift != flywheel_drivetrain::ShiftRequest::None {
            flywheel.controls.shift = keyboard.shift;
        }
        if keyboard.toggle {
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

        let driving = flywheel.session.as_ref().map(|active| {
            let mut lines = active.session.overlay();
            lines.push("Clutch L-Shift  Gear PgUp/PgDn/End  Start F8  Stock F9".to_owned());
            lines
        });
        driving.unwrap_or_else(|| {
            let mut lines = Vec::new();
            if car != 0 {
                lines.push(if flywheel.enabled {
                    "Flywheel: not for this vehicle (F9 switches it off)".to_owned()
                } else {
                    "Flywheel off (F9 switches it on)".to_owned()
                });
            }
            lines
        })
    };

    let (verdict, tracker_lines) = {
        let mut tracker = tracker();
        (tracker.tick(frame, car, model), tracker.overlay(frame, car))
    };
    if let Some(verdict) = verdict {
        tracing::info!("{verdict}");
    }
    // The stock observation fills the rest of the overlay when Flywheel is not driving.
    if lines.len() <= 1 {
        lines.extend(tracker_lines);
    }

    // The game lays text out for 640x448 and stretches it to the real resolution.
    let (width, height) = api::screen_size();
    let (sx, sy) = (width / 640.0, height / 448.0);
    api::font::print_lines(
        &lines,
        10.0 * sx,
        100.0 * sy,
        (0.4 * sx, 0.8 * sy),
        15.0 * sy,
    );
}
