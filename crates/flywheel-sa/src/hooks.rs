//! The hooks: `CalculateDriveAcceleration` (observe the player's car) and `CHud::Draw`
//! (per-frame work and the overlay). Both pass straight through to the original.

use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, MutexGuard, OnceLock, PoisonError},
};

use retour::GenericDetour;

use crate::{
    api,
    game::{Transmission, Vehicle},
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

fn tracker() -> MutexGuard<'static, Tracker> {
    TRACKER.lock().unwrap_or_else(PoisonError::into_inner)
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
    // SAFETY: same arguments the game gave us.
    let returned = unsafe {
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
    };

    // A bug in the observing must never reach the game.
    let _ = panic::catch_unwind(AssertUnwindSafe(|| {
        observe(this, gas_in, gear, gear_change_count, velocity_in, returned);
    }));
    returned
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

    let (verdict, lines) = {
        let mut tracker = tracker();
        (tracker.tick(frame, car, model), tracker.overlay(frame, car))
    };
    if let Some(verdict) = verdict {
        tracing::info!("{verdict}");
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
