//! Engine sound (phase 7): the player's engine note follows the simulated revs.
//!
//! The game's player engine sound is a small state machine in `CAEVehicleAudioEntity::
//! ProcessPlayerVehicleEngine`. It picks a recording from the accelerator pad and the speed (the
//! idle loop, the acceleration loops that sweep through the gears, a cruise loop) and sets their
//! pitch and volume from the speed. Only the idle loop is a steady tone that can follow any revs,
//! so while Flywheel drives the car:
//!
//! - the accelerator the state machine sees is zero, so it stays on the idle loop,
//! - the pitch it asks for is the engine speed, and the volume gets the load added,
//! - a stalled engine is silent.
//!
//! Everything else the audio code does (road noise, skidding, horn, damage) is untouched. These
//! overrides are only on while `ProcessPlayerVehicleEngine` runs for the player's car.

use std::{
    cell::Cell,
    ffi::c_void,
    panic::{self, AssertUnwindSafe},
    sync::OnceLock,
};

use retour::GenericDetour;

use crate::{game::Vehicle, hooks, session::Sound};

const PROCESS_PLAYER_VEHICLE_ENGINE: usize = 0x4FBB10;
const GET_ACCEL_AND_BRAKE: usize = 0x4F5080;
const GET_FREQ_FOR_PLAYER_ENGINE_SOUND: usize = 0x4F8070;
const GET_VOL_FOR_PLAYER_ENGINE_SOUND: usize = 0x4F5D00;

/// Offsets in `CAEVehicleAudioEntity::tVehicleParams`.
const PARAMS_VEHICLE: usize = 0x10;
/// `ThisAccel`, a fixed-point `int16` (255 is a fully pressed pedal).
const PARAMS_ACCEL: usize = 0x20;

/// The volume the game uses for "no sound".
const SILENT_VOLUME: f32 = -100.0;

/// All `thiscall`, as `fastcall` with an unused `edx`: the audio entity, then `tVehicleParams`.
type ProcessFn = unsafe extern "fastcall" fn(*mut c_void, usize, *mut c_void);
type AccelFn = unsafe extern "fastcall" fn(*mut c_void, usize, *mut c_void);
/// The sound type is a 16-bit enum, pushed as a whole stack slot.
type SoundFn = unsafe extern "fastcall" fn(*mut c_void, usize, *mut c_void, i32) -> f32;

static PROCESS: OnceLock<GenericDetour<ProcessFn>> = OnceLock::new();
static ACCEL: OnceLock<GenericDetour<AccelFn>> = OnceLock::new();
static FREQ: OnceLock<GenericDetour<SoundFn>> = OnceLock::new();
static VOLUME: OnceLock<GenericDetour<SoundFn>> = OnceLock::new();

thread_local! {
    /// The engine note, while the player engine code runs for a car Flywheel is driving.
    static ACTIVE: Cell<Option<Sound>> = const { Cell::new(None) };
}

/// Install the four hooks.
pub fn install() -> Result<(), retour::Error> {
    // SAFETY: the addresses are the 1.0 US functions with exactly these signatures (checked
    // against the disassembly of the exe: the stack cleanup and the call sites), and the
    // detours below keep them.
    unsafe {
        let process = GenericDetour::<ProcessFn>::new(
            std::mem::transmute::<usize, ProcessFn>(PROCESS_PLAYER_VEHICLE_ENGINE),
            process_detour,
        )?;
        let accel = GenericDetour::<AccelFn>::new(
            std::mem::transmute::<usize, AccelFn>(GET_ACCEL_AND_BRAKE),
            accel_detour,
        )?;
        let freq = GenericDetour::<SoundFn>::new(
            std::mem::transmute::<usize, SoundFn>(GET_FREQ_FOR_PLAYER_ENGINE_SOUND),
            freq_detour,
        )?;
        let volume = GenericDetour::<SoundFn>::new(
            std::mem::transmute::<usize, SoundFn>(GET_VOL_FOR_PLAYER_ENGINE_SOUND),
            volume_detour,
        )?;

        // Store before enabling: a detour must find its original as soon as it can run.
        let (Ok(()), Ok(()), Ok(()), Ok(())) = (
            PROCESS.set(process),
            ACCEL.set(accel),
            FREQ.set(freq),
            VOLUME.set(volume),
        ) else {
            unreachable!("hooks are installed once");
        };
        if let Some(hook) = ACCEL.get() {
            hook.enable()?;
        }
        if let Some(hook) = FREQ.get() {
            hook.enable()?;
        }
        if let Some(hook) = VOLUME.get() {
            hook.enable()?;
        }
        if let Some(hook) = PROCESS.get() {
            hook.enable()?;
        }
    }
    Ok(())
}

unsafe extern "fastcall" fn process_detour(this: *mut c_void, edx: usize, params: *mut c_void) {
    let Some(hook) = PROCESS.get() else {
        return;
    };
    let sound = panic::catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: the game passes its `tVehicleParams`; `Vehicle` is the pointer at that offset.
        let vehicle = unsafe {
            *params
                .cast::<u8>()
                .add(PARAMS_VEHICLE)
                .cast::<*mut Vehicle>()
        };
        hooks::engine_sound(vehicle)
    }))
    .unwrap_or(None);

    ACTIVE.with(|active| active.set(sound));
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(this, edx, params) };
    ACTIVE.with(|active| active.set(None));
}

/// The accelerator the sound state machine sees: zero, so that it stays on the idle loop.
unsafe extern "fastcall" fn accel_detour(this: *mut c_void, edx: usize, params: *mut c_void) {
    let Some(hook) = ACCEL.get() else {
        return;
    };
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(this, edx, params) };
    if ACTIVE.with(Cell::get).is_some() {
        // SAFETY: `ThisAccel` is an `int16` at this offset of the game's `tVehicleParams`.
        unsafe { params.cast::<u8>().add(PARAMS_ACCEL).cast::<i16>().write(0) };
    }
}

unsafe extern "fastcall" fn freq_detour(
    this: *mut c_void,
    edx: usize,
    params: *mut c_void,
    sound_type: i32,
) -> f32 {
    if let Some(sound) = ACTIVE.with(Cell::get) {
        return sound.pitch;
    }
    let Some(hook) = FREQ.get() else {
        return 1.0;
    };
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(this, edx, params, sound_type) }
}

unsafe extern "fastcall" fn volume_detour(
    this: *mut c_void,
    edx: usize,
    params: *mut c_void,
    sound_type: i32,
) -> f32 {
    let Some(hook) = VOLUME.get() else {
        return SILENT_VOLUME;
    };
    // SAFETY: same arguments the game gave us.
    let volume = unsafe { hook.call(this, edx, params, sound_type) };
    match ACTIVE.with(Cell::get) {
        Some(sound) if sound.silent => SILENT_VOLUME,
        Some(sound) => volume + sound.volume_offset,
        None => volume,
    }
}
