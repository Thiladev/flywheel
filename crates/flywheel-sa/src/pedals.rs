//! The pedals of a manual car (phase 5).
//!
//! In stock SA the accelerator and brake keys are one axis: with the car stopped or rolling
//! backwards the brake key reverses it, and the accelerator brakes a car that is rolling
//! backwards. A manual car does not work that way: the brake only brakes, the accelerator pushes
//! whichever way the gear goes, and reversing means selecting reverse.
//!
//! The game turns the pad into `m_GasPedal` and `m_BrakePedal` in `ProcessControlInputs`. While
//! Flywheel is driving the player's car, this puts the pad's accelerator and brake straight into
//! them after the game has done it. On a controller the left trigger is the brake and, with the
//! left bumper held, the clutch: the brake is dropped while the bumper is held.

use core::ffi::c_void;
use std::{
    panic::{self, AssertUnwindSafe},
    sync::OnceLock,
};

use retour::GenericDetour;

use crate::{api, game::Vehicle, hooks};

const AUTOMOBILE_PROCESS_CONTROL_INPUTS: usize = 0x6AD690;
const BIKE_PROCESS_CONTROL_INPUTS: usize = 0x6BE310;

/// `void CAutomobile::ProcessControlInputs(uint8 playerNum)` and the bike's: `thiscall`.
type InputsFn = unsafe extern "fastcall" fn(*mut c_void, usize, u8);

static AUTOMOBILE: OnceLock<GenericDetour<InputsFn>> = OnceLock::new();
static BIKE: OnceLock<GenericDetour<InputsFn>> = OnceLock::new();

pub fn install() -> Result<(), retour::Error> {
    // SAFETY: both are the 1.0 US functions with this signature (checked against the
    // disassembly: `thiscall`, one stack argument, `ret 4`).
    unsafe {
        let automobile = GenericDetour::<InputsFn>::new(
            std::mem::transmute::<usize, InputsFn>(AUTOMOBILE_PROCESS_CONTROL_INPUTS),
            automobile_detour,
        )?;
        let bike = GenericDetour::<InputsFn>::new(
            std::mem::transmute::<usize, InputsFn>(BIKE_PROCESS_CONTROL_INPUTS),
            bike_detour,
        )?;
        let (Ok(()), Ok(())) = (AUTOMOBILE.set(automobile), BIKE.set(bike)) else {
            unreachable!("hooks are installed once");
        };
        if let Some(hook) = AUTOMOBILE.get() {
            hook.enable()?;
        }
        if let Some(hook) = BIKE.get() {
            hook.enable()?;
        }
    }
    Ok(())
}

unsafe extern "fastcall" fn automobile_detour(this: *mut c_void, edx: usize, player: u8) {
    let Some(hook) = AUTOMOBILE.get() else {
        return;
    };
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(this, edx, player) };
    let _ = panic::catch_unwind(AssertUnwindSafe(|| manual_pedals(this.cast(), player)));
}

unsafe extern "fastcall" fn bike_detour(this: *mut c_void, edx: usize, player: u8) {
    let Some(hook) = BIKE.get() else {
        return;
    };
    // SAFETY: same arguments the game gave us.
    unsafe { hook.call(this, edx, player) };
    let _ = panic::catch_unwind(AssertUnwindSafe(|| manual_pedals(this.cast(), player)));
}

fn manual_pedals(car: *mut Vehicle, player: u8) {
    if car.is_null() || car != api::find_player_vehicle() {
        return;
    }
    let Some(mask_brake) = hooks::manual_pedals_for(car) else {
        return;
    };
    let (accelerator, brake) = api::pad_pedals(player);
    // The controller's left trigger is the clutch while the bumper is held, and it is also the
    // game's brake: the brake is not applied then.
    let brake = if mask_brake { 0.0 } else { brake };
    // SAFETY: `car` is the live player vehicle.
    unsafe {
        // The game puts the brake on, with the gas off, when the driver is getting out or
        // arrested. Leave that alone.
        if (*car).brake_pedal >= 1.0
            && (*car).gas_pedal == 0.0
            && accelerator == 0.0
            && brake == 0.0
        {
            return;
        }
        (*car).gas_pedal = accelerator;
        (*car).brake_pedal = brake;
    }
}
