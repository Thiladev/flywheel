//! The hook on `CCamera::Process`: after the game has placed its camera, Flywheel nudges it.
//! Before the next frame the game's own placement is put back, so nothing builds up.

use core::mem::transmute;
use std::{
    panic::{self, AssertUnwindSafe},
    sync::{Mutex, OnceLock, PoisonError},
};

use flywheel_camera::CameraMotion;
use retour::GenericDetour;

use crate::{
    api,
    camera::{Pose, View},
    derive::UNITS_TO_MS,
    game_camera::GameCamera,
    hooks,
};

/// `CCamera::Process`.
const PROCESS: usize = 0x52B730;

type ProcessFn = unsafe extern "fastcall" fn(usize, usize);

static HOOK: OnceLock<GenericDetour<ProcessFn>> = OnceLock::new();
static STATE: Mutex<Option<State>> = Mutex::new(None);

#[derive(Default)]
struct State {
    motion: CameraMotion,
    car: usize,
    /// What the game had before the nudge of the last frame.
    stock: Option<(Pose, f32)>,
    mode: u16,
}

/// Install the hook. Call once, from the game's address space.
pub fn install() -> Result<(), retour::Error> {
    // SAFETY: the address is the 1.0 US `CCamera::Process`, a thiscall without arguments, and the
    // detour keeps its signature.
    unsafe {
        let hook = GenericDetour::<ProcessFn>::new(
            transmute::<usize, ProcessFn>(PROCESS),
            process_detour,
        )?;
        // Store before enabling: the detour must find its original as soon as it can run.
        let Ok(()) = HOOK.set(hook) else {
            unreachable!("the hook is installed once");
        };
        if let Some(hook) = HOOK.get() {
            hook.enable()?;
        }
    }
    Ok(())
}

unsafe extern "fastcall" fn process_detour(camera: usize, edx: usize) {
    let Some(original) = HOOK.get() else {
        return;
    };
    // SAFETY: the game calls this on its `CCamera`.
    let game = unsafe { GameCamera::new(camera) };
    let mut state = STATE.lock().unwrap_or_else(PoisonError::into_inner);
    let state = state.get_or_insert_default();
    if let Some((pose, fov)) = state.stock.take() {
        game.set_pose(pose);
        GameCamera::set_fov(fov);
    }
    // SAFETY: passing the game's arguments on to the original.
    unsafe { original.call(camera, edx) };
    let _ = panic::catch_unwind(AssertUnwindSafe(|| nudge(game, state)));
}

fn nudge(game: GameCamera, state: &mut State) {
    let mode = game.mode();
    let scene = hooks::camera_scene().filter(|scene| scene.settings.moves() && !api::widescreen());
    let Some((scene, view)) = scene.zip(View::of_mode(mode)) else {
        state.motion.reset();
        return;
    };
    if state.mode != mode {
        state.mode = mode;
        state.motion.reset();
        tracing::info!("camera: {view:?} view (mode {mode})");
    }
    // SAFETY: the scene's car is the player's live vehicle.
    let car = unsafe { &*scene.car };
    // SAFETY: a live vehicle's matrix pointer is valid when it is not null.
    let Some(matrix) = (unsafe { car.matrix.as_ref() }) else {
        return;
    };
    if state.car != scene.car as usize {
        state.car = scene.car as usize;
        state.motion.reset();
    }
    let speed: f32 = (0..3).map(|i| car.move_speed[i] * matrix.forward[i]).sum();
    // The game's time step is in units of 1/50 s.
    let dt = if api::paused() {
        0.0
    } else {
        f64::from(api::time_step()) / 50.0
    };
    let moved = state.motion.advance(
        f64::from(speed) * UNITS_TO_MS,
        scene.cues,
        dt,
        &view.tuning(&scene.settings),
    );

    let (pose, fov) = (game.pose(), GameCamera::fov());
    state.stock = Some((pose, fov));
    game.set_pose(pose.nudged(matrix.position, matrix.forward, &moved));
    GameCamera::set_fov(fov + moved.fov as f32);
    game.refresh();
}
