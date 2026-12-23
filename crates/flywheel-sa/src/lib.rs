//! FlywheelSA: the .asi plugin for GTA: San Andreas (PC 1.0 US).

// Only the Windows plugin uses it, but the logic is tested on any host.
#[cfg_attr(not(windows), allow(dead_code))]
mod version;

// The logic of phase 2, tested on any host; only the Windows plugin uses it.
pub mod stock;

// The engines and vehicles the plugin knows, from built-in data and the user's files.
pub mod vehicles;

// The game's own sound banks (phase 7), read from its audio folder.
pub mod banks;

// Which banks each model's engine sound uses.
pub mod engine_banks;
pub mod engine_recordings;
pub mod engine_voices;

// The stock handling read from the game's data files, for tools.
pub mod stock_data;

// The logic of phase 5: bindings and device snapshots, tested on any host.
#[cfg_attr(not(windows), allow(dead_code))]
mod input;

// The camera motion's side that needs no game, tested on any host.
pub mod camera;

// The engine sounds and their settings, tested on any host; only the Windows plugin plays them.
pub mod sound_models;
pub mod sound_settings;

// The HUD, drawn on a canvas the plugin and the preview example provide.
pub mod hud;

// The logic of phase 4, tested on any host; only the Windows plugin uses it.
pub mod derive;
#[cfg_attr(not(windows), allow(dead_code))]
mod session;

// Game memory layouts only make sense for the 32-bit game, and only the parts that later
// phases use are defined here.
#[cfg(target_pointer_width = "32")]
#[allow(dead_code)]
mod game;

// Calls into the game and hooks on it: only meaningful inside the 32-bit Windows game.
#[cfg(all(windows, target_pointer_width = "32"))]
mod api;
#[cfg(all(windows, target_pointer_width = "32"))]
mod audio;
#[cfg(all(windows, target_pointer_width = "32"))]
mod camera_hook;
#[cfg(all(windows, target_pointer_width = "32"))]
mod devices;
#[cfg(all(windows, target_pointer_width = "32"))]
mod game_camera;
#[cfg(all(windows, target_pointer_width = "32"))]
mod game_canvas;
#[cfg(all(windows, target_pointer_width = "32"))]
mod hooks;
#[cfg(all(windows, target_pointer_width = "32"))]
mod pedals;
#[cfg(all(windows, target_pointer_width = "32"))]
mod plugin;
#[cfg(all(windows, target_pointer_width = "32"))]
mod sound;
