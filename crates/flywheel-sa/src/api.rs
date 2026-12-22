//! Calls into the game and reads of its globals, at the 1.0 US addresses (from plugin-sdk and
//! gta-reversed). Everything here assumes the plugin runs inside that exe.

use core::{ffi::c_char, mem::transmute_copy, ptr};
use std::ffi::CString;

use crate::game::Vehicle;

const FIND_PLAYER_VEHICLE: usize = 0x56E0D0;
const TIME_STEP: usize = 0xB7CB5C;
const FRAME_COUNTER: usize = 0xB7CB4C;
/// `RsGlobal`: `{ appName, maximumWidth: i32, maximumHeight: i32, .. }`.
const RS_GLOBAL: usize = 0xC17040;

/// Reinterpret a game address as a function pointer.
///
/// # Safety
/// `F` must be an `extern "C"` function pointer type matching the function at `addr`.
unsafe fn function<F: Copy>(addr: usize) -> F {
    // SAFETY: the caller promises the type matches; both are pointer-sized.
    unsafe { transmute_copy(&addr) }
}

/// `FindPlayerVehicle(-1, false)`: the player's vehicle, or null on foot.
pub fn find_player_vehicle() -> *mut Vehicle {
    // SAFETY: cdecl `CVehicle* FindPlayerVehicle(int playerId, bool includeRemote)`.
    unsafe {
        function::<unsafe extern "C" fn(i32, bool) -> *mut Vehicle>(FIND_PLAYER_VEHICLE)(-1, false)
    }
}

/// The accelerator and brake of the pad of `player`, each 0 to 1, as the game reads them (so a
/// disabled control or an alternative control mode is respected).
pub fn pad_pedals(player: u8) -> (f32, f32) {
    // `CPad Pads[2]` in the exe's data, 0x134 bytes each.
    const PADS: usize = 0xB73458;
    const PAD_SIZE: usize = 0x134;
    const GET_ACCELERATE: usize = 0x5403F0;
    const GET_BRAKE: usize = 0x540080;
    let pad = PADS + PAD_SIZE * usize::from(player.min(1));
    // SAFETY: `int16 CPad::GetAccelerate() const` and `GetBrake`: thiscall without arguments, which
    // is fastcall with an unused EDX.
    unsafe {
        let accelerate =
            function::<unsafe extern "fastcall" fn(usize, usize) -> i16>(GET_ACCELERATE);
        let brake = function::<unsafe extern "fastcall" fn(usize, usize) -> i16>(GET_BRAKE);
        (
            (f32::from(accelerate(pad, 0)) / 255.0).clamp(0.0, 1.0),
            (f32::from(brake(pad, 0)) / 255.0).clamp(0.0, 1.0),
        )
    }
}

/// How many times harder the game pulls the player's vehicle back through the air where the map
/// has an "extra air resistance" zone (`CCullZones::DoExtraAirResistanceForPlayer`, with
/// `CVehicle::m_fAirResistanceMult`), and 1 everywhere else.
pub fn extra_air_resistance() -> f32 {
    /// `CVehicle::m_fAirResistanceMult`.
    const AIR_RESISTANCE_MULT: usize = 0x8D34A8;
    /// `CCullZones::DoExtraAirResistanceForPlayer`.
    const DO_EXTRA_AIR_RESISTANCE: usize = 0x72DDD0;
    // SAFETY: a cdecl function without arguments that tests a flag, and a float global.
    let (in_zone, mult) = unsafe {
        (
            function::<unsafe extern "C" fn() -> bool>(DO_EXTRA_AIR_RESISTANCE)(),
            ptr::read(AIR_RESISTANCE_MULT as *const f32),
        )
    };
    if in_zone && mult.is_finite() && mult >= 1.0 {
        mult
    } else {
        1.0
    }
}

/// `CTimer::ms_fTimeStep`: frame time in 1/50 s units.
pub fn time_step() -> f32 {
    // SAFETY: a float global in the exe's data.
    unsafe { ptr::read(TIME_STEP as *const f32) }
}

/// `CTimer::m_FrameCounter`.
pub fn frame_counter() -> u32 {
    // SAFETY: a u32 global in the exe's data.
    unsafe { ptr::read(FRAME_COUNTER as *const u32) }
}

/// The game's resolution in pixels.
pub fn screen_size() -> (f32, f32) {
    // SAFETY: `RsGlobal` is a struct in the exe's data.
    unsafe {
        let width = ptr::read((RS_GLOBAL + 4) as *const i32);
        let height = ptr::read((RS_GLOBAL + 8) as *const i32);
        (width as f32, height as f32)
    }
}

/// `CFont`, the game's text renderer.
pub mod font {
    use super::*;

    /// `eFontAlignment`.
    const ALIGN_LEFT: u8 = 1;
    /// `eFontStyle`: FONT_SUBTITLES.
    const STYLE_SUBTITLES: i16 = 1;

    /// Print lines of plain ASCII text top to bottom, starting at `x`, `y` (pixels).
    /// `scale` is the glyph scale in pixels, `line_height` the step between lines.
    /// Text must not contain `~`, which the game reads as a formatting code.
    pub fn print_lines(lines: &[String], x: f32, y: f32, scale: (f32, f32), line_height: f32) {
        // SAFETY: all of these are cdecl `CFont` functions with the signatures from plugin-sdk.
        unsafe {
            function::<unsafe extern "C" fn(f32, f32)>(0x719380)(scale.0, scale.1); // SetScale
            function::<unsafe extern "C" fn(u32)>(0x719430)(rgba(255, 255, 255, 255)); // SetColor
            function::<unsafe extern "C" fn(u32)>(0x719510)(rgba(0, 0, 0, 255)); // SetDropColor
            function::<unsafe extern "C" fn(i16)>(0x719490)(STYLE_SUBTITLES); // SetFontStyle
            function::<unsafe extern "C" fn(f32)>(0x7194D0)(screen_size().0); // SetWrapx
            function::<unsafe extern "C" fn(i16)>(0x719590)(1); // SetEdge
            function::<unsafe extern "C" fn(bool)>(0x7195B0)(true); // SetProportional
            function::<unsafe extern "C" fn(bool, bool)>(0x7195C0)(false, false); // SetBackground
            function::<unsafe extern "C" fn(bool)>(0x719600)(false); // SetJustify
            function::<unsafe extern "C" fn(u8)>(0x719610)(ALIGN_LEFT); // SetOrientation

            let print = function::<unsafe extern "C" fn(f32, f32, *const c_char)>(0x71A700);
            for (i, line) in lines.iter().enumerate() {
                if let Ok(text) = CString::new(line.as_str()) {
                    print(x, y + i as f32 * line_height, text.as_ptr());
                }
            }
            // Draw what was just queued, now, while the 2D render state is set up.
            function::<unsafe extern "C" fn()>(0x719840)(); // RenderFontBuffer
        }
    }

    /// A `CRGBA` as the game passes it by value: bytes r, g, b, a.
    const fn rgba(r: u8, g: u8, b: u8, a: u8) -> u32 {
        u32::from_le_bytes([r, g, b, a])
    }
}
