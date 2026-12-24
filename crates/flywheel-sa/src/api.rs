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

/// The game's gravity, metres per 1/50 s per 1/50 s: 0.008 unless something changes it.
pub fn gravity() -> f32 {
    // SAFETY: a float constant in the exe's data.
    unsafe { ptr::read_volatile(0x863984 as *const f32) }
}

/// `g_surfaceInfos`.
const SURFACE_INFOS: usize = 0xB79538;

/// `SurfaceInfos_c::GetAdhesiveLimit`: the grip between the two surfaces of a `CColPoint`, 4.5
/// for a wheel on a road.
///
/// # Safety
/// `col_point` must point at a `CColPoint`.
pub unsafe fn adhesive_limit(col_point: *const u8) -> f32 {
    // SAFETY: thiscall with one argument on the stack, which is fastcall with an unused EDX.
    unsafe {
        function::<unsafe extern "fastcall" fn(usize, usize, *const u8) -> f32>(0x55EB50)(
            SURFACE_INFOS,
            0,
            col_point,
        )
    }
}

/// `SurfaceInfos_c::GetWetMultiplier`: what the weather makes of the grip on `surface`.
pub fn wet_multiplier(surface: u8) -> f32 {
    // SAFETY: as above; every byte is a surface number the table holds.
    unsafe {
        function::<unsafe extern "fastcall" fn(usize, usize, u32) -> f32>(0x55E600)(
            SURFACE_INFOS,
            0,
            surface.into(),
        )
    }
}

/// `SurfaceInfos_c::GetAdhesionGroup`: rubber 0, hard 1, road 2, loose 3, sand 4, wet 5.
pub fn adhesion_group(surface: u8) -> u8 {
    // SAFETY: as above.
    unsafe {
        function::<unsafe extern "fastcall" fn(usize, usize, u32) -> u8>(0x55E5C0)(
            SURFACE_INFOS,
            0,
            surface.into(),
        )
    }
}

/// `CPhysical::GetSpeed`: how the point of `entity` at `from_position`, from its position,
/// moves, game units per time step.
///
/// # Safety
/// `entity` must be a live `CPhysical`.
pub unsafe fn speed_at(entity: *const Vehicle, from_position: [f32; 3]) -> [f32; 3] {
    const GET_SPEED: usize = 0x542CE0;
    type GetSpeed = unsafe extern "fastcall" fn(
        *const Vehicle,
        usize,
        *mut [f32; 3],
        f32,
        f32,
        f32,
    ) -> *mut [f32; 3];
    let mut speed = [0.0; 3];
    let [x, y, z] = from_position;
    // SAFETY: thiscall returning a `CVector` through its first stack argument, which is
    // fastcall with an unused EDX; the caller promises the entity.
    unsafe {
        function::<GetSpeed>(GET_SPEED)(entity, 0, &mut speed, x, y, z);
    }
    speed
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

/// Whether a cutscene or another widescreen view is on (`TheCamera.m_bWideScreenOn`).
pub fn widescreen() -> bool {
    // SAFETY: a byte-sized flag in the exe's data.
    unsafe { ptr::read(0xB6F065 as *const u8) != 0 }
}

/// Whether the game is paused (`CTimer::m_CodePause` and `m_UserPause`).
pub fn paused() -> bool {
    // SAFETY: byte-sized flags in the exe's data.
    unsafe { ptr::read(0xB7CB48 as *const u8) != 0 || ptr::read(0xB7CB49 as *const u8) != 0 }
}

/// Whether the game is showing its own HUD: not in a cutscene or other widescreen view, and not
/// turned off in the options or by a mission script.
pub fn hud_visible() -> bool {
    /// `FrontEndMenuManager.m_bHudOn`.
    const HUD_ON: usize = 0xBA6769;
    /// `CTheScripts::bDisplayHud`.
    const SCRIPT_DISPLAY_HUD: usize = 0xA444A0;
    // SAFETY: byte-sized flags in the exe's data.
    unsafe {
        !widescreen()
            && ptr::read(HUD_ON as *const u8) != 0
            && ptr::read(SCRIPT_DISPLAY_HUD as *const u8) != 0
    }
}

/// Fills a four-sided shape whose corners (pixels) go around it, in the colour `r, g, b, a`.
/// Only while the game is drawing its 2D, as in `CHud::Draw`.
pub fn draw_quad(corners: [(f32, f32); 4], color: [u8; 4]) {
    /// `CSprite2d::Draw2DPolygon`.
    const DRAW_2D_POLYGON: usize = 0x7285B0;
    type Draw = unsafe extern "C" fn(f32, f32, f32, f32, f32, f32, f32, f32, *const [u8; 4]);
    let [a, mut b, c, mut d] = corners;
    // The game draws the fan of its third, fourth, second and first points, which has to turn
    // anticlockwise on the screen (a negative area, with y down) not to be culled.
    let area: f32 = (0..4)
        .map(|i| {
            let ((x0, y0), (x1, y1)) = (corners[i], corners[(i + 1) % 4]);
            x0 * y1 - x1 * y0
        })
        .sum();
    if area > 0.0 {
        core::mem::swap(&mut b, &mut d);
    }
    // SAFETY: cdecl, eight floats and a pointer to a `CRGBA` (bytes r, g, b, a), which lives
    // until the call returns.
    unsafe {
        function::<Draw>(DRAW_2D_POLYGON)(d.0, d.1, c.0, c.1, a.0, a.1, b.0, b.1, &color);
    }
}

/// `CFont`, the game's text renderer.
pub mod font {
    use super::*;

    /// `eFontAlignment`.
    const ALIGN_CENTRE: u8 = 0;
    const ALIGN_LEFT: u8 = 1;
    const ALIGN_RIGHT: u8 = 2;
    /// `eFontStyle`.
    pub const SUBTITLES: i16 = 1;
    pub const PRICEDOWN: i16 = 3;

    /// Where the text is, against the position it is printed at.
    #[derive(Clone, Copy)]
    pub enum Align {
        Left,
        Centre,
        Right,
    }

    /// How text looks.
    #[derive(Clone, Copy)]
    pub struct Style {
        /// The glyph scale in pixels.
        pub scale: (f32, f32),
        /// `r, g, b, a`, outlined in black of the same opacity.
        pub color: [u8; 4],
        pub font: i16,
        pub align: Align,
    }

    fn set(style: Style) {
        let [r, g, b, a] = style.color;
        let width = screen_size().0;
        // SAFETY: all of these are cdecl `CFont` functions with the signatures from plugin-sdk.
        unsafe {
            function::<unsafe extern "C" fn(f32, f32)>(0x719380)(style.scale.0, style.scale.1); // SetScale
            function::<unsafe extern "C" fn(u32)>(0x719430)(rgba(r, g, b, a)); // SetColor
            function::<unsafe extern "C" fn(u32)>(0x719510)(rgba(0, 0, 0, a)); // SetDropColor
            function::<unsafe extern "C" fn(i16)>(0x719490)(style.font); // SetFontStyle
            function::<unsafe extern "C" fn(f32)>(0x7194D0)(width); // SetWrapx
            function::<unsafe extern "C" fn(f32)>(0x7194E0)(width); // SetCentreSize
            function::<unsafe extern "C" fn(f32)>(0x7194F0)(0.0); // SetRightJustifyWrap
            function::<unsafe extern "C" fn(i16)>(0x719590)(1); // SetEdge
            function::<unsafe extern "C" fn(bool)>(0x7195B0)(true); // SetProportional
            function::<unsafe extern "C" fn(bool, bool)>(0x7195C0)(false, false); // SetBackground
            function::<unsafe extern "C" fn(bool)>(0x719600)(false); // SetJustify
            function::<unsafe extern "C" fn(u8)>(0x719610)(match style.align {
                Align::Left => ALIGN_LEFT,
                Align::Centre => ALIGN_CENTRE,
                Align::Right => ALIGN_RIGHT,
            }); // SetOrientation
        }
    }

    fn queue(text: &str, x: f32, y: f32) {
        // The game reads `~` as a formatting code.
        if let Ok(text) = CString::new(text.replace('~', "-")) {
            // SAFETY: cdecl `CFont::PrintString` with a null-terminated string.
            unsafe {
                function::<unsafe extern "C" fn(f32, f32, *const c_char)>(0x71A700)(
                    x,
                    y,
                    text.as_ptr(),
                );
            }
        }
    }

    /// Draw what was queued, now, while the 2D render state is set up.
    fn flush() {
        // SAFETY: cdecl `CFont::RenderFontBuffer`.
        unsafe { function::<unsafe extern "C" fn()>(0x719840)() }
    }

    /// Print one line of plain ASCII text at `x`, `y` (pixels, the top of the letters).
    pub fn print(text: &str, x: f32, y: f32, style: Style) {
        set(style);
        queue(text, x, y);
        flush();
    }

    /// Print lines of plain ASCII text top to bottom, starting at `x`, `y` (pixels).
    /// `scale` is the glyph scale in pixels, `line_height` the step between lines.
    pub fn print_lines(lines: &[String], x: f32, y: f32, scale: (f32, f32), line_height: f32) {
        set(Style {
            scale,
            color: [255; 4],
            font: SUBTITLES,
            align: Align::Left,
        });
        for (i, line) in lines.iter().enumerate() {
            queue(line, x, y + i as f32 * line_height);
        }
        flush();
    }

    /// A `CRGBA` as the game passes it by value: bytes r, g, b, a.
    const fn rgba(r: u8, g: u8, b: u8, a: u8) -> u32 {
        u32::from_le_bytes([r, g, b, a])
    }
}
