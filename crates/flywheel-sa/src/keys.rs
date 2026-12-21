//! Keyboard polling for the driver's controls the game has no input for: the clutch, the gear
//! keys, the starter and the Flywheel switch. Fixed keys for now; phase 5 makes them
//! configurable.
//!
//! The keys are read with `GetAsyncKeyState`, and only while the game is the foreground window.

use core::ffi::c_void;

use flywheel_drivetrain::{Gear, ShiftRequest};

const VK_END: i32 = 0x23;
const VK_PAGE_UP: i32 = 0x21;
const VK_PAGE_DOWN: i32 = 0x22;
const VK_LSHIFT: i32 = 0xA0;
const VK_F8: i32 = 0x77;
const VK_F9: i32 = 0x78;

#[link(name = "user32")]
unsafe extern "system" {
    safe fn GetAsyncKeyState(key: i32) -> i16;
    safe fn GetForegroundWindow() -> *mut c_void;
    fn GetWindowThreadProcessId(window: *mut c_void, process: *mut u32) -> u32;
}

#[link(name = "kernel32")]
unsafe extern "system" {
    safe fn GetCurrentProcessId() -> u32;
}

/// What the keyboard says right now.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Keyboard {
    pub clutch: bool,
    pub starter: bool,
    /// Edge: pressed since the last poll.
    pub toggle: bool,
    pub shift: ShiftRequest,
}

/// Turns key states into presses.
#[derive(Debug)]
pub struct Keys {
    up: bool,
    down: bool,
    neutral: bool,
    toggle: bool,
}

impl Keys {
    pub const fn new() -> Self {
        Self {
            up: false,
            down: false,
            neutral: false,
            toggle: false,
        }
    }

    /// Reads the keys. Key presses are reported once, on the poll that sees them go down.
    pub fn poll(&mut self) -> Keyboard {
        if !game_has_focus() {
            *self = Self::new();
            return Keyboard::default();
        }
        let (up, down, neutral, toggle) = (
            down(VK_PAGE_UP),
            down(VK_PAGE_DOWN),
            down(VK_END),
            down(VK_F9),
        );
        let shift = if up && !self.up {
            ShiftRequest::Up
        } else if down && !self.down {
            ShiftRequest::Down
        } else if neutral && !self.neutral {
            ShiftRequest::Gear(Gear::Neutral)
        } else {
            ShiftRequest::None
        };
        let keyboard = Keyboard {
            clutch: self::down(VK_LSHIFT),
            starter: self::down(VK_F8),
            toggle: toggle && !self.toggle,
            shift,
        };
        *self = Self {
            up,
            down,
            neutral,
            toggle,
        };
        keyboard
    }
}

fn down(key: i32) -> bool {
    // The top bit of the result is set while the key is down.
    GetAsyncKeyState(key) < 0
}

fn game_has_focus() -> bool {
    let window = GetForegroundWindow();
    if window.is_null() {
        return false;
    }
    let mut process = 0u32;
    // SAFETY: `process` is a valid place to write the id to.
    unsafe { GetWindowThreadProcessId(window, &raw mut process) };
    process == GetCurrentProcessId()
}
