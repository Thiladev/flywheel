//! Reading the keyboard, an Xbox controller and a joystick-class device (a wheel, pedals, a
//! shifter) into a [`Snapshot`] of the bindings' sources.
//!
//! The keyboard goes through `GetAsyncKeyState`, the controller through XInput (loaded when
//! first needed, from whichever of its DLLs the system has) and the other device through the
//! `winmm` joystick interface. Everything is read only while the game is the foreground window.

use core::ffi::{CStr, c_void};
use std::time::{Duration, Instant};

use crate::input::{JoystickState, PadState, Snapshot};

/// How often to look again for a device that is not there.
const RETRY_AFTER: Duration = Duration::from_secs(2);

#[link(name = "user32")]
unsafe extern "system" {
    safe fn GetAsyncKeyState(key: i32) -> i16;
    safe fn GetForegroundWindow() -> *mut c_void;
    fn GetWindowThreadProcessId(window: *mut c_void, process: *mut u32) -> u32;
}

#[link(name = "kernel32")]
unsafe extern "system" {
    safe fn GetCurrentProcessId() -> u32;
    fn LoadLibraryA(name: *const u8) -> *mut c_void;
    fn GetProcAddress(module: *mut c_void, name: *const u8) -> *mut c_void;
}

#[link(name = "winmm")]
unsafe extern "system" {
    fn joyGetPosEx(id: u32, info: *mut JoyInfoEx) -> u32;
}

/// `JOYINFOEX`.
#[repr(C)]
struct JoyInfoEx {
    size: u32,
    flags: u32,
    axes: [u32; 6],
    buttons: u32,
    button_number: u32,
    pov: u32,
    reserved: [u32; 2],
}

/// `XINPUT_STATE`.
#[repr(C)]
#[derive(Default)]
struct XInputState {
    packet: u32,
    buttons: u16,
    left_trigger: u8,
    right_trigger: u8,
    left_x: i16,
    left_y: i16,
    right_x: i16,
    right_y: i16,
}

type XInputGetState = unsafe extern "system" fn(u32, *mut XInputState) -> u32;

const JOY_RETURNALL: u32 = 0xFF;
const ERROR_SUCCESS: u32 = 0;
/// The highest value the winmm axes report.
const JOY_AXIS_MAX: f64 = 65535.0;

pub struct Devices {
    xinput: Option<Option<XInputGetState>>,
    pad_retry: Option<Instant>,
    joystick_retry: Option<Instant>,
}

impl Devices {
    pub const fn new() -> Self {
        Self {
            xinput: None,
            pad_retry: None,
            joystick_retry: None,
        }
    }

    /// Whether the game is the foreground window. Nothing is read otherwise.
    pub fn game_has_focus() -> bool {
        let window = GetForegroundWindow();
        if window.is_null() {
            return false;
        }
        let mut process = 0u32;
        // SAFETY: `process` is a valid place to write the id to.
        unsafe { GetWindowThreadProcessId(window, &raw mut process) };
        process == GetCurrentProcessId()
    }

    /// Reads the devices. `joystick` is the winmm device number to read, if any.
    pub fn poll(&mut self, joystick: Option<u8>) -> Snapshot {
        let mut snapshot = Snapshot::default();
        for (code, down) in snapshot.keys.iter_mut().enumerate().skip(8).take(247) {
            *down = GetAsyncKeyState(code as i32) < 0;
        }
        snapshot.pad = self.read_pad();
        snapshot.joystick = joystick.and_then(|id| self.read_joystick(id));
        snapshot
    }

    fn read_pad(&mut self) -> Option<PadState> {
        let get_state = *self.xinput.get_or_insert_with(load_xinput);
        let get_state = get_state?;
        if self.pad_retry.is_some_and(|at| Instant::now() < at) {
            return None;
        }
        let mut state = XInputState::default();
        // SAFETY: `get_state` is XInputGetState, and `state` is its XINPUT_STATE.
        let result = unsafe { get_state(0, &raw mut state) };
        if result != ERROR_SUCCESS {
            self.pad_retry = Some(Instant::now() + RETRY_AFTER);
            return None;
        }
        self.pad_retry = None;
        Some(PadState {
            buttons: state.buttons,
            left_trigger: state.left_trigger,
        })
    }

    fn read_joystick(&mut self, id: u8) -> Option<JoystickState> {
        if self.joystick_retry.is_some_and(|at| Instant::now() < at) {
            return None;
        }
        let mut info = JoyInfoEx {
            size: size_of::<JoyInfoEx>() as u32,
            flags: JOY_RETURNALL,
            axes: [0; 6],
            buttons: 0,
            button_number: 0,
            pov: 0,
            reserved: [0; 2],
        };
        // SAFETY: `info` is a JOYINFOEX with its size set.
        let result = unsafe { joyGetPosEx(u32::from(id), &raw mut info) };
        if result != ERROR_SUCCESS {
            self.joystick_retry = Some(Instant::now() + RETRY_AFTER);
            return None;
        }
        self.joystick_retry = None;
        Some(JoystickState {
            axes: info.axes.map(|raw| f64::from(raw) / JOY_AXIS_MAX),
            buttons: info.buttons,
        })
    }
}

/// `XInputGetState` from the first of the XInput DLLs that has it.
fn load_xinput() -> Option<XInputGetState> {
    for dll in [c"xinput1_4.dll", c"xinput1_3.dll", c"xinput9_1_0.dll"] {
        // SAFETY: a NUL-terminated name; loading a system DLL.
        let module = unsafe { LoadLibraryA(CStr::as_ptr(dll).cast()) };
        if module.is_null() {
            continue;
        }
        // SAFETY: a NUL-terminated export name.
        let function = unsafe { GetProcAddress(module, c"XInputGetState".as_ptr().cast()) };
        if !function.is_null() {
            // SAFETY: XInputGetState has exactly this signature.
            return Some(unsafe { core::mem::transmute::<*mut c_void, XInputGetState>(function) });
        }
    }
    None
}
