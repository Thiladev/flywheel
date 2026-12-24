//! Phase 5: the driver's controls the game has no input for, and how they are bound.
//!
//! The actions are the clutch, the gear selection and the ignition. Each is bound to any number
//! of sources: a keyboard key, or a button or axis of a joystick-class device (a wheel, pedals,
//! a shifter). The bindings live in `FlywheelSA.toml`.
//!
//! An Xbox controller is not configurable: its layout is fixed (see [`PadState`]).
//!
//! This module is pure logic: the devices are read elsewhere into a [`Snapshot`], and the
//! [`Mapper`] turns snapshots into what the simulation needs. It is tested on any host.

use std::fmt::Write as _;

use flywheel_drivetrain::{Gear, GearboxType, LeverControl, ShiftRequest};

/// A thing the driver can do besides the pedals and steering the game already handles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Action {
    /// The clutch pedal: a button (pressed or not) or an axis.
    Clutch,
    GearUp,
    GearDown,
    Neutral,
    Reverse,
    /// Direct selection of a forward gear, 1 to 6 (an H-pattern shifter).
    Gear(u8),
    /// The starter, held.
    Starter,
    /// Switch Flywheel off and on, to compare with the stock driving.
    Toggle,
    /// Switch the vehicle between an automatic and a manual gearbox.
    SwitchGearbox,
}

impl Action {
    pub const ALL: [Self; 14] = [
        Self::Clutch,
        Self::GearUp,
        Self::GearDown,
        Self::Neutral,
        Self::Reverse,
        Self::Gear(1),
        Self::Gear(2),
        Self::Gear(3),
        Self::Gear(4),
        Self::Gear(5),
        Self::Gear(6),
        Self::Starter,
        Self::Toggle,
        Self::SwitchGearbox,
    ];

    /// The name used in the configuration file.
    pub fn name(self) -> String {
        match self {
            Self::Clutch => "clutch".to_owned(),
            Self::GearUp => "gear_up".to_owned(),
            Self::GearDown => "gear_down".to_owned(),
            Self::Neutral => "neutral".to_owned(),
            Self::Reverse => "reverse".to_owned(),
            Self::Gear(n) => format!("gear_{n}"),
            Self::Starter => "starter".to_owned(),
            Self::Toggle => "toggle".to_owned(),
            Self::SwitchGearbox => "switch_gearbox".to_owned(),
        }
    }

    /// The actions that work a gearbox's control.
    pub fn for_control(control: LeverControl) -> &'static [Self] {
        match control {
            LeverControl::Clutch => &[Self::Clutch],
            LeverControl::GearUp => &[Self::GearUp],
            LeverControl::GearDown => &[Self::GearDown],
            LeverControl::Neutral => &[Self::Neutral],
            LeverControl::Reverse => &[Self::Reverse],
            LeverControl::GearNumber => &[
                Self::Gear(1),
                Self::Gear(2),
                Self::Gear(3),
                Self::Gear(4),
                Self::Gear(5),
                Self::Gear(6),
            ],
            LeverControl::Starter => &[Self::Starter],
        }
    }

    fn from_name(name: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|a| a.name() == name)
    }

    /// The gear request a press of this action makes, if it is one.
    fn shift(self) -> Option<ShiftRequest> {
        Some(match self {
            Self::GearUp => ShiftRequest::Up,
            Self::GearDown => ShiftRequest::Down,
            Self::Neutral => ShiftRequest::Gear(Gear::Neutral),
            Self::Reverse => ShiftRequest::Gear(Gear::Reverse),
            Self::Gear(n) => ShiftRequest::Gear(Gear::Forward(n)),
            _ => return None,
        })
    }
}

/// Where an action's input comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// A keyboard key, by Windows virtual key code.
    Key(u8),
    /// A button (counted from 1) of the joystick device.
    JoyButton(u8),
    /// An axis (counted from 1: X, Y, Z, R, U, V) of the joystick device. `inverted` for pedals
    /// that read high when released.
    JoyAxis { axis: u8, inverted: bool },
}

impl Source {
    /// Whether the source gives a range of values and not just pressed or not.
    pub fn is_analog(self) -> bool {
        match self {
            Self::Key(_) | Self::JoyButton(_) => false,
            Self::JoyAxis { .. } => true,
        }
    }
}

/// Everything the devices said this frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Snapshot {
    /// Pressed state for each virtual key.
    pub keys: [bool; 256],
    pub pad: Option<PadState>,
    pub joystick: Option<JoystickState>,
}

impl Default for Snapshot {
    fn default() -> Self {
        Self {
            keys: [false; 256],
            pad: None,
            joystick: None,
        }
    }
}

/// An Xbox controller's state.
///
/// The controller's layout is fixed, so that it works the same for everyone and does not
/// depend on the game's own mapping:
///
/// - clutch: hold the left bumper and squeeze the left trigger (the trigger is the pedal, and
///   the game's brake, also on the trigger, is ignored while the bumper is held);
/// - gear up and down: d-pad up and down; neutral: d-pad right; reverse: d-pad left;
/// - start the engine: Back.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PadState {
    /// The `XINPUT_GAMEPAD_*` button bits.
    pub buttons: u16,
    pub left_trigger: u8,
}

/// The controller's fixed layout as the overlay describes it, for a gearbox that uses these
/// controls: the clutch only if the gearbox has one.
pub fn pad_help(gearbox: GearboxType) -> String {
    let uses = |wanted: LeverControl| {
        gearbox
            .controls()
            .iter()
            .any(|(_, controls)| controls.contains(&wanted))
    };
    let shift_label = gearbox
        .controls()
        .iter()
        .find(|(_, controls)| controls.contains(&LeverControl::GearUp))
        .map_or("Shift", |(label, _)| *label);
    let mut parts = Vec::new();
    if uses(LeverControl::Clutch) {
        parts.push("hold LB + squeeze LT clutch".to_owned());
    }
    parts.push(format!("D-pad up/down {shift_label}, right N, left R"));
    if uses(LeverControl::Starter) {
        parts.push("Back start".to_owned());
    }
    format!("Pad: {}", parts.join("  "))
}

impl PadState {
    pub const DPAD_UP: u16 = 0x0001;
    pub const DPAD_DOWN: u16 = 0x0002;
    pub const DPAD_LEFT: u16 = 0x0004;
    pub const DPAD_RIGHT: u16 = 0x0008;
    pub const BACK: u16 = 0x0020;
    pub const LEFT_BUMPER: u16 = 0x0100;

    fn pressed(self, bit: u16) -> f64 {
        if self.buttons & bit != 0 { 1.0 } else { 0.0 }
    }

    /// Whether the clutch is the controller's: the left bumper is held.
    pub fn clutch_held(self) -> bool {
        self.buttons & Self::LEFT_BUMPER != 0
    }

    /// The pedal, 0 to 1, while the bumper is held.
    fn clutch(self) -> f64 {
        if self.clutch_held() {
            f64::from(self.left_trigger) / 255.0
        } else {
            0.0
        }
    }

    /// How much `action` is pressed on the fixed layout.
    fn level(self, action: Action) -> f64 {
        match action {
            Action::GearUp => self.pressed(Self::DPAD_UP),
            Action::GearDown => self.pressed(Self::DPAD_DOWN),
            Action::Neutral => self.pressed(Self::DPAD_RIGHT),
            Action::Reverse => self.pressed(Self::DPAD_LEFT),
            Action::Starter => self.pressed(Self::BACK),
            _ => 0.0,
        }
    }
}

/// A joystick-class device's state: a wheel, pedals, a shifter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JoystickState {
    /// X, Y, Z, R, U, V, each 0 to 1.
    pub axes: [f64; 6],
    /// Bit 0 is button 1.
    pub buttons: u32,
}

impl JoystickState {
    fn value(&self, source: Source) -> f64 {
        match source {
            Source::JoyButton(n) if (1..=32).contains(&n) => {
                if self.buttons & (1 << (n - 1)) != 0 {
                    1.0
                } else {
                    0.0
                }
            }
            Source::JoyAxis { axis, inverted } if (1..=6).contains(&axis) => {
                let v = self.axes[usize::from(axis) - 1].clamp(0.0, 1.0);
                if inverted { 1.0 - v } else { v }
            }
            _ => 0.0,
        }
    }
}

impl Snapshot {
    /// The value of `source`, 0 to 1 (0 when its device is not there).
    fn value(&self, source: Source) -> f64 {
        match source {
            Source::Key(vk) => f64::from(u8::from(self.keys[usize::from(vk)])),
            Source::JoyButton(_) | Source::JoyAxis { .. } => {
                self.joystick.map_or(0.0, |joy| joy.value(source))
            }
        }
    }
}

/// An analog source counts as pressed at this value, with a margin below to let go.
const PRESS_AT: f64 = 0.6;
const RELEASE_AT: f64 = 0.4;
/// Analog values below this are noise from a worn pedal or stick.
const DEAD_ZONE: f64 = 0.03;

/// The bindings of every action.
#[derive(Clone, Debug, PartialEq)]
pub struct Bindings {
    entries: Vec<(Action, Vec<Source>)>,
    /// The joystick device number to read (0 to 15), if any.
    pub joystick: Option<u8>,
    /// Whether the pedals work like a manual car's: the brake only brakes and the accelerator
    /// drives whichever way the gear selected goes. Off, the game's own pedal logic stays (the
    /// brake key reverses when stopped).
    pub manual_pedals: bool,
    /// The gearbox a vehicle starts with.
    pub transmission: GearboxType,
}

/// The configuration file as first written.
pub const DEFAULT_CONFIG: &str = r##"# FlywheelSA settings. Edit and restart the game.
#
# Each action is bound to a list of sources. Any of them triggers it:
#   "key:<name>"      a keyboard key: A-Z, 0-9, F1-F12, LShift, RShift, LCtrl, RCtrl, LAlt, RAlt,
#                     Space, Tab, Enter, Backspace, Insert, Delete, Home, End, PageUp, PageDown,
#                     Up, Down, Left, Right, Num0-Num9, or a virtual key code as "vk:0x41"
#   "joy:button<N>"   button N (from 1) of the joystick device, for a wheel or a shifter
#   "joy:axis<N>"     axis N (from 1: X, Y, Z, R, U, V) of the joystick device; add - to invert
#                     it, as in "joy:axis3-", for pedals that read high when released
# An empty list turns the action off.
# The clutch can be a button (pressed or not) or an axis (a pedal).
#
# An Xbox controller works without any setting here, and its layout is fixed:
#   clutch: hold LB and squeeze LT (LT alone is still the brake)
#   gear up / down: d-pad up / down, neutral: d-pad right, reverse: d-pad left
#   start the engine: Back
#
# The game keeps handling steering, accelerator, brake and handbrake with its own controls.

[input]
clutch    = ["key:LShift"]
gear_up   = ["key:PageUp"]
gear_down = ["key:PageDown"]
neutral   = ["key:End"]
reverse   = ["key:Insert"]
gear_1    = []
gear_2    = []
gear_3    = []
gear_4    = []
gear_5    = []
gear_6    = []
starter   = ["key:F8"]
toggle    = ["key:F9"]
switch_gearbox = ["key:F7"]

# The gearbox a vehicle starts with: "hydraulic_automatic" or "manual". The switch_gearbox key changes it
# for the car you are in (and stays for the next ones until the game is restarted).
# An automatic has no clutch. Its lever has reverse, neutral, drive and the 3, 2 and 1 ranges:
# gear_up / gear_down move along the ranges (down from drive is 3, then 2, then 1; a low range
# holds a gear for engine braking and waits for a safe speed), neutral and reverse go there, and
# gear_1 to gear_6 pick a range directly. The brake and accelerator work like the stock game's.
transmission = "hydraulic_automatic"

# The joystick device to read for "joy:" bindings, 0 to 15 (the first is 0), or false.
joystick = 0

# For a manual gearbox. true: like a manual car. The brake only brakes and the accelerator drives
# whichever way the selected gear goes, so reversing means selecting reverse.
# false: the game's own pedals (the brake key reverses the car when it is stopped).
# An automatic always uses the game's own pedals.
manual_pedals = true

[hud]
# The dials: the revs, gear, speed, pedals and shift lights. false turns them off.
show = true
# "bottom-right", "bottom-left", "top-right" or "top-left". The game's radar is bottom left and
# its money and weapon top right.
position = "bottom-right"
# 1 is the ordinary size, from 0.5 to 3.
scale = 1.0
# true also writes the controls and the drivetrain's numbers as text on the left.
text = false

[camera]
# The camera drops back when the car pulls, dips under braking and nods at a shift; at speed its
# view widens and the world trembles a little. 0 turns all of that off.
strength = 1.0
# Metres the chase views draw further from the car by 180 km/h, steadily with speed, 0 to 5.
distance = 2.5
# Metres the chase views sit higher than the game's, to see over the car, from 0 to 3.
# With this and strength at 0, the game's camera is left exactly as it is.
height = 0.6
# The share of it in the chase views and in the bumper view. Cinematic views are never touched.
chase = 1.0
bumper = 0.35
# Degrees the view widens by at 180 km/h, from 0 (never) to 40, most of it by 100 km/h.
# The game's own view is about 70.
fov = 18
# The tremble from about 60 km/h, and at a stall, a start and on the limiter, 0 to 3.
shake = 1.0

[sound]
# Where the engine is heard from: "outside", "engine-bay" or "cabin".
mic = "outside"

[physics]
# Experimental: its own suspension and tyres, so the car leans, dives, squats and slides
# progressively, with less grip than the game's and, at speed, steering that follows a slide.
# With false, or with Flywheel switched off (F9), the game's own physics runs.
enabled = false
# The model numbers it applies to (475 is the Sabre, 439 the Stallion); [] for every car it can.
models = [475, 439]
# Scale the tyre grip (0.3 to 3), the springs' bounce (0.5 to 2) and the dampers (0 to 3), and
# add anti-roll bars (0 to 2, as a share of the springs' own roll stiffness).
grip = 1.0
stiffness = 1.0
damping = 1.0
anti_roll = 0.0
"##;

impl Default for Bindings {
    fn default() -> Self {
        // The default file is always valid.
        Self::parse_onto(Self::empty(), DEFAULT_CONFIG).0
    }
}

impl Bindings {
    fn empty() -> Self {
        Self {
            entries: Action::ALL
                .iter()
                .map(|&action| (action, Vec::new()))
                .collect(),
            joystick: Some(0),
            manual_pedals: true,
            transmission: GearboxType::HYDRAULIC_AUTOMATIC,
        }
    }

    /// Reads the configuration text. Whatever it does not mention keeps its default (so a file
    /// from an older version still gets new actions). Anything it cannot understand is skipped
    /// and described in the second result. A file that is not valid TOML gives the defaults.
    pub fn parse(text: &str) -> (Self, Vec<String>) {
        Self::parse_onto(Self::default(), text)
    }

    fn parse_onto(base: Self, text: &str) -> (Self, Vec<String>) {
        let mut bindings = base;
        let mut warnings = Vec::new();
        let table = match text.parse::<toml::Table>() {
            Ok(table) => table,
            Err(error) => {
                // A broken file must not leave the player without any controls.
                let defaults = Self::default();
                return (
                    defaults,
                    vec![format!("not valid TOML, using the defaults: {error}")],
                );
            }
        };
        for (key, value) in &table {
            // `[hud]`, `[camera]`, `[sound]` and `[physics]` are read by their own settings.
            if ["hud", "camera", "sound", "physics"].contains(&key.as_str()) {
                continue;
            }
            if key != "input" {
                warnings.push(format!("[{key}] is not a known section"));
            } else if let Some(input) = value.as_table() {
                bindings.read_input(input, &mut warnings);
            } else {
                warnings.push("input must be a [input] section".to_owned());
            }
        }
        (bindings, warnings)
    }

    fn read_input(&mut self, input: &toml::Table, warnings: &mut Vec<String>) {
        for (key, value) in input {
            match key.to_ascii_lowercase().as_str() {
                "joystick" => match value {
                    toml::Value::Boolean(false) => self.joystick = None,
                    toml::Value::String(text) if text.eq_ignore_ascii_case("off") => {
                        self.joystick = None;
                    }
                    toml::Value::Integer(n) if (0..16).contains(n) => {
                        self.joystick = u8::try_from(*n).ok();
                    }
                    _ => warnings.push("joystick must be 0 to 15 or false".to_owned()),
                },
                "transmission" => match value.as_str().and_then(GearboxType::by_id) {
                    Some(model) => self.transmission = model,
                    None => warnings.push(format!("transmission must be {}", GearboxType::ids())),
                },
                "manual_pedals" => match value {
                    toml::Value::Boolean(on) => self.manual_pedals = *on,
                    _ => warnings.push("manual_pedals must be true or false".to_owned()),
                },
                name => {
                    let Some(action) = Action::from_name(name) else {
                        warnings.push(format!("unknown setting {key}"));
                        continue;
                    };
                    let tokens: Vec<&str> = match value {
                        toml::Value::String(token) => vec![token.as_str()],
                        toml::Value::Array(items) => {
                            let mut tokens = Vec::new();
                            for item in items {
                                match item.as_str() {
                                    Some(token) => tokens.push(token),
                                    None => warnings
                                        .push(format!("{key}: each binding must be a string")),
                                }
                            }
                            tokens
                        }
                        _ => {
                            warnings.push(format!("{key} must be a list of strings"));
                            continue;
                        }
                    };
                    let mut sources = Vec::new();
                    let had_tokens = tokens.iter().any(|t| !t.trim().is_empty());
                    for token in tokens.into_iter().map(str::trim).filter(|t| !t.is_empty()) {
                        match parse_source(token) {
                            Ok(source) => sources.push(source),
                            Err(reason) => warnings.push(format!("{key}: {token}: {reason}")),
                        }
                    }
                    // A list with nothing usable in it keeps the default; an empty list is a
                    // choice to have no binding.
                    let unusable = sources.is_empty() && had_tokens;
                    if !unusable
                        && let Some(entry) = self.entries.iter_mut().find(|(a, _)| *a == action)
                    {
                        entry.1 = sources;
                    }
                }
            }
        }
    }

    /// The sources bound to `action`.
    pub fn sources(&self, action: Action) -> &[Source] {
        self.entries
            .iter()
            .find(|(a, _)| *a == action)
            .map_or(&[], |(_, sources)| sources)
    }

    /// A short description of what is bound to `action`, for the on-screen help.
    pub fn describe(&self, action: Action) -> String {
        self.sources(action)
            .iter()
            .map(|&s| source_name(s))
            .collect::<Vec<_>>()
            .join("/")
    }
}

fn parse_source(token: &str) -> Result<Source, String> {
    let (kind, name) = token.split_once(':').ok_or("expected key: or joy:")?;
    let name = name.trim();
    match kind.trim().to_ascii_lowercase().as_str() {
        "key" => key_code(name)
            .map(Source::Key)
            .ok_or_else(|| "unknown key".to_owned()),
        "vk" => parse_number(name)
            .map(Source::Key)
            .ok_or_else(|| "not a key code".to_owned()),
        "pad" => Err("the controller layout is fixed and cannot be bound".to_owned()),
        "joy" => {
            let lower = name.to_ascii_lowercase();
            if let Some(n) = lower.strip_prefix("button") {
                n.parse::<u8>()
                    .ok()
                    .filter(|n| (1..=32).contains(n))
                    .map(Source::JoyButton)
                    .ok_or_else(|| "buttons are 1 to 32".to_owned())
            } else if let Some(n) = lower.strip_prefix("axis") {
                let (n, inverted) = n.strip_suffix('-').map_or((n, false), |n| (n, true));
                n.parse::<u8>()
                    .ok()
                    .filter(|n| (1..=6).contains(n))
                    .map(|axis| Source::JoyAxis { axis, inverted })
                    .ok_or_else(|| "axes are 1 to 6".to_owned())
            } else {
                Err("expected buttonN or axisN".to_owned())
            }
        }
        _ => Err("expected key: or joy:".to_owned()),
    }
}

fn parse_number(text: &str) -> Option<u8> {
    match text.strip_prefix("0x").or_else(|| text.strip_prefix("0X")) {
        Some(hex) => u8::from_str_radix(hex, 16).ok(),
        None => text.parse().ok(),
    }
}

const NAMED_KEYS: [(&str, u8); 26] = [
    ("backspace", 0x08),
    ("tab", 0x09),
    ("enter", 0x0D),
    ("space", 0x20),
    ("pageup", 0x21),
    ("pagedown", 0x22),
    ("end", 0x23),
    ("home", 0x24),
    ("left", 0x25),
    ("up", 0x26),
    ("right", 0x27),
    ("down", 0x28),
    ("insert", 0x2D),
    ("delete", 0x2E),
    ("lshift", 0xA0),
    ("rshift", 0xA1),
    ("lctrl", 0xA2),
    ("rctrl", 0xA3),
    ("lalt", 0xA4),
    ("ralt", 0xA5),
    ("capslock", 0x14),
    ("shift", 0x10),
    ("ctrl", 0x11),
    ("alt", 0x12),
    ("escape", 0x1B),
    ("grave", 0xC0),
];

fn key_code(name: &str) -> Option<u8> {
    let lower = name.to_ascii_lowercase();
    if let Some(&(_, code)) = NAMED_KEYS.iter().find(|(n, _)| *n == lower) {
        return Some(code);
    }
    let bytes = lower.as_bytes();
    match bytes {
        [c @ b'a'..=b'z'] => Some(c.to_ascii_uppercase()),
        [c @ b'0'..=b'9'] => Some(*c),
        _ => {
            if let Some(n) = lower.strip_prefix('f').and_then(|n| n.parse::<u8>().ok()) {
                return (1..=12).contains(&n).then(|| 0x70 + n - 1);
            }
            lower
                .strip_prefix("num")
                .and_then(|n| n.parse::<u8>().ok())
                .filter(|n| *n <= 9)
                .map(|n| 0x60 + n)
        }
    }
}

fn source_name(source: Source) -> String {
    match source {
        Source::Key(code) => {
            if let Some((name, _)) = NAMED_KEYS.iter().find(|(_, c)| *c == code) {
                let mut name = (*name).to_owned();
                // Capitalize: lshift -> LShift is not worth a table, so show "Lshift".
                name[..1].make_ascii_uppercase();
                name
            } else if code.is_ascii_uppercase() || code.is_ascii_digit() {
                char::from(code).to_string()
            } else if (0x70..=0x7B).contains(&code) {
                format!("F{}", code - 0x70 + 1)
            } else {
                format!("key {code:#04x}")
            }
        }
        Source::JoyButton(n) => format!("button {n}"),
        Source::JoyAxis { axis, inverted } => {
            let mut text = String::new();
            let _ = write!(text, "axis {axis}{}", if inverted { "-" } else { "" });
            text
        }
    }
}

/// What the simulation needs from the controls this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    /// The clutch pedal, 0 released to 1 pressed.
    pub clutch: f64,
    /// The clutch comes from an axis and should be used as it is; otherwise it is a button and
    /// the pedal is moved gradually.
    pub clutch_analog: bool,
    pub starter: bool,
    /// The gear request made by a press this frame, if any.
    pub shift: ShiftRequest,
    /// Flywheel was switched on or off this frame.
    pub toggle: bool,
    /// The driver asked to switch between an automatic and a manual gearbox this frame.
    pub switch_gearbox: bool,
    /// A controller is connected.
    pub pad_connected: bool,
    /// The controller's left bumper is held: the left trigger is the clutch, not the brake.
    pub brake_masked: bool,
}

/// Turns device snapshots into [`Frame`]s: reads analog values, and spots presses.
#[derive(Debug)]
pub struct Mapper {
    bindings: Bindings,
    /// Which of the actions with a press are currently held.
    held: Vec<(Action, bool)>,
    analog_clutch: bool,
}

impl Mapper {
    pub fn new(bindings: Bindings) -> Self {
        let held = Action::ALL.iter().map(|&action| (action, false)).collect();
        Self {
            bindings,
            held,
            analog_clutch: false,
        }
    }

    pub fn bindings(&self) -> &Bindings {
        &self.bindings
    }

    /// The joystick device number to read: only when something is bound to it, so that a player
    /// with just a keyboard and a controller never has the wheel API touched.
    pub fn joystick(&self) -> Option<u8> {
        let used = Action::ALL.iter().any(|&action| {
            self.bindings
                .sources(action)
                .iter()
                .any(|s| matches!(s, Source::JoyButton(_) | Source::JoyAxis { .. }))
        });
        if used { self.bindings.joystick } else { None }
    }

    /// Reads one frame's snapshot.
    pub fn frame(&mut self, snapshot: &Snapshot) -> Frame {
        let mut frame = Frame::default();

        // The clutch: the strongest source wins, and an axis is used as it is.
        let mut value = 0.0f64;
        let mut from_analog = false;
        if let Some(pad) = snapshot.pad {
            frame.pad_connected = true;
            frame.brake_masked = pad.clutch_held();
            let v = pad.clutch();
            if v >= DEAD_ZONE {
                value = v;
            }
            // With the bumper held the trigger is the pedal, at any value.
            from_analog = pad.clutch_held();
        }
        for &source in self.bindings.sources(Action::Clutch) {
            let mut v = snapshot.value(source);
            if source.is_analog() {
                v = if v < DEAD_ZONE { 0.0 } else { v };
            }
            if v > value {
                value = v;
                from_analog = source.is_analog();
            }
        }
        if value > 0.0 {
            self.analog_clutch = from_analog;
        }
        frame.clutch = value.clamp(0.0, 1.0);
        frame.clutch_analog = self.analog_clutch;

        for index in 0..self.held.len() {
            let action = self.held[index].0;
            if action == Action::Clutch {
                continue;
            }
            let was = self.held[index].1;
            let level = self
                .bindings
                .sources(action)
                .iter()
                .map(|&source| snapshot.value(source))
                .fold(snapshot.pad.map_or(0.0, |pad| pad.level(action)), f64::max);
            let is = if was {
                level > RELEASE_AT
            } else {
                level >= PRESS_AT
            };
            self.held[index].1 = is;
            match action {
                Action::Starter => frame.starter = is,
                Action::Toggle => frame.toggle = is && !was,
                Action::SwitchGearbox => frame.switch_gearbox = is && !was,
                _ => {
                    if is
                        && !was
                        && frame.shift == ShiftRequest::None
                        && let Some(request) = action.shift()
                    {
                        frame.shift = request;
                    }
                }
            }
        }
        frame
    }

    /// Forgets which actions are held, for when the game loses focus.
    pub fn release_all(&mut self) {
        for entry in &mut self.held {
            entry.1 = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(snapshot: &mut Snapshot, name: &str, down: bool) {
        snapshot.keys[usize::from(key_code(name).unwrap())] = down;
    }

    #[test]
    fn the_default_file_parses_without_a_complaint() {
        let (bindings, warnings) = Bindings::parse(DEFAULT_CONFIG);
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(bindings.joystick, Some(0));
        assert!(bindings.manual_pedals);
        assert_eq!(bindings.sources(Action::Clutch), [Source::Key(0xA0)]);
        assert_eq!(bindings.sources(Action::Toggle), [Source::Key(0x78)]);
        assert!(bindings.sources(Action::Gear(3)).is_empty());
        assert_eq!(bindings, Bindings::default());

        let (physics, warnings) = crate::chassis::PhysicsSettings::parse(DEFAULT_CONFIG);
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(physics, crate::chassis::PhysicsSettings::default());
    }

    #[test]
    fn it_reads_every_kind_of_source() {
        let (bindings, warnings) = Bindings::parse(
            r#"[input]
            clutch = ["joy:axis3-", "key:vk:0x41"]
            gear_1 = ["joy:button7"]
            gear_2 = ["key:Num2", "joy:axis1", "key:F5"]
            gear_3 = "joy:button32"
            "#,
        );
        // `key:vk:0x41` is not valid: the vk: prefix stands alone.
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert_eq!(
            bindings.sources(Action::Clutch),
            [Source::JoyAxis {
                axis: 3,
                inverted: true
            }]
        );
        assert_eq!(bindings.sources(Action::Gear(1)), [Source::JoyButton(7)]);
        assert_eq!(
            bindings.sources(Action::Gear(2)),
            [
                Source::Key(0x62),
                Source::JoyAxis {
                    axis: 1,
                    inverted: false
                },
                Source::Key(0x74)
            ]
        );
        assert_eq!(bindings.sources(Action::Gear(3)), [Source::JoyButton(32)]);
        let (bindings, warnings) = Bindings::parse("[input]\nneutral = [\"vk:0x2F\"]\n");
        assert!(warnings.is_empty());
        assert_eq!(bindings.sources(Action::Neutral), [Source::Key(0x2F)]);
    }

    #[test]
    fn mistakes_are_reported_and_skipped() {
        let (bindings, warnings) = Bindings::parse(
            r#"clutch = ["key:A"]
            [input]
            clutch = ["key:Nope", "pad:lt", "joy:axis2", "wheel:3"]
            gears = ["key:B"]
            joystick = 40
            manual_pedals = "maybe"
            gear_down = 3
            gear_up = ["key:PageUp"]
            "#,
        );
        assert_eq!(warnings.len(), 8, "{warnings:?}");
        assert!(warnings.iter().any(|w| w.contains("fixed")), "{warnings:?}");
        // What was fine still works.
        assert_eq!(
            bindings.sources(Action::Clutch),
            [Source::JoyAxis {
                axis: 2,
                inverted: false
            }]
        );
        assert_eq!(bindings.sources(Action::GearUp), [Source::Key(0x21)]);
        // A setting that could not be read keeps its default.
        assert_eq!(bindings.sources(Action::GearDown), [Source::Key(0x22)]);
        assert_eq!(bindings.joystick, Some(0));
    }

    #[test]
    fn the_joystick_and_pedal_settings_read_back() {
        let (bindings, warnings) =
            Bindings::parse("[input]\njoystick = false\nmanual_pedals = false\n");
        assert!(warnings.is_empty());
        assert_eq!(bindings.joystick, None);
        assert!(!bindings.manual_pedals);
        let (bindings, _) = Bindings::parse("[input]\njoystick = 3\n");
        assert_eq!(bindings.joystick, Some(3));
    }

    #[test]
    fn the_transmission_setting_and_the_switch_key() {
        let bindings = Bindings::default();
        assert_eq!(bindings.transmission, GearboxType::HYDRAULIC_AUTOMATIC);
        assert_eq!(bindings.sources(Action::SwitchGearbox), [Source::Key(0x76)]);
        let (bindings, warnings) = Bindings::parse("[input]\ntransmission = \"Manual\"\n");
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(bindings.transmission, GearboxType::MANUAL);
        let (bindings, warnings) = Bindings::parse("[input]\ntransmission = \"cvt\"\n");
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert_eq!(bindings.transmission, GearboxType::HYDRAULIC_AUTOMATIC);
        let mut mapper = Mapper::new(Bindings::default());
        let mut snapshot = Snapshot::default();
        key(&mut snapshot, "F7", true);
        assert!(mapper.frame(&snapshot).switch_gearbox);
        assert!(!mapper.frame(&snapshot).switch_gearbox);
    }

    #[test]
    fn comments_and_case_are_ignored() {
        let (bindings, warnings) =
            Bindings::parse("# a comment\n[input]\nGear_Up = [\"KEY:pageup\"]  # inline\n");
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(bindings.sources(Action::GearUp), [Source::Key(0x21)]);
    }

    #[test]
    fn a_file_that_is_not_toml_gives_the_defaults_and_one_complaint() {
        let (bindings, warnings) = Bindings::parse("[input]\nclutch = key:LShift\n");
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(warnings[0].contains("line 2"), "{warnings:?}");
        assert_eq!(bindings, Bindings::default());
    }

    #[test]
    fn the_joystick_is_only_read_when_something_is_bound_to_it() {
        let mapper = Mapper::new(Bindings::default());
        assert_eq!(mapper.joystick(), None);
        let (bindings, _) = Bindings::parse("[input]\ngear_1 = [\"joy:button1\"]\njoystick = 2\n");
        assert_eq!(Mapper::new(bindings).joystick(), Some(2));
        let (bindings, _) = Bindings::parse("[input]\njoystick = 2\n");
        assert_eq!(Mapper::new(bindings).joystick(), None);
    }

    #[test]
    fn a_press_is_reported_once() {
        let mut mapper = Mapper::new(Bindings::default());
        let mut snapshot = Snapshot::default();
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::None);

        key(&mut snapshot, "PageUp", true);
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::Up);
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::None);
        key(&mut snapshot, "PageUp", false);
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::None);
        key(&mut snapshot, "PageUp", true);
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::Up);

        key(&mut snapshot, "PageUp", false);
        mapper.frame(&snapshot);
        key(&mut snapshot, "End", true);
        assert_eq!(
            mapper.frame(&snapshot).shift,
            ShiftRequest::Gear(Gear::Neutral)
        );
        key(&mut snapshot, "End", false);
        mapper.frame(&snapshot);
        key(&mut snapshot, "Insert", true);
        assert_eq!(
            mapper.frame(&snapshot).shift,
            ShiftRequest::Gear(Gear::Reverse)
        );
    }

    #[test]
    fn the_starter_is_held_and_the_toggle_is_a_press() {
        let mut mapper = Mapper::new(Bindings::default());
        let mut snapshot = Snapshot::default();
        key(&mut snapshot, "F8", true);
        assert!(mapper.frame(&snapshot).starter);
        assert!(mapper.frame(&snapshot).starter);
        key(&mut snapshot, "F8", false);
        assert!(!mapper.frame(&snapshot).starter);

        key(&mut snapshot, "F9", true);
        assert!(mapper.frame(&snapshot).toggle);
        assert!(!mapper.frame(&snapshot).toggle);
    }

    #[test]
    fn a_shifter_selects_gears_directly() {
        let (bindings, _) = Bindings::parse(
            "[input]\ngear_1 = [\"joy:button1\"]\ngear_2 = [\"joy:button2\"]\ngear_5 = [\"joy:button5\"]\nreverse = [\"joy:button7\"]\n",
        );
        let mut mapper = Mapper::new(bindings);
        let mut snapshot = Snapshot {
            joystick: Some(JoystickState::default()),
            ..Snapshot::default()
        };
        let press = |snapshot: &mut Snapshot, bits: u32| {
            snapshot.joystick = Some(JoystickState {
                buttons: bits,
                ..JoystickState::default()
            });
        };
        press(&mut snapshot, 1 << 4);
        assert_eq!(
            mapper.frame(&snapshot).shift,
            ShiftRequest::Gear(Gear::Forward(5))
        );
        press(&mut snapshot, 0);
        mapper.frame(&snapshot);
        press(&mut snapshot, 1 << 1);
        assert_eq!(
            mapper.frame(&snapshot).shift,
            ShiftRequest::Gear(Gear::Forward(2))
        );
        press(&mut snapshot, 1 << 6);
        assert_eq!(
            mapper.frame(&snapshot).shift,
            ShiftRequest::Gear(Gear::Reverse)
        );
    }

    #[test]
    fn a_pedal_axis_gives_the_clutch_as_it_is() {
        let (bindings, _) = Bindings::parse("[input]\nclutch = [\"joy:axis3-\", \"key:LShift\"]\n");
        let mut mapper = Mapper::new(bindings);
        let pedal = |value: f64| Snapshot {
            joystick: Some(JoystickState {
                axes: [0.5, 0.5, value, 0.5, 0.5, 0.5],
                buttons: 0,
            }),
            ..Snapshot::default()
        };
        // Reads high when released, so inverted: released is 0.
        let frame = mapper.frame(&pedal(1.0));
        assert_eq!(frame.clutch, 0.0);
        let frame = mapper.frame(&pedal(0.6));
        assert!((frame.clutch - 0.4).abs() < 1e-9);
        assert!(frame.clutch_analog);
        let frame = mapper.frame(&pedal(0.0));
        assert_eq!(frame.clutch, 1.0);
        assert!(frame.clutch_analog);
        // A little noise at rest is ignored.
        let frame = mapper.frame(&pedal(0.985));
        assert_eq!(frame.clutch, 0.0);
    }

    #[test]
    fn a_clutch_key_is_a_button_and_the_stronger_source_wins() {
        let (bindings, _) = Bindings::parse("[input]\nclutch = [\"key:LShift\", \"joy:axis3\"]\n");
        let mut mapper = Mapper::new(bindings);
        let mut snapshot = Snapshot::default();
        key(&mut snapshot, "LShift", true);
        let frame = mapper.frame(&snapshot);
        assert_eq!(frame.clutch, 1.0);
        assert!(!frame.clutch_analog);

        // The pedal half way: the key is stronger.
        let pedal = |raw: u8| {
            Some(JoystickState {
                axes: [0.5, 0.5, f64::from(raw) / 255.0, 0.5, 0.5, 0.5],
                buttons: 0,
            })
        };
        snapshot.joystick = pedal(128);
        assert_eq!(mapper.frame(&snapshot).clutch, 1.0);
        // Key released: the pedal alone, as an analog value.
        key(&mut snapshot, "LShift", false);
        let frame = mapper.frame(&snapshot);
        assert!((frame.clutch - 128.0 / 255.0).abs() < 1e-9);
        assert!(frame.clutch_analog);
        // Pedal let go: zero, still in analog mode so it does not creep.
        snapshot.joystick = pedal(0);
        let frame = mapper.frame(&snapshot);
        assert_eq!(frame.clutch, 0.0);
    }

    #[test]
    fn the_controller_layout_is_fixed_and_works_without_any_binding() {
        let mut mapper = Mapper::new(Bindings::default());
        let pad = |buttons: u16, left_trigger: u8| Snapshot {
            pad: Some(PadState {
                buttons,
                left_trigger,
            }),
            ..Snapshot::default()
        };
        let shifts = [
            (PadState::DPAD_UP, ShiftRequest::Up),
            (PadState::DPAD_DOWN, ShiftRequest::Down),
            (PadState::DPAD_RIGHT, ShiftRequest::Gear(Gear::Neutral)),
            (PadState::DPAD_LEFT, ShiftRequest::Gear(Gear::Reverse)),
        ];
        for (button, request) in shifts {
            assert_eq!(mapper.frame(&pad(button, 0)).shift, request);
            // Held: not a second press.
            assert_eq!(mapper.frame(&pad(button, 0)).shift, ShiftRequest::None);
            mapper.frame(&pad(0, 0));
        }
        assert!(mapper.frame(&pad(PadState::BACK, 0)).starter);
        assert!(!mapper.frame(&pad(0, 0)).starter);
    }

    #[test]
    fn the_controller_clutch_is_the_trigger_while_the_bumper_is_held() {
        let mut mapper = Mapper::new(Bindings::default());
        let pad = |buttons: u16, left_trigger: u8| Snapshot {
            pad: Some(PadState {
                buttons,
                left_trigger,
            }),
            ..Snapshot::default()
        };
        // The trigger alone is the brake: no clutch, and the brake is left to the game.
        let frame = mapper.frame(&pad(0, 255));
        assert_eq!(frame.clutch, 0.0);
        assert!(!frame.brake_masked);
        // With the bumper it is the pedal, and the brake is ignored.
        let frame = mapper.frame(&pad(PadState::LEFT_BUMPER, 128));
        assert!((frame.clutch - 128.0 / 255.0).abs() < 1e-9);
        assert!(frame.clutch_analog);
        assert!(frame.brake_masked);
        assert_eq!(mapper.frame(&pad(PadState::LEFT_BUMPER, 255)).clutch, 1.0);
        // Easing off the trigger lets the clutch out, and it reaches zero.
        let frame = mapper.frame(&pad(PadState::LEFT_BUMPER, 0));
        assert_eq!(frame.clutch, 0.0);
        assert!(frame.brake_masked);
        // Let go of the bumper: the trigger is the brake again.
        let frame = mapper.frame(&pad(0, 200));
        assert_eq!(frame.clutch, 0.0);
        assert!(!frame.brake_masked);
        assert!(frame.pad_connected);
        assert!(!mapper.frame(&Snapshot::default()).pad_connected);
    }

    #[test]
    fn a_controller_cannot_be_bound_in_the_file() {
        let (bindings, warnings) = Bindings::parse("[input]\ngear_up = [\"pad:rb\"]\n");
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert_eq!(bindings.sources(Action::GearUp), [Source::Key(0x21)]);
    }

    #[test]
    fn what_a_file_leaves_out_keeps_its_default() {
        // A file written before the gearbox switch existed.
        let (bindings, warnings) = Bindings::parse("[input]\nstarter = [\"key:F5\"]\n");
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(bindings.sources(Action::Starter), [Source::Key(0x74)]);
        assert_eq!(bindings.sources(Action::SwitchGearbox), [Source::Key(0x76)]);
        assert_eq!(bindings.sources(Action::Clutch), [Source::Key(0xA0)]);
        // An empty list is a choice, not an omission.
        let (bindings, _) = Bindings::parse("[input]\nclutch = []\n");
        assert!(bindings.sources(Action::Clutch).is_empty());
    }

    #[test]
    fn sources_on_a_missing_device_read_as_zero() {
        let mut mapper = Mapper::new(Bindings::default());
        let frame = mapper.frame(&Snapshot::default());
        assert_eq!(frame, Frame::default());
    }

    #[test]
    fn letting_go_of_everything_forgets_the_held_buttons() {
        let mut mapper = Mapper::new(Bindings::default());
        let mut snapshot = Snapshot::default();
        key(&mut snapshot, "PageUp", true);
        mapper.frame(&snapshot);
        mapper.release_all();
        // Still down after a focus change: counts as a new press.
        assert_eq!(mapper.frame(&snapshot).shift, ShiftRequest::Up);
    }

    #[test]
    fn the_help_text_names_the_bindings() {
        let bindings = Bindings::default();
        assert_eq!(bindings.describe(Action::Clutch), "Lshift");
        assert_eq!(bindings.describe(Action::Toggle), "F9");
        assert_eq!(bindings.describe(Action::Gear(1)), "");
    }
}
