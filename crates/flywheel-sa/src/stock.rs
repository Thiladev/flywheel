//! Observing the stock drivetrain (phase 2): what the game's own transmission does for the
//! player's car, as log lines and overlay text.
//!
//! Pure logic with no game memory access, so it is unit-tested on any host. The hooks feed
//! it samples; it decides what gets logged and shown.

/// Log one sample every this many game frames (10 per second at 50 fps).
pub const LOG_EVERY_FRAMES: u32 = 5;
/// Frames in a vehicle before concluding whether the drive hook fires for it.
const VERDICT_AFTER_FRAMES: u32 = 100;
/// The drive hook counts as firing if it ran within this many frames.
const FIRING_WITHIN_FRAMES: u32 = 5;
/// Game units are metres per 1/50 s.
const UNITS_TO_MS: f32 = 50.0;

/// Stock handling values of the player's current vehicle. Raw, as the game stores them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleInfo {
    pub model: i16,
    pub mass: f32,
    pub drag_mult: f32,
    /// `CPhysical::m_fVelocityFrequency`.
    pub velocity_frequency: f32,
    /// `tHandlingData::m_fBrakeDeceleration`.
    pub brake_deceleration: f32,
    /// `cTransmission::m_nHandlingFlags`: the 1G/2G boost bits and others.
    pub handling_flags: u32,
    pub gear_count: u8,
    /// `F`, `R` or `4`.
    pub drive_type: u8,
    /// `P`, `D` or `E`.
    pub engine_type: u8,
    pub engine_acceleration: f32,
    pub engine_inertia: f32,
    pub max_velocity: f32,
    /// Per gear (0 is reverse): max velocity, change-up velocity, change-down velocity.
    /// In game units, like velocities.
    pub gears: [[f32; 3]; 6],
}

/// One call of `CalculateDriveAcceleration` for the player's car.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Game frame counter.
    pub frame: u32,
    /// `CTimer::ms_fTimeStep`: 1.0 at 50 fps.
    pub timestep: f32,
    pub gas: f32,
    pub brake: f32,
    pub gear: u8,
    pub gear_change_count: f32,
    /// `CVehicle::m_fSteerAngle`.
    pub steer: f32,
    /// Yaw rate (`m_vecTurnSpeed.z`).
    pub yaw_rate: f32,
    pub handbrake: bool,
    /// Forward velocity in game units (metres per 1/50 s).
    pub velocity: f32,
    /// What the stock transmission returned: a velocity change for this step.
    pub returned: f32,
}

impl Sample {
    pub fn speed_kmh(&self) -> f32 {
        self.velocity * UNITS_TO_MS * 3.6
    }
}

#[derive(Debug)]
pub struct Tracker {
    /// The player's car the last sample was for (0 = none yet).
    car: usize,
    info: Option<VehicleInfo>,
    last: Option<Sample>,
    /// The sample of the last log line.
    logged: Option<Sample>,
    /// Mean acceleration in m/s² over the interval between the last two log lines.
    accel: Option<f32>,

    /// The vehicle the player is in now, as seen by the per-frame tick.
    watch_car: usize,
    watch_model: i16,
    watch_since: u32,
    verdict_given: bool,
    /// The last time the drive hook ran for the player's car.
    hook_car: usize,
    hook_frame: u32,
}

impl Default for Tracker {
    fn default() -> Self {
        Self::new()
    }
}

impl Tracker {
    pub const fn new() -> Self {
        Self {
            car: 0,
            info: None,
            last: None,
            logged: None,
            accel: None,
            watch_car: 0,
            watch_model: 0,
            watch_since: 0,
            verdict_given: false,
            hook_car: 0,
            hook_frame: 0,
        }
    }

    /// The drive hook ran for the player's `car`. Returns the log lines to write.
    ///
    /// `info` is only called when the player's car changes.
    pub fn observe(
        &mut self,
        car: usize,
        sample: Sample,
        info: impl FnOnce() -> VehicleInfo,
    ) -> Vec<String> {
        let mut lines = Vec::new();
        if car != self.car {
            let info = info();
            lines.push(format_vehicle(&info));
            self.car = car;
            self.info = Some(info);
            self.last = None;
            self.logged = None;
            self.accel = None;
        }
        self.hook_car = car;
        self.hook_frame = sample.frame;
        self.last = Some(sample);

        let due = self
            .logged
            .is_none_or(|logged| sample.frame.wrapping_sub(logged.frame) >= LOG_EVERY_FRAMES);
        if due {
            // The mean over a whole interval: a single frame is too noisy to read.
            self.accel = self
                .logged
                .and_then(|prev| mean_acceleration(&prev, &sample));
            self.logged = Some(sample);
            lines.push(format_sample(&sample, self.accel));
        }
        lines
    }

    /// Called once per rendered frame with the player's vehicle (`car` is 0 on foot).
    /// Returns a log line once it is known whether the drive hook fires for this vehicle.
    pub fn tick(&mut self, frame: u32, car: usize, model: i16) -> Option<String> {
        if car != self.watch_car {
            self.watch_car = car;
            self.watch_model = model;
            self.watch_since = frame;
            self.verdict_given = false;
            return None;
        }
        if car == 0 || self.verdict_given {
            return None;
        }
        if frame.wrapping_sub(self.watch_since) < VERDICT_AFTER_FRAMES {
            return None;
        }
        self.verdict_given = true;
        let fires = self.hook_fires(frame, car);
        Some(format!(
            "verdict model={} drive_hook={}",
            model,
            if fires { "fires" } else { "does_not_fire" }
        ))
    }

    fn hook_fires(&self, frame: u32, car: usize) -> bool {
        self.hook_car == car && frame.wrapping_sub(self.hook_frame) <= FIRING_WITHIN_FRAMES
    }

    /// The overlay text for this frame.
    pub fn overlay(&self, frame: u32, car: usize) -> Vec<String> {
        let mut lines = vec!["FlywheelSA stock drivetrain".to_string()];
        if car == 0 {
            lines.push("on foot".into());
            return lines;
        }
        let (Some(info), Some(s)) = (self.info, self.last) else {
            lines.push(self.no_hook_text(frame));
            return lines;
        };
        if !self.hook_fires(frame, car) {
            lines.push(self.no_hook_text(frame));
            return lines;
        }
        lines.push(format!(
            "model {}  mass {:.0} kg  drive {}  engine {}",
            info.model,
            info.mass,
            drive_char(info.drive_type),
            drive_char(info.engine_type)
        ));
        lines.push(format!(
            "gear {}/{}  gas {:.2}  brake {:.2}",
            s.gear, info.gear_count, s.gas, s.brake
        ));
        lines.push(format!(
            "speed {:.1} km/h  accel {}  dt {:.2}",
            s.speed_kmh(),
            self.accel
                .map_or("n/a".to_string(), |a| format!("{a:.2} m/s2")),
            s.timestep
        ));
        lines.push(format!(
            "steer {:.2}  yaw {:.3}  handbrake {}",
            s.steer,
            s.yaw_rate,
            if s.handbrake { "ON" } else { "off" }
        ));
        lines.push(format!(
            "stock: max_vel {:.1}  eng_accel {:.2}  inertia {:.2}  drag {:.2}",
            info.max_velocity, info.engine_acceleration, info.engine_inertia, info.drag_mult
        ));
        lines
    }

    fn no_hook_text(&self, frame: u32) -> String {
        if frame.wrapping_sub(self.watch_since) < VERDICT_AFTER_FRAMES / 10 {
            "waiting for the drive hook...".into()
        } else {
            format!("model {}: stock drive hook does not fire", self.watch_model)
        }
    }
}

/// Mean acceleration in m/s² between two samples, if they are close enough in time to mean
/// anything (a pause or a long gap says nothing about the car).
fn mean_acceleration(prev: &Sample, now: &Sample) -> Option<f32> {
    let frames = now.frame.wrapping_sub(prev.frame);
    if !(1..=2 * LOG_EVERY_FRAMES).contains(&frames) {
        return None;
    }
    let seconds = frames as f32 * now.timestep / UNITS_TO_MS;
    Some((now.velocity - prev.velocity) * UNITS_TO_MS / seconds)
}

fn drive_char(byte: u8) -> char {
    if byte.is_ascii_graphic() {
        byte as char
    } else {
        '?'
    }
}

/// `0:max/up/down 1:... ` in km/h, for the gears the vehicle has (0 is reverse).
fn format_gear_table(v: &VehicleInfo) -> String {
    let kmh = UNITS_TO_MS * 3.6;
    v.gears
        .iter()
        .take(usize::from(v.gear_count) + 1)
        .enumerate()
        .map(|(i, [max, up, down])| {
            format!("{i}:{:.1}/{:.1}/{:.1}", max * kmh, up * kmh, down * kmh)
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn format_vehicle(v: &VehicleInfo) -> String {
    format!(
        "vehicle model={} mass={:.1} drag_mult={:.3} velocity_frequency={:.3} \
         brake_decel={:.3} handling_flags={:#x} gears={} drive={} engine={} engine_accel={:.4} engine_inertia={:.3} max_velocity={:.4} \
         gear_table_kmh=[{}]",
        v.model,
        v.mass,
        v.drag_mult,
        v.velocity_frequency,
        v.brake_deceleration,
        v.handling_flags,
        v.gear_count,
        drive_char(v.drive_type),
        drive_char(v.engine_type),
        v.engine_acceleration,
        v.engine_inertia,
        v.max_velocity,
        format_gear_table(v)
    )
}

fn format_sample(s: &Sample, accel: Option<f32>) -> String {
    format!(
        "drive frame={} gas={:.3} brake={:.3} gear={} gear_change={:.3} steer={:.3} yaw={:.4} \
         handbrake={} speed_kmh={:.1} returned={:.6} dt={:.3} accel_ms2={}",
        s.frame,
        s.gas,
        s.brake,
        s.gear,
        s.gear_change_count,
        s.steer,
        s.yaw_rate,
        u8::from(s.handbrake),
        s.speed_kmh(),
        s.returned,
        s.timestep,
        accel.map_or("n/a".to_string(), |a| format!("{a:.3}"))
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAR: usize = 0x1000;

    fn info() -> VehicleInfo {
        VehicleInfo {
            model: 411,
            mass: 1400.0,
            drag_mult: 2.0,
            velocity_frequency: 0.5,
            brake_deceleration: 6.0,
            handling_flags: 0,
            gear_count: 5,
            drive_type: b'R',
            engine_type: b'P',
            engine_acceleration: 22.5,
            engine_inertia: 8.0,
            max_velocity: 160.0,
            gears: [[0.0; 3]; 6],
        }
    }

    fn sample(frame: u32, velocity: f32) -> Sample {
        Sample {
            frame,
            timestep: 1.0,
            gas: 0.5,
            brake: 0.0,
            gear: 2,
            gear_change_count: 0.0,
            steer: 0.0,
            yaw_rate: 0.0,
            handbrake: false,
            velocity,
            returned: 0.001,
        }
    }

    #[test]
    fn game_units_convert_to_km_h() {
        // 1 m per 1/50 s is 50 m/s, which is 180 km/h.
        assert!((sample(0, 1.0).speed_kmh() - 180.0).abs() < 1e-3);
    }

    #[test]
    fn first_sample_logs_vehicle_then_sample() {
        let mut t = Tracker::new();
        let lines = t.observe(CAR, sample(10, 0.5), info);
        assert_eq!(lines.len(), 2);
        assert!(lines[0].starts_with("vehicle model=411 mass=1400.0"));
        assert!(lines[0].contains("drive=R engine=P"));
        assert!(lines[0].contains("gear_table_kmh=[0:0.0/0.0/0.0 1:0.0/0.0/0.0"));
        assert!(lines[1].starts_with("drive frame=10 "));
        assert!(lines[1].ends_with("accel_ms2=n/a"));
    }

    #[test]
    fn logs_every_fifth_frame_and_reads_info_once() {
        let mut t = Tracker::new();
        let mut info_calls = 0;
        let mut logged = Vec::new();
        for frame in 0..=12 {
            let lines = t.observe(CAR, sample(frame, 0.5), || {
                info_calls += 1;
                info()
            });
            if lines.iter().any(|l| l.starts_with("drive ")) {
                logged.push(frame);
            }
        }
        assert_eq!(logged, [0, 5, 10]);
        assert_eq!(info_calls, 1);
    }

    #[test]
    fn acceleration_is_the_mean_over_the_log_interval() {
        let mut t = Tracker::new();
        // Frames 10 and 15 are the log lines; the frames between are noisy.
        t.observe(CAR, sample(10, 0.50), info);
        for frame in 11..15 {
            t.observe(CAR, sample(frame, 0.50 + (frame % 2) as f32), info);
        }
        let lines = t.observe(CAR, sample(15, 0.55), info);
        // 0.05 m per 1/50 s is 2.5 m/s, gained over 5 frames = 0.1 s: 25 m/s².
        let a = t.accel.unwrap();
        assert!((a - 25.0).abs() < 1e-3, "{a}");
        assert!(lines[0].ends_with("accel_ms2=25.000"), "{}", lines[0]);
    }

    #[test]
    fn acceleration_is_dropped_across_a_gap() {
        let mut t = Tracker::new();
        t.observe(CAR, sample(10, 0.50), info);
        t.observe(CAR, sample(500, 0.90), info);
        assert_eq!(t.accel, None);
    }

    #[test]
    fn a_new_car_logs_a_new_vehicle_line() {
        let mut t = Tracker::new();
        t.observe(CAR, sample(1, 0.5), info);
        let lines = t.observe(0x2000, sample(2, 0.5), || VehicleInfo {
            model: 522,
            ..info()
        });
        assert!(lines[0].starts_with("vehicle model=522"));
    }

    #[test]
    fn verdict_says_the_hook_fires_when_it_keeps_running() {
        let mut t = Tracker::new();
        assert_eq!(t.tick(0, CAR, 411), None);
        let mut verdict = None;
        for frame in 1..=120 {
            t.observe(CAR, sample(frame, 0.5), info);
            verdict = verdict.or(t.tick(frame, CAR, 411));
        }
        assert_eq!(verdict.unwrap(), "verdict model=411 drive_hook=fires");
    }

    #[test]
    fn verdict_says_the_hook_does_not_fire_for_a_vehicle_that_never_calls_it() {
        let mut t = Tracker::new();
        t.observe(CAR, sample(1, 0.5), info); // an earlier car
        let bike = 0x3000;
        let mut verdicts = Vec::new();
        for frame in 10..=300 {
            verdicts.extend(t.tick(frame, bike, 522));
        }
        // Reported once, not every frame.
        assert_eq!(verdicts, ["verdict model=522 drive_hook=does_not_fire"]);
    }

    #[test]
    fn nothing_is_decided_on_foot_or_while_paused() {
        let mut t = Tracker::new();
        for frame in 0..300 {
            assert_eq!(t.tick(frame, 0, 0), None);
        }
        // A paused game keeps the same frame number, so no time passes.
        t.tick(1000, CAR, 411);
        for _ in 0..300 {
            assert_eq!(t.tick(1000, CAR, 411), None);
        }
    }

    #[test]
    fn overlay_shows_the_values_or_says_why_it_cannot() {
        let mut t = Tracker::new();
        assert_eq!(t.overlay(0, 0), ["FlywheelSA stock drivetrain", "on foot"]);

        t.tick(0, CAR, 411);
        t.observe(CAR, sample(1, 0.5), info);
        let lines = t.overlay(2, CAR);
        assert!(lines[1].contains("model 411  mass 1400 kg  drive R  engine P"));
        assert!(lines[2].contains("gear 2/5"));
        assert!(lines[3].contains("speed 90.0 km/h"));
        assert!(lines[4].contains("handbrake off"));

        // The hook stopped running: say so rather than show stale numbers.
        let lines = t.overlay(200, CAR);
        assert!(lines[1].contains("does not fire"));
    }
}
