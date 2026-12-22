use super::*;

const TUNING: CameraTuning = CameraTuning {
    motion: 1.0,
    shake: 1.0,
    fov: 18.0,
};

fn cues(gear: u8) -> Cues {
    Cues {
        gear: Gear::Forward(gear),
        engine_running: true,
        limiter: false,
    }
}

/// Drives for `seconds` from `speed` at a steady `acceleration`, returning the speed reached and
/// the last nudge.
fn drive(
    motion: &mut CameraMotion,
    speed: f64,
    acceleration: f64,
    seconds: f64,
    fps: f64,
) -> (f64, Nudge) {
    let dt = 1.0 / fps;
    let frames = (seconds * fps).round() as u32;
    let mut now = speed;
    let mut nudge = Nudge::default();
    for _ in 0..frames {
        now += acceleration * dt;
        nudge = motion.advance(now, cues(2), dt, &TUNING);
    }
    (now, nudge)
}

#[test]
fn nothing_moves_at_idle() {
    let mut motion = CameraMotion::default();
    let (_, nudge) = drive(&mut motion, 0.0, 0.0, 3.0, 60.0);
    assert_eq!(nudge, Nudge::default());
}

#[test]
fn it_trembles_finely_at_speed_and_not_in_town() {
    let tremors = |speed: f64| {
        let mut motion = CameraMotion::default();
        (0..240)
            .map(|_| {
                motion
                    .advance(speed, cues(4), 1.0 / 60.0, &TUNING)
                    .tremor_pitch
            })
            .collect::<Vec<_>>()
    };
    assert!(tremors(14.0).iter().all(|&t| t == 0.0));
    let fast = tremors(55.0);
    let most = fast.iter().fold(0.0_f64, |most, t| most.max(t.abs()));
    assert!((0.0015..=0.0028).contains(&most), "{most}");
    // It changes direction often, and never jumps.
    let turns = fast
        .windows(3)
        .filter(|w| (w[1] - w[0]) * (w[2] - w[1]) < 0.0)
        .count();
    assert!(turns > 30, "{turns}");
    assert!(fast.windows(2).all(|w| (w[1] - w[0]).abs() < 0.004));
}

#[test]
fn a_launch_leaves_the_camera_behind_and_it_settles() {
    let mut motion = CameraMotion::default();
    drive(&mut motion, 0.0, 0.0, 0.5, 60.0);
    let (speed, launch) = drive(&mut motion, 0.0, 5.0, 1.5, 60.0);
    assert!((0.45..0.75).contains(&launch.back), "{}", launch.back);
    assert!(launch.nod < -0.008, "{}", launch.nod);
    let (_, settled) = drive(&mut motion, speed, 0.0, 2.0, 60.0);
    assert!(settled.back.abs() < 0.02, "{}", settled.back);
    assert!(settled.nod.abs() < 0.001, "{}", settled.nod);
}

#[test]
fn braking_brings_the_camera_forward_and_dips_it() {
    let mut motion = CameraMotion::default();
    drive(&mut motion, 30.0, 0.0, 0.5, 60.0);
    let (_, nudge) = drive(&mut motion, 30.0, -8.0, 1.0, 60.0);
    assert!(nudge.back < -0.5, "{}", nudge.back);
    assert!(nudge.nod > 0.015, "{}", nudge.nod);
}

#[test]
fn a_shift_nods_and_recovers() {
    let mut motion = CameraMotion::default();
    drive(&mut motion, 20.0, 0.0, 1.0, 60.0);
    let mut deepest = 0.0_f64;
    for _ in 0..30 {
        let nudge = motion.advance(20.0, cues(3), 1.0 / 60.0, &TUNING);
        deepest = deepest.max(nudge.nod);
    }
    assert!(deepest > 0.004, "{deepest}");
    let mut last = Nudge::default();
    for _ in 0..90 {
        last = motion.advance(20.0, cues(3), 1.0 / 60.0, &TUNING);
    }
    assert!(last.nod.abs() < 0.001 && last.back.abs() < 0.01, "{last:?}");
}

#[test]
fn a_stall_shakes_even_at_a_standstill() {
    let mut motion = CameraMotion::default();
    drive(&mut motion, 0.0, 0.0, 0.5, 60.0);
    let stalled = Cues {
        engine_running: false,
        ..cues(2)
    };
    let most = (0..20)
        .map(|_| {
            motion
                .advance(0.0, stalled, 1.0 / 60.0, &TUNING)
                .tremor_pitch
                .abs()
        })
        .fold(0.0, f64::max);
    assert!(most > 0.002, "{most}");
}

#[test]
fn the_view_widens_with_speed() {
    let at = |speed: f64| {
        let mut motion = CameraMotion::default();
        drive(&mut motion, speed, 0.0, 2.0, 60.0).1.fov
    };
    assert_eq!(at(5.0), 0.0);
    // Already felt in town, at 60 km/h, and most of it by 100.
    assert!((6.0..10.0).contains(&at(16.7)), "{}", at(16.7));
    assert!((12.0..15.0).contains(&at(27.8)), "{}", at(27.8));
    assert!((at(60.0) - 18.0).abs() < 0.1, "{}", at(60.0));
}

#[test]
fn it_looks_the_same_at_30_and_60_frames_a_second() {
    let after = |fps: f64| {
        let mut motion = CameraMotion::default();
        drive(&mut motion, 10.0, 0.0, 0.5, fps);
        drive(&mut motion, 10.0, 4.0, 0.3, fps).1
    };
    let (slow, fast) = (after(30.0), after(60.0));
    assert!((slow.back - fast.back).abs() < 0.04, "{slow:?} {fast:?}");
    assert!((slow.nod - fast.nod).abs() < 0.002, "{slow:?} {fast:?}");
    assert!((slow.fov - fast.fov).abs() < 0.5, "{slow:?} {fast:?}");
}

#[test]
fn a_pause_holds_the_camera_and_zero_strength_leaves_it_alone() {
    let mut motion = CameraMotion::default();
    let (_, moving) = drive(&mut motion, 20.0, 4.0, 1.0, 60.0);
    assert_eq!(motion.advance(24.0, cues(2), 0.0, &TUNING), moving);

    let off = CameraTuning {
        motion: 0.0,
        shake: 0.0,
        fov: 0.0,
    };
    let still = motion.advance(30.0, cues(3), 1.0 / 60.0, &off);
    assert_eq!(still.back, 0.0);
    assert_eq!(still.tremor_pitch, 0.0);
    assert_eq!(still.fov, 0.0);
}
