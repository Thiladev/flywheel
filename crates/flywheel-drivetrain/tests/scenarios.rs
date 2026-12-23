//! Whole-drivetrain scenarios on a simple vehicle: what a driver would notice.

mod common;

use common::*;
use flywheel_drivetrain::*;

fn rpm_of(output: &Output) -> f64 {
    output.engine_rpm()
}

#[test]
fn a_stopped_engine_stays_stopped_and_the_starter_starts_it() {
    let (mut drivetrain, mut car) = manual_car();
    let mut cold = Drivetrain::new(
        engine(),
        Clutch::new(350.0).unwrap(),
        HPatternGearbox::new(manual_ratios(), 0.2).unwrap(),
        DriveLayout::Rear,
        vehicle_inertia(),
    )
    .unwrap();
    let _ = &mut drivetrain;

    let idle = run(&mut cold, &mut car, 1.0, Input::default());
    assert!(!idle.engine_running);
    assert_eq!(idle.engine_speed, 0.0);

    // Cranking spins it up but it has not fired yet.
    let cranking = run(
        &mut cold,
        &mut car,
        0.2,
        Input {
            starter: true,
            ..Input::default()
        },
    );
    assert!(!cranking.engine_running);
    assert!(cranking.engine_rpm() > 100.0 && cranking.engine_rpm() < 300.0);

    // After the start delay it fires and settles at idle.
    let started = run(
        &mut cold,
        &mut car,
        0.6,
        Input {
            starter: true,
            ..Input::default()
        },
    );
    assert!(started.engine_running);
    let settled = run(&mut cold, &mut car, 4.0, Input::default());
    assert!(settled.engine_running);
    assert!(
        (rpm_of(&settled) - 850.0).abs() < 40.0,
        "{}",
        rpm_of(&settled)
    );
}

#[test]
fn idle_holds_steady() {
    let (mut drivetrain, mut car) = manual_car();
    run(&mut drivetrain, &mut car, 1.0, Input::default());
    for _ in 0..300 {
        let output = car.frame(&mut drivetrain, FRAME, Input::default());
        assert!(output.engine_running);
        assert!(
            (rpm_of(&output) - 850.0).abs() < 25.0,
            "{}",
            rpm_of(&output)
        );
    }
}

#[test]
fn idle_recovers_after_a_blip() {
    let (mut drivetrain, mut car) = manual_car();
    run(&mut drivetrain, &mut car, 0.5, throttle(1.0));
    let after = run(&mut drivetrain, &mut car, 4.0, Input::default());
    assert!(after.engine_running);
    assert!((rpm_of(&after) - 850.0).abs() < 25.0, "{}", rpm_of(&after));
}

#[test]
fn a_free_rev_hits_the_limiter_and_stays_under_it() {
    let (mut drivetrain, mut car) = manual_car();
    let mut peak: f64 = 0.0;
    let mut cut = false;
    for _ in 0..240 {
        let output = car.frame(&mut drivetrain, FRAME, throttle(1.0));
        peak = peak.max(rpm_of(&output));
        cut |= output.limiter_active;
    }
    assert!(cut, "the limiter never engaged");
    assert!(peak > 6700.0, "peak {peak}");
    assert!(peak < 6800.0 + 150.0, "peak {peak}");
    // And it keeps bouncing off it rather than running away.
    let later = run(&mut drivetrain, &mut car, 1.0, throttle(1.0));
    assert!(rpm_of(&later) > 6500.0 && rpm_of(&later) < 6950.0);
}

#[test]
fn neutral_sends_no_torque() {
    let (mut drivetrain, mut car) = manual_car();
    car.speed = 15.0;
    for _ in 0..120 {
        let output = car.frame(&mut drivetrain, FRAME, throttle(1.0));
        assert_eq!(output.wheel_torque, 0.0);
        assert_eq!(output.front_torque + output.rear_torque, 0.0);
    }
}

#[test]
fn the_clutch_pedal_cuts_the_drive() {
    let (mut drivetrain, mut car) = manual_car_in(Gear::Forward(2));
    let output = run(
        &mut drivetrain,
        &mut car,
        1.0,
        Input {
            throttle: 1.0,
            clutch: 1.0,
            ..Input::default()
        },
    );
    assert!(output.wheel_torque.abs() < 1e-9, "{}", output.wheel_torque);
    assert!(!output.clutch_locked);
}

#[test]
fn pressing_the_pedal_frees_a_gripping_clutch() {
    let (mut drivetrain, mut car) = manual_car_at(Gear::Forward(2), 3000.0);
    let gripping = run(&mut drivetrain, &mut car, 1.0, throttle(0.5));
    assert!(gripping.clutch_locked);
    assert!(gripping.wheel_torque > 100.0);

    // Clutch in with the throttle open: the engine is cut loose and revs up, the wheels get nothing.
    let freed = run(
        &mut drivetrain,
        &mut car,
        0.5,
        Input {
            throttle: 1.0,
            clutch: 1.0,
            ..Input::default()
        },
    );
    assert!(!freed.clutch_locked);
    assert!(freed.wheel_torque.abs() < 1e-9);
    assert!(freed.slip_speed > 100.0, "slip {}", freed.slip_speed);
    assert!(freed.engine_rpm() > gripping.engine_rpm() + 1500.0);

    // Let it out again with the engine far faster than the wheels: it drags the engine back down.
    let mut dragged = f64::INFINITY;
    for frame in 0..90 {
        let time = f64::from(frame) * FRAME;
        let output = car.frame(
            &mut drivetrain,
            FRAME,
            Input {
                clutch: clutch_release(time, 0.4),
                ..Input::default()
            },
        );
        dragged = dragged.min(output.engine_rpm());
        assert!(output.engine_running);
    }
    let locked = car.frame(&mut drivetrain, FRAME, Input::default());
    assert!(locked.clutch_locked);
    assert!(dragged < freed.engine_rpm() - 1000.0);
}

#[test]
fn a_gripping_clutch_gives_way_when_the_wheels_are_stopped_hard() {
    // Locked at speed, then the brakes slam the car to a stop: the clutch cannot hold the engine
    // against that and the engine stalls, as it does when you forget the clutch.
    let (mut drivetrain, mut car) = manual_car_at(Gear::Forward(2), 3000.0);
    run(&mut drivetrain, &mut car, 0.5, throttle(0.3));
    car.hold = true;
    let output = run(&mut drivetrain, &mut car, 1.0, Input::default());
    assert!(!output.engine_running);
}

#[test]
fn a_shift_cuts_torque_for_its_duration_then_drive_returns() {
    let (mut drivetrain, mut car) = manual_car_in(Gear::Forward(1));
    car.speed = 6.0;
    run(&mut drivetrain, &mut car, 0.5, throttle(0.5));

    let pressed = Input {
        clutch: 1.0,
        ..Input::default()
    };
    let output = car.frame(
        &mut drivetrain,
        FRAME,
        Input {
            shift: ShiftRequest::Gear(Gear::Forward(2)),
            ..pressed
        },
    );
    assert_eq!(output.shift, ShiftOutcome::Started);
    assert_eq!(output.gear, Gear::Neutral);
    assert_eq!(output.target_gear, Gear::Forward(2));
    // 0.2 s later (12 frames) the gear is in.
    let output = run(&mut drivetrain, &mut car, 0.25, pressed);
    assert_eq!(output.gear, Gear::Forward(2));
}

#[test]
fn a_gear_is_refused_without_the_clutch() {
    let (mut drivetrain, mut car) = manual_car();
    let output = car.frame(
        &mut drivetrain,
        FRAME,
        Input {
            shift: ShiftRequest::Gear(Gear::Forward(1)),
            ..Input::default()
        },
    );
    assert_eq!(output.shift, ShiftOutcome::Rejected);
    assert_eq!(output.gear, Gear::Neutral);
}

#[test]
fn the_clutch_locks_when_the_speeds_match() {
    let (mut drivetrain, mut car) = manual_car_in(Gear::Forward(2));
    let mut locked_at = None;
    for frame in 0..30 {
        let output = car.frame(&mut drivetrain, FRAME, Input::default());
        if output.clutch_locked && locked_at.is_none() {
            locked_at = Some(frame);
        }
    }
    let locked_at = locked_at.expect("the clutch never locked");
    assert!(locked_at < 3, "locked only at frame {locked_at}");
    let output = car.frame(&mut drivetrain, FRAME, Input::default());
    assert!(output.clutch_locked);
    assert_eq!(output.slip_speed, 0.0);
}

#[test]
fn the_clutch_slips_when_speeds_differ_and_locks_once_they_match() {
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));

    // Bite point with the car at rest: the clutch slips and carries torque.
    // The torque takes a moment to wind the driveline up.
    let output = run(
        &mut drivetrain,
        &mut car,
        0.1,
        Input {
            throttle: 0.6,
            clutch: 0.5,
            ..Input::default()
        },
    );
    assert!(!output.clutch_locked);
    assert!(output.slip_speed > 10.0, "slip {}", output.slip_speed);
    assert!(
        output.wheel_torque > 500.0,
        "torque {}",
        output.wheel_torque
    );

    // Let it out gradually: it drags the car up to the engine's speed, then grips.
    let mut grip_at = None;
    for frame in 0..300 {
        let time = f64::from(frame) * FRAME;
        let output = car.frame(
            &mut drivetrain,
            FRAME,
            Input {
                throttle: 0.6,
                clutch: clutch_release(time, 1.2),
                ..Input::default()
            },
        );
        if output.clutch_locked && grip_at.is_none() {
            grip_at = Some(time);
        }
    }
    let grip_at = grip_at.expect("the clutch never gripped");
    assert!(grip_at < 2.0, "gripped only at {grip_at:.2} s");
    assert!(car.speed > 4.0, "speed {}", car.speed);
}

#[test]
fn engine_braking_slows_the_car_off_throttle() {
    // In gear, clutch out, throttle closed, at a speed where the engine turns at 4000 rpm.
    let (mut in_gear, mut car_in_gear) = manual_car_at(Gear::Forward(3), 4000.0);
    let start = car_in_gear.speed;
    for _ in 0..60 {
        let output = car_in_gear.frame(&mut in_gear, FRAME, Input::default());
        assert!(output.wheel_torque < 0.0, "torque {}", output.wheel_torque);
        assert!(output.clutch_locked);
        // Locked: the engine follows the wheels.
        let wheels = car_in_gear.wheel_speed() * manual_ratios().total(Gear::Forward(3));
        assert!((output.engine_speed - wheels).abs() < 3.0);
    }

    // The same car coasting in neutral loses less speed. 35 Nm of engine braking at 4000 rpm
    // through a 5.7 ratio is about 0.5 m/s² on top of the 0.3 m/s² of drag and rolling resistance.
    let (mut neutral, mut car_neutral) = manual_car();
    car_neutral.speed = start;
    run(&mut neutral, &mut car_neutral, 1.0, Input::default());

    assert!(
        car_in_gear.speed < car_neutral.speed - 0.3,
        "in gear {} vs neutral {}",
        car_in_gear.speed,
        car_neutral.speed
    );
}

#[test]
fn engine_braking_grows_with_engine_speed() {
    let braking = |rpm: f64| {
        let (mut drivetrain, mut car) = manual_car_at(Gear::Forward(3), rpm);
        let output = car.frame(&mut drivetrain, FRAME, Input::default());
        output.wheel_torque
    };
    assert!(braking(5500.0) < braking(2500.0));
    assert!(braking(2500.0) < 0.0);
}

#[test]
fn a_dumped_clutch_jolts_and_the_driveline_rings() {
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));
    let revving = Input {
        throttle: 0.5,
        clutch: 1.0,
        ..Input::default()
    };
    run(&mut drivetrain, &mut car, 1.0, revving);

    let torque: Vec<f64> = (0..30)
        .map(|_| {
            let dumped = Input {
                throttle: 1.0,
                ..Input::default()
            };
            car.frame(&mut drivetrain, FRAME, dumped).wheel_torque
        })
        .collect();
    // It swings: up, well down again, and up.
    let turns = torque
        .windows(3)
        .filter(|w| (w[1] - w[0]) * (w[2] - w[1]) < 0.0)
        .count();
    assert!(turns >= 2, "{torque:?}");
}

#[test]
fn reverse_sends_negative_torque_and_backs_the_car_up() {
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Reverse);
    let mut pushed = 0.0;
    for frame in 0..300 {
        let time = f64::from(frame) * FRAME;
        let output = car.frame(
            &mut drivetrain,
            FRAME,
            Input {
                throttle: 0.6,
                clutch: clutch_release(time, 1.2),
                ..Input::default()
            },
        );
        // Backwards, but for the shunt as the clutch grips and the driveline swings back.
        assert!(
            output.wheel_torque < 300.0,
            "torque {} at {time:.2} s",
            output.wheel_torque
        );
        pushed += output.wheel_torque;
        assert_eq!(output.gear, Gear::Reverse);
    }
    assert!(pushed / 300.0 < -400.0, "mean torque {}", pushed / 300.0);
    assert!(car.speed < -2.0, "speed {}", car.speed);
}

#[test]
fn a_launch_in_first_stalls_if_the_clutch_is_dumped() {
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));
    car.hold = true;
    let output = run(&mut drivetrain, &mut car, 2.0, Input::default());
    assert!(!output.engine_running, "rpm {}", rpm_of(&output));

    // With the clutch pressed the engine is fine.
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));
    car.hold = true;
    let output = run(
        &mut drivetrain,
        &mut car,
        2.0,
        Input {
            clutch: 1.0,
            ..Input::default()
        },
    );
    assert!(output.engine_running);
}

#[test]
fn a_gentle_launch_pulls_away_without_stalling() {
    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));
    let mut lowest = f64::INFINITY;
    let mut last = None;
    for frame in 0..180 {
        let time = f64::from(frame) * FRAME;
        let output = car.frame(
            &mut drivetrain,
            FRAME,
            Input {
                throttle: 0.6,
                clutch: clutch_release(time, 1.2),
                ..Input::default()
            },
        );
        assert!(output.engine_running, "stalled at {time:.2} s");
        lowest = lowest.min(rpm_of(&output));
        last = Some(output);
    }
    assert!(lowest > 500.0, "dipped to {lowest} rpm");
    assert!(car.speed > 4.0, "speed {}", car.speed);
    assert!(last.unwrap().clutch_locked);
}

/// Launch in first, then shift up at `shift_rpm` until fifth. Returns the time to 100 km/h.
fn zero_to_hundred(frame: f64, shift_rpm: f64) -> Option<f64> {
    enum Phase {
        Launch,
        Drive,
        ClutchIn { time: f64, to: Gear },
        ClutchOut { time: f64 },
    }

    let (mut drivetrain, mut car) = manual_car();
    select(&mut drivetrain, &mut car, Gear::Forward(1));
    let mut phase = Phase::Launch;
    let mut gear = 1_u8;
    let mut time: f64 = 0.0;
    let mut requested = false;

    while time < 30.0 {
        let mut input = Input::default();
        match phase {
            Phase::Launch => {
                input.clutch = (1.0 - time / 1.2).max(0.0);
                input.throttle = if time < 1.2 { 0.55 } else { 1.0 };
                if time >= 1.2 {
                    phase = Phase::Drive;
                }
            }
            Phase::Drive => {
                input.throttle = 1.0;
            }
            Phase::ClutchIn { time: since, to } => {
                input.clutch = 1.0;
                // Lift off while the clutch is in, so the engine does not flare.
                input.throttle = 0.0;
                if !requested {
                    input.shift = ShiftRequest::Gear(to);
                    requested = true;
                }
                if since > 0.35 {
                    requested = false;
                    phase = Phase::ClutchOut { time: 0.0 };
                } else {
                    phase = Phase::ClutchIn {
                        time: since + frame,
                        to,
                    };
                }
            }
            Phase::ClutchOut { time: since } => {
                input.clutch = (1.0 - since / 0.25).max(0.0);
                input.throttle = (since / 0.25).min(1.0);
                phase = if since > 0.25 {
                    Phase::Drive
                } else {
                    Phase::ClutchOut {
                        time: since + frame,
                    }
                };
            }
        }

        let output = car.frame(&mut drivetrain, frame, input);
        time += frame;

        if car.kmh() >= 100.0 {
            return Some(time);
        }
        if matches!(phase, Phase::Drive) && rpm_of(&output) >= shift_rpm && gear < 5 {
            gear += 1;
            phase = Phase::ClutchIn {
                time: 0.0,
                to: Gear::Forward(gear),
            };
        }
    }
    None
}

#[test]
fn a_manual_car_reaches_100_kmh_in_a_believable_time() {
    let time = zero_to_hundred(FRAME, 6400.0).expect("never reached 100 km/h");
    println!("0-100 km/h in {time:.2} s");
    assert!((7.0..=11.0).contains(&time), "0-100 took {time:.2} s");
}

#[test]
fn the_result_hardly_depends_on_the_frame_rate() {
    let at_60 = zero_to_hundred(1.0 / 60.0, 6400.0).unwrap();
    for rate in [25.0, 30.0, 50.0, 120.0] {
        let time = zero_to_hundred(1.0 / rate, 6400.0).unwrap();
        assert!(
            (time - at_60).abs() < 0.6,
            "{rate} fps took {time:.2} s against {at_60:.2} s at 60 fps"
        );
    }
}

#[test]
fn first_gear_pull_is_frame_rate_independent() {
    let speed_after = |dt: f64| {
        let (mut drivetrain, mut car) = manual_car();
        select(&mut drivetrain, &mut car, Gear::Forward(1));
        let mut time: f64 = 0.0;
        while time < 2.0 {
            car.frame(
                &mut drivetrain,
                dt,
                Input {
                    throttle: 0.6,
                    clutch: (1.0 - time / 1.0).max(0.0),
                    ..Input::default()
                },
            );
            time += dt;
        }
        car.speed
    };
    let reference = speed_after(1.0 / 120.0);
    for rate in [25.0, 30.0, 50.0, 60.0] {
        let speed = speed_after(1.0 / rate);
        assert!(
            (speed - reference).abs() < 0.04 * reference,
            "{rate} fps gave {speed:.2} m/s against {reference:.2}"
        );
    }
}

fn drive(drivetrain: &mut Drivetrain, car: &mut Car) {
    car.frame(
        drivetrain,
        FRAME,
        Input {
            shift: ShiftRequest::Gear(Gear::Forward(u8::MAX)),
            ..Input::default()
        },
    );
}

#[test]
fn an_automatic_creeps_at_idle_and_does_not_stall() {
    let (mut drivetrain, mut car) = auto_car();
    drive(&mut drivetrain, &mut car);
    car.hold = true;
    let held = run(&mut drivetrain, &mut car, 3.0, Input::default());
    assert!(held.engine_running);
    assert!(rpm_of(&held) > 600.0, "{}", rpm_of(&held));
    assert!(held.wheel_torque > 0.0);

    car.hold = false;
    run(&mut drivetrain, &mut car, 4.0, Input::default());
    assert!(
        car.speed > 1.0 && car.speed < 4.0,
        "creep speed {}",
        car.speed
    );
}

#[test]
fn an_automatic_shifts_at_its_schedule() {
    let upshifts = |throttle_value: f64, seconds: f64| {
        let (mut drivetrain, mut car) = auto_car();
        drive(&mut drivetrain, &mut car);
        let mut shifts = Vec::new();
        let mut gear = Gear::Forward(1);
        let mut previous_rpm = 0.0;
        for _ in 0..(seconds / FRAME) as usize {
            let output = car.frame(&mut drivetrain, FRAME, throttle(throttle_value));
            if output.gear != gear {
                shifts.push((output.gear, previous_rpm));
                gear = output.gear;
            }
            // The speed of the gearbox's input shaft, which is what the schedule goes by.
            previous_rpm = rad_s_to_rpm(output.engine_speed - output.slip_speed);
        }
        shifts
    };

    // Full throttle: each upshift happens just past 6200 rpm of input shaft speed.
    let full = upshifts(1.0, 20.0);
    assert!(full.len() >= 3, "{full:?}");
    for (gear, rpm) in &full {
        assert!(matches!(gear, Gear::Forward(_)));
        // The engine speed in the frame before the shift is just under or around the threshold.
        assert!(
            (5600.0..6700.0).contains(rpm),
            "shift to {gear:?} at {rpm:.0} rpm"
        );
    }

    // Half throttle: it shifts up much earlier. The threshold is 2200 + 0.5 * 4000 = 4200 rpm.
    let light = upshifts(0.5, 25.0);
    assert!(light.len() >= 2, "{light:?}");
    for (gear, rpm) in &light {
        assert!(
            (3700.0..4900.0).contains(rpm),
            "shift to {gear:?} at {rpm:.0} rpm"
        );
    }
    assert!(light[0].1 < full[0].1 - 1000.0);
}

#[test]
fn an_automatic_reaches_100_kmh_and_shifts_down_when_slowing() {
    let (mut drivetrain, mut car) = auto_car();
    drive(&mut drivetrain, &mut car);
    let mut time = 0.0;
    while car.kmh() < 100.0 && time < 30.0 {
        car.frame(&mut drivetrain, FRAME, throttle(1.0));
        time += FRAME;
    }
    println!("automatic 0-100 km/h in {time:.2} s");
    assert!((7.0..=12.5).contains(&time), "0-100 took {time:.2} s");

    // Lift off and brake to a crawl: it works its way back down to first.
    let mut gear = Gear::Neutral;
    for _ in 0..(20.0 / FRAME) as usize {
        let output = car.frame(&mut drivetrain, FRAME, Input::default());
        car.speed = (car.speed - 6.0 * FRAME).max(1.0);
        gear = output.gear;
    }
    assert_eq!(gear, Gear::Forward(1));
}

/// Full throttle to 100 km/h, then a light pedal, in the automatic car with a lock-up clutch.
/// Returns the car and the output of the last frame.
fn cruising_locked_car() -> (Drivetrain, Car) {
    let (mut drivetrain, mut car) = auto_car_with(true);
    drive(&mut drivetrain, &mut car);
    while car.kmh() < 100.0 {
        car.frame(&mut drivetrain, FRAME, throttle(1.0));
    }
    // A light pedal holds the speed or lets it ease off; the clutch comes on within a few seconds.
    run(&mut drivetrain, &mut car, 6.0, throttle(0.4));
    (drivetrain, car)
}

#[test]
fn the_converter_stays_open_for_a_launch_and_in_the_lower_gears() {
    let (mut drivetrain, mut car) = auto_car_with(true);
    drive(&mut drivetrain, &mut car);
    let mut seen = 0;
    while car.kmh() < 100.0 {
        let output = car.frame(&mut drivetrain, FRAME, throttle(1.0));
        if matches!(output.gear, Gear::Forward(1 | 2)) {
            assert!(!output.clutch_locked, "locked in {:?}", output.gear);
            seen += 1;
        }
    }
    assert!(seen > 60, "only {seen} frames in the lower gears");
}

#[test]
fn a_light_pedal_in_a_high_gear_locks_the_converter_and_the_engine_follows_the_wheels() {
    let (mut drivetrain, mut car) = cruising_locked_car();
    let output = car.frame(&mut drivetrain, FRAME, throttle(0.4));
    assert!(
        matches!(output.gear, Gear::Forward(3..)),
        "{:?}",
        output.gear
    );
    assert!(output.clutch_locked, "open in {:?}", output.gear);
    assert!(output.slip_speed.abs() < 1e-9, "{}", output.slip_speed);
}

#[test]
fn a_locked_converter_lets_go_for_a_kickdown() {
    let (mut drivetrain, mut car) = cruising_locked_car();
    assert!(
        car.frame(&mut drivetrain, FRAME, throttle(0.4))
            .clutch_locked
    );
    // The pedal goes flat down. Unless the box is already in its top gear the clutch lets go
    // within a fraction of a second, and the engine is free to rev above the wheels.
    let top = Gear::Forward(5);
    let mut open_after = None;
    let mut gear_when_pressed = None;
    for i in 0..(1.0 / FRAME) as usize {
        let output = car.frame(&mut drivetrain, FRAME, throttle(1.0));
        gear_when_pressed.get_or_insert(output.gear);
        if !output.clutch_locked && open_after.is_none() {
            open_after = Some(i as f64 * FRAME);
        }
    }
    if gear_when_pressed != Some(top) {
        let open_after = open_after.expect("the clutch never let go");
        assert!(open_after < 0.5, "let go after {open_after:.2} s");
    }
}

#[test]
fn the_converter_is_open_during_a_shift_and_the_clutch_comes_back_after_it() {
    let (mut drivetrain, mut car) = cruising_locked_car();
    // Ask for second gear by range: the box drops to it and the converter must be open there.
    let mut input = throttle(0.3);
    input.shift = ShiftRequest::Gear(Gear::Forward(2));
    let mut output = car.frame(&mut drivetrain, FRAME, input);
    for _ in 0..(0.5 / FRAME) as usize {
        output = car.frame(&mut drivetrain, FRAME, throttle(0.3));
    }
    assert!(!output.clutch_locked, "locked in {:?}", output.gear);
    // Back to the full range, and a few seconds later it is locked again.
    let mut input = throttle(0.4);
    input.shift = ShiftRequest::Gear(Gear::Forward(5));
    car.frame(&mut drivetrain, FRAME, input);
    let output = run(&mut drivetrain, &mut car, 12.0, throttle(0.4));
    assert!(output.clutch_locked, "open in {:?}", output.gear);
}

#[test]
fn a_lockup_clutch_does_not_change_how_fast_the_car_goes_only_what_the_engine_does() {
    // Locking the converter takes the slip out of the driveline: the engine turns with the wheels
    // instead of above them. It must not make the car quicker or slower, because the converter
    // passed the same torque either way.
    let run_at_55 = |lockup: bool| {
        let (mut drivetrain, mut car) = auto_car_with(lockup);
        drive(&mut drivetrain, &mut car);
        while car.kmh() < 100.0 {
            car.frame(&mut drivetrain, FRAME, throttle(1.0));
        }
        let output = run(&mut drivetrain, &mut car, 12.0, throttle(0.55));
        (car.kmh(), rad_s_to_rpm(output.engine_speed))
    };
    let ((open_speed, open_rpm), (locked_speed, locked_rpm)) = (run_at_55(false), run_at_55(true));
    println!(
        "after 12 s at 55 %: {open_speed:.1} km/h at {open_rpm:.0} rpm open, \
         {locked_speed:.1} km/h at {locked_rpm:.0} rpm locked"
    );
    assert!((locked_speed - open_speed).abs() < 4.0);
    // The engine turns slower: that is the slip that is gone.
    assert!(
        locked_rpm < open_rpm - 100.0,
        "{open_rpm:.0} against {locked_rpm:.0}"
    );
}

#[test]
fn an_electric_car_has_instant_torque_regen_and_never_stalls() {
    let (mut drivetrain, mut car) = electric_car();
    car.frame(
        &mut drivetrain,
        FRAME,
        Input {
            shift: ShiftRequest::Gear(Gear::Forward(1)),
            ..Input::default()
        },
    );

    // At standstill off throttle: no creep, no torque.
    let rest = car.frame(&mut drivetrain, FRAME, Input::default());
    assert!(rest.engine_running);
    assert!(rest.wheel_torque.abs() < 1e-6, "{}", rest.wheel_torque);

    // Full throttle: peak motor torque through the reduction, immediately.
    let launch = car.frame(&mut drivetrain, FRAME, throttle(1.0));
    let expected = 250.0 * 9.0 * 0.97;
    assert!(
        (launch.wheel_torque - expected).abs() < 0.03 * expected,
        "{} against {expected}",
        launch.wheel_torque
    );
    assert!(launch.clutch_locked);

    // Keep going to 140 km/h, then lift off: regen slows the car.
    while car.kmh() < 140.0 {
        car.frame(&mut drivetrain, FRAME, throttle(1.0));
    }
    let coasting = car.frame(&mut drivetrain, FRAME, Input::default());
    assert!(coasting.wheel_torque < -100.0, "{}", coasting.wheel_torque);
}

#[test]
fn an_electric_motor_holds_torque_to_the_base_speed_then_constant_power() {
    let motor = ElectricMotor::new(MotorSpec {
        peak_torque: 250.0,
        base_rpm: 4000.0,
        max_rpm: 14000.0,
        inertia: 0.05,
        regen_torque: 60.0,
        regen_fade_rpm: 300.0,
    })
    .unwrap();
    for rpm in [0.0, 1000.0, 3999.0] {
        assert_eq!(motor.available_torque(rpm_to_rad_s(rpm)), 250.0);
    }
    let power = |rpm: f64| motor.available_torque(rpm_to_rad_s(rpm)) * rpm_to_rad_s(rpm);
    let base_power = power(4000.0);
    for rpm in [5000.0, 8000.0, 12000.0] {
        assert!((power(rpm) / base_power - 1.0).abs() < 1e-9, "{rpm}");
    }
    assert_eq!(motor.available_torque(rpm_to_rad_s(15000.0)), 0.0);
}

#[test]
fn all_wheel_drive_splits_the_torque_between_axles() {
    let mut drivetrain = Drivetrain::new(
        engine(),
        Clutch::new(350.0).unwrap(),
        HPatternGearbox::new(manual_ratios(), 0.2)
            .unwrap()
            .in_gear(Gear::Forward(2))
            .unwrap(),
        DriveLayout::All { front_share: 0.35 },
        vehicle_inertia(),
    )
    .unwrap();
    drivetrain.ignite();
    let mut car = Car::new();
    car.speed = 5.0;
    let output = run(&mut drivetrain, &mut car, 0.3, throttle(0.8));
    assert!(output.wheel_torque > 100.0);
    assert!((output.front_torque / output.wheel_torque - 0.35).abs() < 1e-9);
    assert!((output.front_torque + output.rear_torque - output.wheel_torque).abs() < 1e-9);
}

#[test]
fn hostile_inputs_do_not_break_the_simulation() {
    let (mut drivetrain, mut car) = manual_car_in(Gear::Forward(1));
    let bad = [
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        -5.0,
        50.0,
        1e300,
    ];
    for &value in &bad {
        let output = drivetrain.step(
            FRAME,
            &Input {
                throttle: value,
                clutch: value,
                wheel_speed: value,
                external_wheel_torque: value,
                ..Input::default()
            },
        );
        assert!(output.wheel_torque.is_finite());
        assert!(output.engine_speed.is_finite());
    }
    // Zero, negative, NaN and enormous frame times.
    for dt in [0.0, -1.0, f64::NAN, f64::INFINITY, 1e9] {
        let output = drivetrain.step(dt, &throttle(1.0));
        assert!(output.wheel_torque.is_finite(), "dt {dt}");
        assert!(output.engine_speed.is_finite(), "dt {dt}");
    }
    let output = run(&mut drivetrain, &mut car, 1.0, throttle(0.3));
    assert!(output.engine_speed.is_finite());
}

#[test]
fn a_direct_coupling_needs_a_motor_that_can_reverse() {
    let result = Drivetrain::new(
        engine(),
        DirectCoupling,
        SingleSpeedGearbox::new(GearRatios::new([9.0], 9.0, 1.0, 0.97).unwrap()).unwrap(),
        DriveLayout::Rear,
        100.0,
    );
    assert!(result.is_err());
}

#[test]
fn the_road_load_is_found_from_the_wheel_speed_alone() {
    // The drivetrain is not told about drag, rolling resistance or the slope. It has to notice that
    // the wheels slow down more than its own torque explains.
    for grade in [0.0, 0.08, 0.15] {
        let (mut drivetrain, mut car) = auto_car();
        drive(&mut drivetrain, &mut car);
        car.grade = grade;
        car.report_resistance = false;
        let mut output = None;
        for _ in 0..(8.0 / FRAME) as usize {
            output = Some(car.frame(&mut drivetrain, FRAME, throttle(0.6)));
        }
        let output = output.unwrap();
        let truth = car.resistance() * WHEEL_RADIUS;
        assert!(
            (output.road_load - truth).abs() < 0.1 * truth + 5.0,
            "grade {grade}: estimated {:.0} N·m, actual {truth:.0} N·m",
            output.road_load
        );
    }
}

#[test]
fn the_road_load_estimate_is_the_same_if_the_game_reports_the_resistance() {
    let estimate = |report: bool| {
        let (mut drivetrain, mut car) = auto_car();
        drive(&mut drivetrain, &mut car);
        car.grade = 0.1;
        car.report_resistance = report;
        let mut output = None;
        for _ in 0..(6.0 / FRAME) as usize {
            output = Some(car.frame(&mut drivetrain, FRAME, throttle(0.6)));
        }
        output.unwrap().road_load
    };
    let told = estimate(true);
    let found = estimate(false);
    assert!(
        (told - found).abs() < 0.05 * found.abs() + 5.0,
        "told {told:.0}, found {found:.0}"
    );
}

#[test]
fn an_automatic_holds_lower_gears_up_a_steep_hill() {
    // The same pedal on the flat and up a 12 % grade (about 7 degrees).
    let climb = |grade: f64| {
        let (mut drivetrain, mut car) = auto_car();
        drive(&mut drivetrain, &mut car);
        car.grade = grade;
        car.report_resistance = false;
        let mut shifts = 0;
        let mut gear = Gear::Forward(1);
        let mut gears = Vec::new();
        for _ in 0..(40.0 / FRAME) as usize {
            let output = car.frame(&mut drivetrain, FRAME, throttle(0.7));
            if output.gear != gear {
                shifts += 1;
                gear = output.gear;
            }
            gears.push(output.gear);
        }
        let final_gear = match gear {
            Gear::Forward(n) => n,
            _ => 0,
        };
        (final_gear, shifts, car.kmh())
    };
    let (flat_gear, _, flat_speed) = climb(0.0);
    let (hill_gear, hill_shifts, hill_speed) = climb(0.12);
    println!(
        "flat: gear {flat_gear} at {flat_speed:.0} km/h; hill: gear {hill_gear} at {hill_speed:.0} km/h, {hill_shifts} shifts"
    );
    assert!(flat_gear >= 4, "flat gear {flat_gear}");
    assert!(
        hill_gear < flat_gear,
        "hill gear {hill_gear}, flat gear {flat_gear}"
    );
    assert!(hill_speed > 25.0, "hill speed {hill_speed:.0} km/h");
    // It settles on a gear instead of hunting between two.
    assert!(hill_shifts <= 8, "{hill_shifts} shifts in 40 s");
}

#[test]
fn an_automatic_does_not_hunt_where_the_next_gear_cannot_pull_the_road() {
    // A 22 % grade with the pedal at 0.7 is more than second gear can climb at that pedal. Letting
    // it shift up would mean shifting back down a moment later, over and over.
    let (mut drivetrain, mut car) = auto_car();
    drive(&mut drivetrain, &mut car);
    car.grade = 0.22;
    car.report_resistance = false;
    run(&mut drivetrain, &mut car, 20.0, throttle(0.7));
    let mut shifts = 0;
    let mut gear = drivetrain.gear();
    for _ in 0..(30.0 / FRAME) as usize {
        let output = car.frame(&mut drivetrain, FRAME, throttle(0.7));
        if output.gear != gear {
            shifts += 1;
            gear = output.gear;
        }
    }
    assert!(shifts <= 1, "{shifts} shifts in 30 s");
    // And it kept moving up the hill.
    assert!(car.kmh() > 20.0, "{:.0} km/h", car.kmh());
}

// ---- turbo ----

/// The manual car with a turbocharged engine, in `gear` and rolling at the speed where the engine
/// turns at `rpm`, clutch out.
fn turbo_car_at(gear: Gear, rpm: f64) -> (Drivetrain, Car) {
    let spec = EngineSpec {
        turbo: Some(Turbo {
            unboosted: Curve::new([
                (800.0, 90.0),
                (3000.0, 140.0),
                (5000.0, 150.0),
                (7000.0, 120.0),
            ])
            .unwrap(),
            boost_rpm: (2000.0, 3500.0),
            spool_time: 0.7,
            release_time: 0.5,
            vent_time: 0.12,
            boost_load: flywheel_drivetrain::DEFAULT_BOOST_LOAD,
        }),
        ..engine_spec()
    };
    let mut drivetrain = Drivetrain::new(
        Engine::new(spec).unwrap(),
        Clutch::new(350.0).unwrap(),
        HPatternGearbox::new(manual_ratios(), 0.2)
            .unwrap()
            .in_gear(gear)
            .unwrap(),
        DriveLayout::Rear,
        vehicle_inertia(),
    )
    .unwrap();
    drivetrain.ignite();
    let engine_speed = rpm_to_rad_s(rpm);
    drivetrain.set_engine_speed(engine_speed);
    let mut car = Car::new();
    let ratio = manual_ratios().total(gear);
    if ratio != 0.0 {
        car.speed = engine_speed / ratio * WHEEL_RADIUS;
    }
    (drivetrain, car)
}

fn full_throttle() -> Input {
    Input {
        throttle: 1.0,
        ..Input::default()
    }
}

#[test]
fn a_free_engine_revved_in_neutral_makes_no_boost() {
    let (mut drivetrain, mut car) = turbo_car_at(Gear::Neutral, 2000.0);
    let output = run(&mut drivetrain, &mut car, 4.0, full_throttle());
    assert!(output.limiter_active || output.engine_rpm() > 6000.0);
    assert!(output.boost < 0.05, "{}", output.boost);
}

#[test]
fn an_engine_pulling_the_car_makes_boost_and_not_at_once() {
    let (mut drivetrain, mut car) = turbo_car_at(Gear::Forward(3), 3200.0);
    let first = run(&mut drivetrain, &mut car, 0.15, full_throttle());
    assert!(first.boost < 0.5, "{}", first.boost);
    let later = run(&mut drivetrain, &mut car, 3.0, full_throttle());
    assert!(later.boost > 0.9, "{}", later.boost);
}

#[test]
fn pressing_the_clutch_for_a_shift_with_the_pedal_down_loses_the_boost() {
    let (mut drivetrain, mut car) = turbo_car_at(Gear::Forward(3), 4500.0);
    let loaded = run(&mut drivetrain, &mut car, 3.0, full_throttle());
    assert!(loaded.boost > 0.9);
    let clutch_down = Input {
        throttle: 1.0,
        clutch: 1.0,
        ..Input::default()
    };
    let after = run(&mut drivetrain, &mut car, 0.6, clutch_down);
    assert!(after.boost < 0.5, "{}", after.boost);
}

/// Flat out from a standstill for 12 seconds in an automatic whose shifts take 0.3 s: how many
/// frames the limiter cut the engine, the least torque on the wheels while a shift was under way
/// (as a share of the torque the frame before it began), and the speed reached.
struct Pull {
    limiter_cuts: usize,
    shifts: usize,
    least_torque_share: f64,
    kmh: f64,
}

fn pull_away_through_shifts(shift_throttle: f64) -> Pull {
    let (mut drivetrain, mut car) = auto_car_shifting(false, 0.3, shift_throttle);
    drive(&mut drivetrain, &mut car);
    let mut pull = Pull {
        limiter_cuts: 0,
        shifts: 0,
        least_torque_share: f64::INFINITY,
        kmh: 0.0,
    };
    let mut before = 0.0;
    let mut was_shifting = false;
    for _ in 0..(12.0 / FRAME) as usize {
        let output = car.frame(&mut drivetrain, FRAME, throttle(1.0));
        let shifting = output.target_gear != output.gear;
        if shifting {
            if !was_shifting {
                pull.shifts += 1;
            }
            if before > 500.0 {
                pull.least_torque_share = pull.least_torque_share.min(output.wheel_torque / before);
            }
            pull.limiter_cuts += usize::from(output.limiter_active);
        } else {
            before = output.wheel_torque;
        }
        was_shifting = shifting;
    }
    pull.kmh = car.kmh();
    pull
}

#[test]
fn the_engine_does_not_run_up_to_the_limiter_through_a_shift_at_full_throttle() {
    for shift_throttle in [1.0, 0.5] {
        let pull = pull_away_through_shifts(shift_throttle);
        assert!(pull.shifts >= 2, "only {} shifts", pull.shifts);
        assert_eq!(
            pull.limiter_cuts, 0,
            "the limiter cut {} frames in shifts (pedal share {shift_throttle})",
            pull.limiter_cuts
        );
    }
}

#[test]
fn an_automatic_keeps_driving_the_wheels_through_a_shift() {
    // Clutches swap over instead of one opening: there is no moment with nothing on the wheels.
    let pull = pull_away_through_shifts(0.5);
    assert!(pull.shifts >= 2, "only {} shifts", pull.shifts);
    assert!(
        pull.least_torque_share > 0.25,
        "the wheels fell to {:.0} % of the torque before the shift",
        pull.least_torque_share * 100.0
    );
}

#[test]
fn taking_power_off_through_an_upshift_costs_little_speed() {
    let free = pull_away_through_shifts(1.0);
    let managed = pull_away_through_shifts(0.5);
    assert!(
        (free.kmh - managed.kmh).abs() < 6.0,
        "free {:.1} km/h, managed {:.1} km/h",
        free.kmh,
        managed.kmh
    );
}
