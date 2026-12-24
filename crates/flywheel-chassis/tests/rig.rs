//! A car on a flat road, run in the order San Andreas runs one: gravity and turn damping for the
//! whole frame, the suspension, the tyres' force, then the position. The tyres are either a
//! given acceleration, for how the body moves on its springs, or the tyre model itself, with the
//! springs and grip the plugin gives a car. The lean is the static balance, 5.6° at 9 m/s², and
//! what the tyres' force acting after the suspension adds at low frame rates.

use flywheel_chassis::{
    Axes, Body, Contact, Corner, Damper, Inertia, Rack, Spring, Steady, Steering, Suspension,
    Travel, Tyre, Vec3, Wheel, WheelState, step_tyres,
};

const GRAVITY: f64 = 20.0;
const RADIUS: f64 = 0.33;
const MASS: f64 = 1700.0;
const TRAVEL: f64 = 0.5;
/// From the top of a suspension line to the lowest point of the wheel.
const LINE: f64 = 0.85;
const HEIGHT: f64 = 0.6;
/// Front left, rear left, front right, rear right: right and forward of the centre of mass.
const WHEELS: [(f64, f64); 4] = [(-0.75, 1.35), (-0.75, -1.35), (0.75, 1.35), (0.75, -1.35)];

struct Rig {
    body: Body,
    position: Vec3,
    suspension: Suspension,
    /// The bump's height, m, under the front left wheel.
    bump: f64,
    /// Once the tyre model has run: it starts them rolling with the car.
    wheels: Option<[Wheel; 4]>,
}

/// The load on a wheel and the compression that carries it in the stock game.
fn load_and_rest() -> (f64, f64) {
    let load = MASS * GRAVITY / 4.0;
    (load, TRAVEL * load / (40.0 * MASS * 1.3 * 0.5))
}

/// Where the suspension lines start, from the centre of mass, so that the car rests with it at
/// [`HEIGHT`].
fn line_top() -> f64 {
    LINE - load_and_rest().1 - HEIGHT
}

impl Rig {
    fn new() -> Self {
        let (load, rest) = load_and_rest();
        let spring = Spring::new(load, rest, TRAVEL, 1.5, GRAVITY);
        let corner = Corner {
            spring,
            damper: Damper::new(&spring, GRAVITY, 0.25, 0.4),
        };
        Self {
            body: Body {
                mass: MASS,
                inertia: Inertia {
                    pitch: 4000.0,
                    roll: 0.2 * MASS * 1.5 * 1.5,
                    yaw: 4000.0,
                },
                axes: Axes {
                    right: Vec3::new(1.0, 0.0, 0.0),
                    forward: Vec3::new(0.0, 1.0, 0.0),
                    up: Vec3::UP,
                },
                velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
            },
            position: Vec3::new(0.0, 0.0, HEIGHT),
            suspension: Suspension {
                corners: [corner; 4],
                anti_roll: 0.0,
            },
            bump: 0.0,
            wheels: None,
        }
    }

    fn contacts(&self) -> [Option<Contact>; 4] {
        let Axes { right, forward, up } = self.body.axes;
        std::array::from_fn(|i| {
            let (x, y) = WHEELS[i];
            let top = right * x + forward * y + up * line_top();
            let ground = if i == 0 { self.bump } else { 0.0 };
            let along = (self.position.z + top.z - ground) / up.z;
            (along < LINE).then(|| Contact {
                arm: top - up * along,
                normal: Vec3::UP,
                ground_velocity: Vec3::ZERO,
                compression: LINE - along,
            })
        })
    }

    /// One frame of `dt` seconds with the tyres accelerating the car at `tyres`, given in the
    /// car's right and forward.
    fn frame(&mut self, dt: f64, tyres: (f64, f64)) {
        let time_step = dt * 50.0;
        // The game's gravity and turn damping, then what the hook does with them.
        self.body.velocity.z -= GRAVITY * dt;
        self.body.angular_velocity = self.body.angular_velocity * 0.99_f64.powf(time_step);
        let contacts = self.contacts();
        self.body.velocity.z += GRAVITY * dt;
        self.suspension
            .step(&mut self.body, &contacts, GRAVITY, dt)
            .expect("a finite step");

        // The tyres: a change of velocity, with the turn that goes with it.
        let grounded: Vec<Vec3> = contacts.iter().flatten().map(|c| c.arm).collect();
        if !grounded.is_empty() {
            let arm = grounded.iter().fold(Vec3::ZERO, |sum, &arm| sum + arm)
                * (1.0 / grounded.len() as f64);
            let flat = |v: Vec3| Vec3::new(v.x, v.y, 0.0).normalized().unwrap();
            let delta = (flat(self.body.axes.right) * tyres.0
                + flat(self.body.axes.forward) * tyres.1)
                * dt;
            self.body.velocity += delta;
            self.body.angular_velocity += self.body.ground_force_turn(delta, Vec3::ZERO, arm);
        }

        self.integrate(dt);
    }

    /// Only the height matters on a flat road; the car is turned by its angular velocity.
    fn integrate(&mut self, dt: f64) {
        self.position.z += self.body.velocity.z * dt;
        let turn = self.body.angular_velocity * dt;
        let Axes { right, forward, .. } = self.body.axes;
        let forward = (forward + turn.cross(forward)).normalized().unwrap();
        let right = right + turn.cross(right);
        let right = (right - forward * right.dot(forward)).normalized().unwrap();
        self.body.axes = Axes {
            right,
            forward,
            up: right.cross(forward),
        };
    }

    fn run(&mut self, seconds: f64, fps: f64, tyres: (f64, f64)) {
        for _ in 0..(seconds * fps) as u32 {
            self.frame(1.0 / fps, tyres);
        }
    }

    /// Degrees, right side down.
    fn roll(&self) -> f64 {
        (-self.body.axes.right.z)
            .atan2(self.body.axes.up.z)
            .to_degrees()
    }

    /// Degrees, nose up.
    fn pitch(&self) -> f64 {
        self.body.axes.forward.z.asin().to_degrees()
    }

    fn assert_at_rest(&self, context: &str) {
        assert!(
            (self.position.z - HEIGHT).abs() < 0.001,
            "{context}: height {}",
            self.position.z
        );
        assert!(
            self.roll().abs() < 0.1 && self.pitch().abs() < 0.1,
            "{context}: roll {} pitch {}",
            self.roll(),
            self.pitch()
        );
        assert!(self.body.velocity.z.abs() < 0.01, "{context}");
    }
}

const RATES: [f64; 4] = [20.0, 30.0, 60.0, 120.0];

#[test]
fn it_rests_at_the_stock_ride_height() {
    for fps in RATES {
        let mut rig = Rig::new();
        rig.run(5.0, fps, (0.0, 0.0));
        rig.assert_at_rest(&format!("{fps} fps"));
    }
}

#[test]
fn it_leans_in_a_turn() {
    for fps in [30.0, 60.0, 120.0] {
        let mut rig = Rig::new();
        // To the left, so the right side goes down.
        rig.run(4.0, fps, (-9.0, 0.0));
        assert!(
            (5.5..=7.0).contains(&rig.roll()),
            "{fps} fps: {}",
            rig.roll()
        );
    }
}

#[test]
fn it_dives_under_braking_and_squats_under_power() {
    for fps in [30.0, 60.0, 120.0] {
        let mut rig = Rig::new();
        rig.run(4.0, fps, (0.0, -9.0));
        assert!(
            (-2.1..=-1.4).contains(&rig.pitch()),
            "{fps} fps: {}",
            rig.pitch()
        );
        rig.run(4.0, fps, (0.0, 5.0));
        assert!(rig.pitch() > 0.8, "{fps} fps: {}", rig.pitch());
    }
}

#[test]
fn it_settles_after_a_drop_and_a_bump() {
    for fps in RATES {
        let mut rig = Rig::new();
        rig.position.z += 1.0;
        rig.run(6.0, fps, (0.0, 0.0));
        rig.assert_at_rest(&format!("drop at {fps} fps"));

        rig.bump = 0.12;
        rig.run(0.15, fps, (0.0, 0.0));
        rig.bump = 0.0;
        rig.run(6.0, fps, (0.0, 0.0));
        rig.assert_at_rest(&format!("bump at {fps} fps"));
    }
}

#[test]
fn hard_cornering_does_not_tip_it_over() {
    for fps in RATES {
        let mut rig = Rig::new();
        rig.run(5.0, fps, (15.0, 0.0));
        assert!(rig.roll().abs() < 20.0, "{fps} fps: {}", rig.roll());
    }
}

/// What the driver does to the rig's tyres.
#[derive(Clone, Copy)]
struct Driver {
    steer: f64,
    /// The engine's force on each rear wheel, N.
    drive: f64,
    /// Each wheel's brake, N.
    brake: f64,
    /// Locks the rear wheels.
    handbrake: bool,
}

impl Rig {
    /// One frame with the tyre model in place of a given acceleration. Returns each wheel's
    /// state.
    fn drive(&mut self, dt: f64, driver: Driver, grip: (f64, f64)) -> [WheelState; 4] {
        let time_step = dt * 50.0;
        self.body.velocity.z -= GRAVITY * dt;
        self.body.angular_velocity = self.body.angular_velocity * 0.99_f64.powf(time_step);
        let contacts = self.contacts();
        self.body.velocity.z += GRAVITY * dt;
        let loads = self
            .suspension
            .step(&mut self.body, &contacts, GRAVITY, dt)
            .expect("a finite step");
        let tyres: [Option<Tyre>; 4] = std::array::from_fn(|i| {
            let contact = contacts[i]?;
            let front = i % 2 == 0;
            let steer = if front { driver.steer } else { 0.0 };
            let forward = self.body.axes.forward;
            let forward = Vec3::new(forward.x, forward.y, 0.0).normalized()?;
            let left = Vec3::UP.cross(forward);
            Some(Tyre {
                arm: contact.arm,
                forward: forward * steer.cos() + left * steer.sin(),
                left: left * steer.cos() - forward * steer.sin(),
                ground_velocity: Vec3::ZERO,
                load: loads[i],
                static_load: MASS * GRAVITY / 4.0,
                grip: if front { grip.0 } else { grip.1 },
                sliding: 0.75,
            })
        });
        let rolling = self.body.velocity.dot(self.body.axes.forward) / RADIUS;
        let wheels = self.wheels.get_or_insert(
            [Wheel {
                speed: rolling,
                radius: RADIUS,
                inertia: 1.2,
                brake: 0.0,
                locked: false,
            }; 4],
        );
        for (i, wheel) in wheels.iter_mut().enumerate() {
            let front = i % 2 == 0;
            wheel.brake = driver.brake * RADIUS;
            wheel.locked = driver.handbrake && !front;
        }
        let push = driver.drive * RADIUS;
        let mut torques = Steady([0.0, push, 0.0, push]);
        let stepped =
            step_tyres(&mut self.body, &tyres, wheels, &mut torques, dt).expect("a finite step");
        self.integrate(dt);
        stepped.states
    }

    fn speed(&self) -> f64 {
        self.body.velocity.x.hypot(self.body.velocity.y)
    }

    /// Set off along y at `speed`, then turn for `seconds`, holding the speed with the rear
    /// wheels. Returns the yaw rate and the sideways acceleration at the end.
    fn corner(&mut self, fps: f64, speed: f64, steer: f64, grip: (f64, f64)) -> (f64, f64) {
        self.body.velocity.y = speed;
        for _ in 0..(4.0 * fps) as u32 {
            let drive = ((speed - self.speed()) * MASS).clamp(0.0, 4000.0);
            self.drive(
                1.0 / fps,
                Driver {
                    steer,
                    drive,
                    brake: 0.0,
                    handbrake: false,
                },
                grip,
            );
        }
        let yaw = self.body.angular_velocity.z;
        (yaw, yaw * self.speed())
    }
}

/// A friction coefficient of 0.6 at 20 m/s² of gravity: 12 m/s².
const GRIP: (f64, f64) = (0.6, 0.6);

#[test]
fn hard_steering_corners_close_to_the_grip() {
    for fps in [30.0, 60.0] {
        let (yaw, sideways) = Rig::new().corner(fps, 25.0, 0.2, GRIP);
        assert!(yaw > 0.0, "{fps} fps: turns left");
        assert!(
            (8.5..=12.5).contains(&sideways),
            "{fps} fps: {sideways} m/s²"
        );
    }
}

#[test]
fn it_corners_the_same_at_any_frame_rate() {
    let at = |fps| Rig::new().corner(fps, 20.0, 0.06, GRIP).0;
    let (slow, fast) = (at(30.0), at(60.0));
    assert!((slow - fast).abs() < 0.05 * fast, "{slow} {fast}");
}

#[test]
fn grip_at_the_front_or_the_rear_sets_the_balance() {
    let yaw = |grip| Rig::new().corner(60.0, 20.0, 0.12, grip).0;
    let neutral = yaw(GRIP);
    let understeer = yaw((0.5, 0.65));
    assert!(understeer < 0.95 * neutral, "{understeer} {neutral}");
}

/// The grip of the Stallion, 0.88 on average with the rear just ahead of the front.
const STALLION: (f64, f64) = (0.862, 0.898);
/// About 122 km/h.
const FAST: f64 = 34.0;

impl Rig {
    /// How far the car points away from the way it is going, degrees.
    fn slide(&self) -> f64 {
        let forward = self.body.axes.forward;
        forward
            .cross(self.body.velocity)
            .z
            .atan2(forward.dot(self.body.velocity))
            .to_degrees()
    }

    /// Drive with the keys: each of `keys` for its time, after which nothing is pressed until
    /// `seconds`. The engine holds the speed until the brakes are used. Returns the furthest
    /// the car slid while still moving.
    fn keys(&mut self, fps: f64, keys: &[Press], seconds: f64) -> f64 {
        let steering = Steering {
            lock: 0.61,
            front_distance: 1.35,
            peak_acceleration: 17.6,
        };
        let dt = 1.0 / fps;
        let speed = self.speed();
        let mut rack = Rack::default();
        // Where the game's ramp has got to, from -1 to 1.
        let mut ramp: f64 = 0.0;
        let mut furthest: f64 = 0.0;
        let mut braked = false;
        for frame in 0..(seconds * fps) as u32 {
            let time = f64::from(frame) * dt;
            let mut start = 0.0;
            let mut now = Press::default();
            for &press in keys {
                if time >= start && time < start + press.seconds {
                    now = press;
                }
                start += press.seconds;
            }
            braked |= now.brake || now.handbrake || now.floored > 0.0;
            ramp += (now.steer - ramp).clamp(-dt / 0.2, dt / 0.2);
            let forward = self.body.axes.forward;
            let travel = Travel {
                forward: self.body.velocity.dot(forward),
                left: self.body.velocity.dot(Vec3::UP.cross(forward)),
            };
            let drive = if now.floored > 0.0 {
                now.floored / RADIUS
            } else if braked && time < start {
                0.0
            } else {
                ((speed - self.speed()) * MASS).clamp(0.0, 2200.0) / 2.0
            };
            let driver = Driver {
                steer: steering.wheels(&mut rack, steering.lock * ramp, travel, dt),
                drive,
                brake: if now.brake { 3400.0 } else { 0.0 },
                handbrake: now.handbrake,
            };
            self.drive(dt, driver, STALLION);
            if self.speed() > 5.0 {
                furthest = furthest.max(self.slide().abs());
            }
        }
        furthest
    }
}

/// Keys held together for some seconds.
#[derive(Debug, Clone, Copy, Default)]
struct Press {
    seconds: f64,
    /// 1 left, -1 right.
    steer: f64,
    brake: bool,
    handbrake: bool,
    /// The engine's torque on each rear wheel, N m, in place of holding the speed.
    floored: f64,
}

/// A steering key, or none.
const fn steer(seconds: f64, steer: f64) -> Press {
    Press {
        seconds,
        steer,
        brake: false,
        handbrake: false,
        floored: 0.0,
    }
}

impl Press {
    const fn floored(mut self, torque: f64) -> Self {
        self.floored = torque;
        self
    }

    const fn braking(mut self) -> Self {
        self.brake = true;
        self
    }

    const fn on_the_handbrake(mut self) -> Self {
        self.handbrake = true;
        self
    }
}

#[test]
fn a_keyboard_driver_keeps_the_car() {
    let cases: [(&str, &[Press]); 4] = [
        ("tap", &[steer(0.25, 1.0)]),
        ("hold", &[steer(2.0, 1.0)]),
        ("hold, then counter", &[steer(1.5, 1.0), steer(0.5, -1.0)]),
        (
            "slalom",
            &[
                steer(0.6, 1.0),
                steer(0.6, -1.0),
                steer(0.6, 1.0),
                steer(0.6, -1.0),
            ],
        ),
    ];
    for fps in [30.0, 60.0] {
        for speed in [12.0, 20.0, FAST, 45.0] {
            for (name, keys) in cases {
                // At 162 km/h a slalom is meant to throw it about.
                if speed > FAST && name == "slalom" {
                    continue;
                }
                let mut rig = Rig::new();
                rig.body.velocity.y = speed;
                let furthest = rig.keys(fps, keys, 7.0);
                let (end, yaw) = (rig.slide(), rig.body.angular_velocity.z);
                let case = format!("{fps} fps, {speed} m/s, {name}");
                assert!(furthest < 25.0, "{case}: slid to {furthest}°");
                assert!(end.abs() < 1.0, "{case}: still at {end}°");
                assert!(yaw.abs() < 0.03, "{case}: still turning {yaw}");
            }
        }
    }
}

#[test]
fn it_turns_tightly_and_leans_over_in_town() {
    // About 45 and 60 km/h with a key held: the radius, m, and the lean.
    for (speed, widest) in [(12.0, 8.0), (16.0, 14.0)] {
        let mut rig = Rig::new();
        rig.body.velocity.y = speed;
        rig.keys(60.0, &[steer(3.0, 1.0)], 3.0);
        let radius = rig.speed() / rig.body.angular_velocity.z;
        assert!(radius < widest, "{speed} m/s: {radius} m");
        let lean = rig.roll().abs();
        assert!((6.0..=11.0).contains(&lean), "{speed} m/s: {lean}°");
    }
}

#[test]
fn a_held_key_corners_near_the_grip_at_speed() {
    let mut rig = Rig::new();
    rig.body.velocity.y = FAST;
    rig.keys(60.0, &[steer(3.0, 1.0)], 3.0);
    let sideways = rig.body.angular_velocity.z * rig.speed();
    assert!((13.0..=18.0).contains(&sideways), "{sideways} m/s²");
}

#[test]
fn it_can_be_provoked_at_speed_and_caught() {
    let cases: [(&str, &[Press]); 2] = [
        (
            "braking in a turn",
            &[steer(0.5, 1.0), steer(1.0, 1.0).braking()],
        ),
        (
            "a dab of handbrake",
            &[steer(0.3, 1.0), steer(0.2, 1.0).on_the_handbrake()],
        ),
    ];
    for fps in [30.0, 60.0] {
        for (name, keys) in cases {
            let mut rig = Rig::new();
            rig.body.velocity.y = FAST;
            let furthest = rig.keys(fps, keys, 7.0);
            let case = format!("{fps} fps, {name}");
            assert!(
                (10.0..45.0).contains(&furthest),
                "{case}: slid to {furthest}°"
            );
            let end = rig.slide();
            assert!(end.abs() < 2.0, "{case}: still at {end}°");
        }
    }
}

/// The keys held down in turn, left first, each for `seconds`.
fn sawing(seconds: f64, times: usize) -> Vec<Press> {
    (0..times)
        .map(|i| steer(seconds, if i % 2 == 0 { 1.0 } else { -1.0 }))
        .collect()
}

#[test]
fn sawing_at_the_keys_unsettles_it_at_speed_and_not_in_town() {
    for fps in [30.0, 60.0] {
        let slid = |speed: f64| {
            let mut rig = Rig::new();
            rig.body.velocity.y = speed;
            (rig.keys(fps, &sawing(0.8, 7), 10.0), rig.slide().abs())
        };
        let (fast, end) = slid(FAST);
        assert!(fast > 30.0, "{fps} fps: only {fast}°");
        assert!(end < 2.0, "{fps} fps: still at {end}°");
        let (town, _) = slid(16.0);
        assert!(town < 10.0, "{fps} fps: {town}° in town");
    }
}

#[test]
fn a_thrown_car_catches_itself_when_the_keys_are_let_go() {
    for fps in [30.0, 60.0] {
        let mut rig = Rig::new();
        rig.body.velocity = Vec3::new(30.0 * 0.34, 30.0 * 0.94, 0.0);
        rig.body.angular_velocity.z = 0.6;
        rig.keys(fps, &[], 4.0);
        let end = rig.slide();
        assert!(end.abs() < 2.0, "{fps} fps: still at {end}°");
    }
}

#[test]
fn braking_stops_it_in_a_straight_line() {
    for fps in [30.0, 60.0] {
        let mut rig = Rig::new();
        rig.body.velocity.y = 30.0;
        let driver = Driver {
            steer: 0.0,
            drive: 0.0,
            brake: 12_000.0,
            handbrake: false,
        };
        let mut seconds = 0.0;
        while rig.speed() > 0.1 && seconds < 10.0 {
            rig.drive(1.0 / fps, driver, GRIP);
            seconds += 1.0 / fps;
        }
        // At 12 m/s² of grip, less what the load costs: about 2.7 s.
        assert!((2.3..3.5).contains(&seconds), "{fps} fps: {seconds} s");
        assert!(rig.body.angular_velocity.z.abs() < 0.01);
    }
}

#[test]
fn flooring_it_in_a_turn_swings_the_rear_out_and_lifting_off_catches_it() {
    for fps in [30.0, 60.0] {
        let slid = |torque: f64| {
            let mut rig = Rig::new();
            rig.body.velocity.y = 20.0;
            let furthest = rig.keys(fps, &[steer(1.4, 1.0).floored(torque)], 7.0);
            (furthest, rig.slide().abs())
        };
        // Short of what the tyres hold, then well past it: a V8 in a low gear.
        let (held, _) = slid(1000.0);
        assert!(held < 10.0, "{fps} fps: {held}°");
        let (furthest, end) = slid(2000.0);
        assert!((15.0..60.0).contains(&furthest), "{fps} fps: {furthest}°");
        assert!(end < 2.0, "{fps} fps: still at {end}°");
    }
}
