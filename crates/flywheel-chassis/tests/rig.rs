//! A car on a flat road, run in the order San Andreas runs one: gravity and turn damping for the
//! whole frame, the suspension, the tyres' force, then the position. The figures are the plan's,
//! but for the lean: the static balance of the plan's formulas at 9 m/s² is 7.4°, a little past
//! the 6.6 to 7.2° its prototype gave, and the tyres' force acting after the suspension adds to
//! it at low frame rates.

use flywheel_chassis::{Axes, Body, Contact, Corner, Damper, Inertia, Spring, Suspension, Vec3};

const GRAVITY: f64 = 20.0;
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
        let spring = Spring::new(load, rest, TRAVEL, 1.3, GRAVITY);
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

        // Only the height matters on a flat road; the car is turned by its angular velocity.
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
            (7.4..=8.3).contains(&rig.roll()),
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
            (-2.5..=-2.0).contains(&rig.pitch()),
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
