//! What the stock handling and the model's suspension lines say about a car.
//!
//! The game's spring is linear from fully extended: each wheel pushes with
//! `40 * mass * force_level * bias * x / spring_length` newtons, where `x` is the compression in
//! metres and `bias` is the handling's for the front and one minus it for the rear.

use std::{f32::consts::TAU, fmt};

use flywheel_chassis::{Corner, Damper, Inertia, Spring, Steering, Suspension};

use super::{PhysicsSettings, TyreSetup};

/// The game's gravity, m/s²: 0.008 per time step².
const GRAVITY: f32 = 20.0;
/// The stock tyres' peak acceleration on a dry road per unit of traction multiplier, m/s²,
/// derived from the game's code.
const STOCK_GRIP: f32 = 45.0;
/// The springs' bounce frequency, Hz, before the settings scale it.
const FREQUENCY: f64 = 1.5;
/// The dampers' ratios to critical, in compression and in rebound.
const DAMPING: (f64, f64) = (0.25, 0.4);
/// The rest compression allowed: at least this, m, and at most this share of the travel.
const REST: (f64, f64) = (0.03, 0.8);
/// The roll inertia, as a share of mass times track squared.
const ROLL_INERTIA: f64 = 0.2;
/// The tyres' peak acceleration aimed for, per unit of traction multiplier, m/s².
const PEAK: f64 = 22.0;
/// What the stock grip is scaled by to get there, from the measured stock grip, in the frames
/// that still run the game's tyres.
const GRIP_SCALE: f64 = 0.65;
/// How much more grip the rear has than the front at an even traction bias, as a share of
/// their mean either way, how much of the handling's bias counts, and the bounds of the
/// result. The rear is never short of the front, which would spin the car from a tap of the
/// brake, but not far ahead either, so that it can still be provoked.
const BALANCE: f64 = 0.04;
const BIAS_WEIGHT: f64 = 0.4;
const BALANCE_RANGE: (f64, f64) = (0.01, 0.06);
/// The gravity the peak acceleration is meant under, m/s².
const GRAVITY_OF_PEAK: f64 = 20.0;
/// How far a suspension line's height may be from the line length the car says it has, metres.
const LINE_TOLERANCE: f32 = 0.001;

/// One wheel's collision line: where the suspension starts and the lowest point the wheel
/// reaches, in the car's axes (x right, y forward, z up).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SuspensionLine {
    pub start: [f32; 3],
    pub end: [f32; 3],
}

/// What a car's physics comes from. The arrays are front left, rear left, front right, rear
/// right.
#[derive(Debug, Clone, Copy)]
pub struct Stock {
    pub mass: f32,
    pub centre_of_mass: [f32; 3],
    pub force_level: f32,
    /// The front's share of the spring force.
    pub bias: f32,
    /// The game's one moment of inertia, kg m².
    pub turn_mass: f32,
    pub traction_multiplier: f32,
    /// The front's share of the traction, 0.5 being even.
    pub traction_bias: f32,
    /// The share of the peak grip left when sliding.
    pub traction_loss: f32,
    /// The front's share of the braking.
    pub brake_bias: f32,
    /// The most the front wheels turn, degrees.
    pub steering_lock: f32,
    /// `F`, `R` or `4`.
    pub drive_type: u8,
    pub handling_flags: u32,
    pub lines: [SuspensionLine; 4],
    pub spring_length: [f32; 4],
    pub line_length: [f32; 4],
}

/// One axle of a car at rest on flat ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axle {
    /// The weight on each of its wheels, N.
    pub load: f32,
    /// The stock spring's compression under that load, metres.
    pub rest: f32,
    /// How fast the stock spring bounces that load, Hz.
    pub frequency: f32,
    pub track: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geometry {
    pub front: Axle,
    pub rear: Axle,
    pub wheelbase: f32,
    /// The stock tyres' peak acceleration on a dry road, m/s².
    pub stock_grip: f32,
}

/// What the physics runs a car with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Setup {
    pub suspension: Suspension,
    pub inertia: Inertia,
    pub steering: Steering,
    pub tyres: TyreSetup,
    /// What the game's tyre forces are multiplied by, where they are still used.
    pub tyre_scale: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DeriveError {
    /// The suspension lines are not the ones this car uses.
    Lines {
        wheel: usize,
        height: f32,
        length: f32,
    },
    /// A value the numbers cannot be worked out from.
    Unusable(&'static str),
}

impl fmt::Display for DeriveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Lines {
                wheel,
                height,
                length,
            } => write!(
                f,
                "collision line check failed: wheel {wheel} is {height:.4} m high, the car says {length:.4} m"
            ),
            Self::Unusable(what) => write!(f, "unusable {what}"),
        }
    }
}

impl Stock {
    /// Whether the lines read from the model are the ones the car's suspension uses.
    pub fn check_lines(&self) -> Result<(), DeriveError> {
        for (wheel, (line, &length)) in self.lines.iter().zip(&self.line_length).enumerate() {
            let height = line.start[2] - line.end[2];
            let error = (height - length).abs();
            if error.is_nan() || error > LINE_TOLERANCE {
                return Err(DeriveError::Lines {
                    wheel,
                    height,
                    length,
                });
            }
        }
        Ok(())
    }

    /// The stock ride height on softer springs, with an inertia of its own in roll and less
    /// grip. `gravity` is the game's, m/s².
    pub fn setup(&self, settings: &PhysicsSettings, gravity: f64) -> Result<Setup, DeriveError> {
        let geometry = self.geometry()?;
        let corner = |axle: Axle, wheel: usize| {
            let travel = f64::from(self.spring_length[wheel]);
            let rest = f64::from(axle.rest).max(REST.0).min(REST.1 * travel);
            let spring = Spring::new(
                f64::from(axle.load),
                rest,
                travel,
                FREQUENCY * settings.stiffness,
                gravity,
            );
            Corner {
                spring,
                damper: Damper::new(
                    &spring,
                    gravity,
                    DAMPING.0 * settings.damping,
                    DAMPING.1 * settings.damping,
                ),
            }
        };
        let lock = f64::from(self.steering_lock).to_radians();
        let turn_mass = f64::from(self.turn_mass);
        let track = f64::from(geometry.front.track + geometry.rear.track) / 2.0;
        let roll = ROLL_INERTIA * f64::from(self.mass) * track * track;
        let peak = PEAK * f64::from(self.traction_multiplier) * settings.grip;
        let usable = |value: f64| value.is_finite() && value > 0.0;
        if !usable(lock) {
            return Err(DeriveError::Unusable("steering lock"));
        }
        if !usable(turn_mass) {
            return Err(DeriveError::Unusable("turn mass"));
        }
        if !usable(peak) || !usable(gravity) {
            return Err(DeriveError::Unusable("grip or gravity"));
        }
        let (front, rear) = (geometry.front, geometry.rear);
        let coefficient = peak / GRAVITY_OF_PEAK;
        let bias = f64::from(self.traction_bias) - 0.5;
        let rear_lead = (BALANCE - bias * BIAS_WEIGHT).clamp(BALANCE_RANGE.0, BALANCE_RANGE.1);
        let brake_bias = self.brake_bias.clamp(0.0, 1.0);
        let tyres = TyreSetup {
            grip: (
                coefficient * (1.0 - rear_lead),
                coefficient * (1.0 + rear_lead),
            ),
            sliding: f64::from(self.traction_loss).clamp(0.3, 1.0),
            static_load: [front.load, rear.load, front.load, rear.load].map(f64::from),
            brake_bias: (2.0 * brake_bias, 2.0 - 2.0 * brake_bias),
            drive_type: self.drive_type,
            traction_multiplier: self.traction_multiplier,
            mass: self.mass,
            handling_flags: self.handling_flags,
        };
        Ok(Setup {
            suspension: Suspension {
                corners: [
                    corner(front, 0),
                    corner(rear, 1),
                    corner(front, 2),
                    corner(rear, 3),
                ],
                anti_roll: settings.anti_roll,
            },
            inertia: Inertia {
                pitch: turn_mass,
                roll,
                yaw: turn_mass,
            },
            steering: Steering {
                lock,
                front_distance: f64::from(
                    (self.lines[0].start[1] + self.lines[2].start[1]) / 2.0
                        - self.centre_of_mass[1],
                ),
                peak_acceleration: peak,
            },
            tyres,
            tyre_scale: (GRIP_SCALE * settings.grip) as f32,
        })
    }

    pub fn geometry(&self) -> Result<Geometry, DeriveError> {
        self.check_lines()?;
        let positive = |value: f32, what| {
            if value.is_finite() && value > 0.0 {
                Ok(value)
            } else {
                Err(DeriveError::Unusable(what))
            }
        };
        let mass = positive(self.mass, "mass")?;
        let force_level = positive(self.force_level, "suspension force")?;

        let [front_left, rear_left, front_right, rear_right] = self.lines.map(|line| line.start);
        let front_y = (front_left[1] + front_right[1]) / 2.0;
        let rear_y = (rear_left[1] + rear_right[1]) / 2.0;
        let wheelbase = positive(front_y - rear_y, "wheelbase")?;
        let front_share = positive(
            (self.centre_of_mass[1] - rear_y) / wheelbase,
            "centre of mass",
        )?;

        let axle = |share: f32, bias: f32, wheel: usize, track: f32| {
            let spring = positive(self.spring_length[wheel], "spring length")?;
            let bias = positive(bias, "suspension bias")?;
            let load = mass * GRAVITY * positive(share, "centre of mass")? / 2.0;
            let stiffness = 40.0 * mass * force_level * bias / spring;
            Ok(Axle {
                load,
                rest: load / stiffness,
                frequency: (stiffness / (load / GRAVITY)).sqrt() / TAU,
                track: positive(track, "track")?,
            })
        };
        Ok(Geometry {
            front: axle(front_share, self.bias, 0, front_right[0] - front_left[0])?,
            rear: axle(
                1.0 - front_share,
                1.0 - self.bias,
                1,
                rear_right[0] - rear_left[0],
            )?,
            wheelbase,
            stock_grip: STOCK_GRIP * self.traction_multiplier,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stock() -> Stock {
        let line = |x, y| SuspensionLine {
            start: [x, y, 0.0],
            end: [x, y, -0.8],
        };
        Stock {
            mass: 1700.0,
            centre_of_mass: [0.0, 0.0, -0.1],
            force_level: 1.3,
            bias: 0.5,
            turn_mass: 4000.0,
            traction_multiplier: 0.7,
            traction_bias: 0.5,
            traction_loss: 0.85,
            brake_bias: 0.55,
            steering_lock: 35.0,
            drive_type: b'R',
            handling_flags: 0,
            lines: [
                line(-0.75, 1.35),
                line(-0.75, -1.35),
                line(0.75, 1.35),
                line(0.75, -1.35),
            ],
            spring_length: [0.5; 4],
            line_length: [0.8; 4],
        }
    }

    fn close(value: f32, expected: f32) {
        assert!(
            (value - expected).abs() < expected.abs() * 1e-3 + 1e-6,
            "{value} is not {expected}"
        );
    }

    #[test]
    fn a_balanced_car_rests_at_a_quarter_of_the_spring_over_the_force_level() {
        let geometry = stock().geometry().unwrap();
        for axle in [geometry.front, geometry.rear] {
            close(axle.load, 1700.0 * 20.0 / 4.0);
            close(axle.rest, 0.5 / (4.0 * 1.3));
            close(axle.frequency, (80.0_f32 * 1.3 / 0.5).sqrt() / TAU);
            close(axle.track, 1.5);
        }
        close(geometry.wheelbase, 2.7);
        close(geometry.stock_grip, 31.5);
    }

    #[test]
    fn the_axle_nearer_the_centre_of_mass_carries_more() {
        let mut stock = stock();
        stock.centre_of_mass[1] = 0.27;
        let geometry = stock.geometry().unwrap();
        close(geometry.front.load, 1700.0 * 10.0 * 0.6);
        close(geometry.rear.load, 1700.0 * 10.0 * 0.4);
        // With an even spring bias, the loaded end sits lower and bounces slower.
        assert!(geometry.front.rest > geometry.rear.rest);
        assert!(geometry.front.frequency < geometry.rear.frequency);
    }

    #[test]
    fn lines_that_do_not_match_the_car_are_refused() {
        let mut stock = stock();
        stock.lines[2].end[2] = -0.81;
        assert!(matches!(
            stock.geometry(),
            Err(DeriveError::Lines { wheel: 2, .. })
        ));
        stock.lines[2].end[2] = f32::NAN;
        assert!(stock.check_lines().is_err());
    }

    #[test]
    fn the_rear_grips_a_little_more_whatever_the_handling_says() {
        for bias in [0.0, 0.3, 0.5, 0.55, 0.7, 1.0] {
            let mut stock = stock();
            stock.traction_bias = bias;
            let setup = stock.setup(&PhysicsSettings::default(), 20.0).unwrap();
            let (front, rear) = setup.tyres.grip;
            assert!(rear > 1.015 * front, "{bias}: {front} {rear}");
            assert!(rear < 1.14 * front, "{bias}: {front} {rear}");
        }
    }

    #[test]
    fn the_setup_keeps_the_ride_height_and_scales_with_the_settings() {
        let stock = stock();
        let setup = stock.setup(&PhysicsSettings::default(), 20.0).unwrap();
        for corner in setup.suspension.corners {
            assert!((corner.spring.load() - 8500.0).abs() < 0.1);
            assert!((corner.spring.rest() - 0.5 / 5.2).abs() < 1e-6);
        }
        assert_eq!(setup.inertia.pitch, 4000.0);
        assert!((setup.inertia.roll - 0.2 * 1700.0 * 2.25).abs() < 0.1);
        assert!((setup.steering.peak_acceleration - 15.4).abs() < 1e-4);
        // The rear grips a little more than the front.
        assert!((setup.tyres.grip.0 - 0.77 * 0.96).abs() < 1e-6);
        assert!((setup.tyres.grip.1 - 0.77 * 1.04).abs() < 1e-6);
        assert!((setup.tyres.brake_bias.0 - 1.1).abs() < 1e-6);
        assert!((setup.steering.front_distance - 1.35).abs() < 1e-6);
        assert!((setup.steering.lock - 35.0_f64.to_radians()).abs() < 1e-6);
        assert!((setup.tyre_scale - 0.65).abs() < 1e-6);

        let harder = PhysicsSettings {
            grip: 1.5,
            stiffness: 1.5,
            anti_roll: 0.5,
            ..PhysicsSettings::default()
        };
        let other = stock.setup(&harder, 20.0).unwrap();
        assert!((other.tyre_scale - 0.975).abs() < 1e-6);
        assert!(
            other.suspension.corners[0].spring.rate() > setup.suspension.corners[0].spring.rate()
        );
        assert_eq!(other.suspension.anti_roll, 0.5);
    }

    #[test]
    fn a_car_without_a_turn_mass_gets_no_setup() {
        let mut stock = stock();
        stock.turn_mass = 0.0;
        assert!(stock.setup(&PhysicsSettings::default(), 20.0).is_err());
    }

    #[test]
    fn unusable_handling_is_refused() {
        for broken in [
            |s: &mut Stock| s.mass = 0.0,
            |s: &mut Stock| s.force_level = f32::NAN,
            |s: &mut Stock| s.bias = 1.0,
            |s: &mut Stock| s.centre_of_mass[1] = 2.0,
            |s: &mut Stock| s.spring_length = [0.0; 4],
        ] {
            let mut stock = stock();
            broken(&mut stock);
            assert!(matches!(stock.geometry(), Err(DeriveError::Unusable(_))));
        }
    }
}
