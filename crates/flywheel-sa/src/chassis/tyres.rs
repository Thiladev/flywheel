//! What the game asks of each wheel, turned into what the tyre model takes: the grip on this
//! surface, the engine's and the brake's force, and the wheel's state in the game's numbers.

use flywheel_chassis::{Wheel, WheelState};

/// The handling flag of a handbrake that steers the rear wheels instead of locking them.
const HANDBRAKE_STEERS: u32 = 0x40;
/// Nitro installed; its absence lets burnouts heat the rear tyres.
const NITRO: u32 = 0x8_0000;
const OFFROAD: u32 = 0x10_0000;
const OFFROAD_2: u32 = 0x20_0000;
/// The traction the game passes for the player's car, per unit of traction multiplier. Anything
/// else is a cheat or a mode at work, which the grip keeps.
const STOCK_TRACTION: f32 = 0.001;
/// The game asks the handling's deceleration of every wheel, four times what a car could do with
/// it. The brakes are sized so that all four together, full on, ask for this many times the
/// handling's figure: a little more than a dry road gives, so that the fronts can be locked.
const BRAKES: f64 = 2.2;

/// A car wheel's inertia, kg m², at this radius, m, on a car of this mass, kg.
const WHEEL: (f64, f64, f64) = (1.2, 0.33, 1500.0);
/// How far the mass scales it: a kart's wheels and a truck's.
const WHEEL_MASS: (f64, f64) = (0.7, 4.0);

/// What a car's tyres are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TyreSetup {
    /// The friction coefficient at the static load, front and rear.
    pub grip: (f64, f64),
    /// The share of the peak left when sliding.
    pub sliding: f64,
    /// Each wheel's load at rest, N: front left, rear left, front right, rear right.
    pub static_load: [f64; 4],
    /// The brake's share at each axle, 1 being even.
    pub brake_bias: (f32, f32),
    /// `F`, `R` or `4`.
    pub drive_type: u8,
    pub traction_multiplier: f32,
    pub mass: f32,
    pub handling_flags: u32,
}

/// The arguments of one `ProcessCarWheelPair` call that the tyres use.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxleDemand {
    /// Rad, positive to the left; below -100 for an axle that does not steer.
    pub steer: f32,
    pub traction: f32,
    /// The change of speed each driven wheel is to give this frame, game units.
    pub acceleration: f32,
    /// The same for the brake.
    pub brake: f32,
}

/// The ground and the car around one wheel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    /// The surface's grip against dry road.
    pub surface: f32,
    /// What rain makes of it.
    pub wet: f32,
    /// Sand, gravel, grass: rather than road.
    pub loose: bool,
    /// What a burst tyre keeps of its grip; 1 for a sound one.
    pub damage: f32,
    /// The game's rear tyre temperature, 1 when nothing heats or cools them.
    pub rear_temperature: f32,
    pub handbrake: bool,
    /// The frame, in 1/50 s.
    pub time_step: f32,
}

/// What one tyre is asked to do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Demand {
    pub grip: f64,
    /// N, forwards positive.
    pub drive: f64,
    /// N.
    pub brake: f64,
    pub locked: bool,
}

/// Front wheels are the even ones.
fn is_front(wheel: usize) -> bool {
    wheel.is_multiple_of(2)
}

impl TyreSetup {
    #[must_use]
    pub fn driven(&self, wheel: usize) -> bool {
        if is_front(wheel) {
            self.drive_type != b'R'
        } else {
            self.drive_type != b'F'
        }
    }

    #[must_use]
    pub fn demand(&self, wheel: usize, axle: AxleDemand, ground: Ground) -> Demand {
        let front = is_front(wheel);
        let mut grip = if front { self.grip.0 } else { self.grip.1 };
        grip *= f64::from(ground.surface) * f64::from(ground.wet) * f64::from(ground.damage);
        let cheat = axle.traction / (STOCK_TRACTION * self.traction_multiplier);
        if cheat.is_finite() {
            grip *= f64::from(cheat.clamp(0.25, 4.0));
        }
        if ground.loose {
            if self.handling_flags & OFFROAD_2 != 0 {
                grip *= 1.4;
            } else if self.handling_flags & OFFROAD != 0 {
                grip *= 1.15;
            }
        }
        if !front && self.drive_type != b'F' && self.handling_flags & NITRO == 0 {
            grip *= f64::from(ground.rear_temperature.clamp(0.25, 3.0));
        }

        // A change of speed of the whole car, game units per frame, as the force that makes it:
        // units are metres per 1/50 s, and the frame lasts `time_step` of those.
        let force = |change: f32| 2500.0 * f64::from(self.mass * change / ground.time_step);
        let thrust = if self.driven(wheel) {
            axle.acceleration
        } else {
            0.0
        };
        let bias = if front {
            self.brake_bias.0
        } else {
            self.brake_bias.1
        };
        // The brake is the pedal's alone. The game also brakes every wheel while the pedals
        // are released, which would hold the car on a slope with nothing holding it: the
        // drivetrain's thrust carries the engine's braking.
        let brake = if axle.brake == 0.0 {
            0.0
        } else {
            force((axle.brake * bias).abs()) * BRAKES / 4.0
        };
        Demand {
            grip,
            // The engine stays on the wheels under braking, where the game drops it.
            drive: force(thrust),
            brake,
            locked: !front && ground.handbrake && self.handling_flags & HANDBRAKE_STEERS == 0,
        }
    }

    /// The wheel as the tyre model steps it, turning at `speed` rad/s with this `radius`, m,
    /// given what is asked of it. In a burnout the rear brakes let go: keys cannot hold the
    /// pedal at just the fronts' worth.
    #[must_use]
    pub fn wheel(
        &self,
        wheel: usize,
        demand: Demand,
        speed: f64,
        radius: f64,
        burnout: bool,
    ) -> Wheel {
        let size = radius / WHEEL.1;
        let heft = (f64::from(self.mass) / WHEEL.2).clamp(WHEEL_MASS.0, WHEEL_MASS.1);
        let brake = if burnout && !is_front(wheel) {
            0.0
        } else {
            demand.brake * radius
        };
        Wheel {
            speed,
            radius,
            inertia: WHEEL.0 * size * size * heft,
            brake: if brake.is_finite() { brake } else { 0.0 },
            locked: demand.locked,
        }
    }

    /// The rear tyre temperature a frame after `temperature`: the heat of a burnout wears
    /// off. With nitro installed the game uses the number for something else, and it is kept.
    #[must_use]
    pub fn cooled(&self, temperature: f32, time_step: f32) -> f32 {
        if self.handling_flags & NITRO == 0 && temperature > 1.0 {
            0.995_f32.powf(time_step) * (temperature - 1.0) + 1.0
        } else {
            temperature
        }
    }

    /// The game's number for a wheel's state: 0 normal, 1 spinning, 2 skidding, 3 locked.
    #[must_use]
    pub fn game_state(&self, wheel: usize, state: WheelState, gas_pedal: f32) -> i32 {
        match state {
            WheelState::Rolling => 0,
            // In reverse the game never shows a driven wheel spinning.
            WheelState::Spinning if self.driven(wheel) && gas_pedal < 0.0 => 0,
            WheelState::Spinning => 1,
            WheelState::Skidding => 2,
            WheelState::Locked => 3,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup() -> TyreSetup {
        TyreSetup {
            grip: (0.6, 0.7),
            sliding: 0.85,
            static_load: [8000.0; 4],
            brake_bias: (1.2, 0.8),
            drive_type: b'R',
            traction_multiplier: 0.8,
            mass: 1600.0,
            handling_flags: 0x4,
        }
    }

    const AXLE: AxleDemand = AxleDemand {
        steer: 0.0,
        traction: 0.0008,
        acceleration: 0.001,
        brake: 0.0,
    };

    const ROAD: Ground = Ground {
        surface: 1.0,
        wet: 1.0,
        loose: false,
        damage: 1.0,
        rear_temperature: 1.0,
        handbrake: false,
        time_step: 1.0,
    };

    fn close(value: f64, expected: f64) {
        assert!(
            (value - expected).abs() <= expected.abs() * 1e-4 + 1e-9,
            "{value} is not {expected}"
        );
    }

    #[test]
    fn only_driven_wheels_are_given_the_engine() {
        let setup = setup();
        let rear = setup.demand(1, AXLE, ROAD);
        // 0.001 units a step is 0.05 m/s in 0.02 s: 2.5 m/s² of a 1600 kg car.
        close(rear.drive, 4000.0);
        assert_eq!(rear.brake, 0.0);
        assert_eq!(setup.demand(0, AXLE, ROAD).drive, 0.0);
        let front_driven = TyreSetup {
            drive_type: b'F',
            ..setup
        };
        assert!(front_driven.demand(2, AXLE, ROAD).drive > 0.0);
        assert_eq!(front_driven.demand(3, AXLE, ROAD).drive, 0.0);
    }

    #[test]
    fn the_brake_is_shared_by_its_bias_and_the_engine_stays_on() {
        let braking = AxleDemand {
            brake: 0.002,
            ..AXLE
        };
        let (front, rear) = (
            setup().demand(0, braking, ROAD),
            setup().demand(1, braking, ROAD),
        );
        close(front.brake, 2500.0 * 1600.0 * 0.0024 * 0.55);
        close(rear.brake, 2500.0 * 1600.0 * 0.0016 * 0.55);
        close(rear.drive, 4000.0);
        assert_eq!(front.drive, 0.0);
    }

    #[test]
    fn nothing_brakes_with_the_pedals_released() {
        let idle = AxleDemand {
            acceleration: 0.0,
            ..AXLE
        };
        for wheel in 0..4 {
            let demand = setup().demand(wheel, idle, ROAD);
            assert_eq!((demand.drive, demand.brake), (0.0, 0.0), "wheel {wheel}");
        }
    }

    /// Wheels in the order front left, rear left, front right, rear right.
    #[test]
    fn the_engine_the_handbrake_and_the_brake_each_reach_their_own_wheels() {
        let pulled = Ground {
            handbrake: true,
            ..ROAD
        };
        let braking = AxleDemand {
            brake: 0.002,
            ..AXLE
        };
        for (drive_type, driven) in [
            (b'R', [false, true, false, true]),
            (b'F', [true, false, true, false]),
            (b'4', [true; 4]),
        ] {
            let setup = TyreSetup {
                drive_type,
                ..setup()
            };
            for (wheel, driven) in driven.into_iter().enumerate() {
                let rear = wheel % 2 == 1;
                let case = format!("{} wheel {wheel}", char::from(drive_type));
                assert_eq!(
                    setup.demand(wheel, AXLE, ROAD).drive > 0.0,
                    driven,
                    "{case}"
                );
                assert_eq!(setup.demand(wheel, AXLE, pulled).locked, rear, "{case}");
                assert!(setup.demand(wheel, braking, ROAD).brake > 0.0, "{case}");
            }
        }
        // Rear wheels that steer by themselves still lock.
        let locks = |handling_flags| {
            let setup = TyreSetup {
                handling_flags,
                ..setup()
            };
            setup.demand(1, AXLE, pulled).locked
        };
        assert!(locks(0x20));
        assert!(!locks(HANDBRAKE_STEERS));
    }

    #[test]
    fn the_surface_the_weather_and_damage_set_the_grip() {
        let grip = |ground| setup().demand(0, AXLE, ground).grip;
        close(grip(ROAD), 0.6);
        close(
            grip(Ground {
                surface: 0.5,
                wet: 0.8,
                damage: 0.5,
                ..ROAD
            }),
            0.6 * 0.2,
        );
        let offroader = TyreSetup {
            handling_flags: OFFROAD_2,
            ..setup()
        };
        let loose = Ground {
            loose: true,
            ..ROAD
        };
        close(offroader.demand(0, AXLE, loose).grip, 0.6 * 1.4);
        close(offroader.demand(0, AXLE, ROAD).grip, 0.6);
        // The perfect handling cheat multiplies the game's traction by four.
        let cheating = AxleDemand {
            traction: 0.0032,
            ..AXLE
        };
        close(setup().demand(0, cheating, ROAD).grip, 2.4);
    }

    #[test]
    fn a_burnout_heats_the_rear_tyres_and_the_handbrake_locks_them() {
        let hot = Ground {
            rear_temperature: 2.0,
            handbrake: true,
            ..ROAD
        };
        close(setup().demand(1, AXLE, hot).grip, 1.4);
        assert!(setup().demand(1, AXLE, hot).locked);
        close(setup().demand(0, AXLE, hot).grip, 0.6);
        assert!(!setup().demand(0, AXLE, hot).locked);
        assert!((setup().cooled(2.0, 1.0) - 1.995).abs() < 1e-6);
        assert_eq!(setup().cooled(0.5, 1.0), 0.5);
        let with_nitro = TyreSetup {
            handling_flags: NITRO,
            ..setup()
        };
        assert_eq!(with_nitro.cooled(2.0, 1.0), 2.0);
    }

    #[test]
    fn a_wheel_is_as_heavy_as_its_car_and_a_burnout_frees_the_rear_brakes() {
        let demand = Demand {
            grip: 1.0,
            drive: 0.0,
            brake: 4000.0,
            locked: false,
        };
        let wheel = |wheel, mass, burnout| {
            TyreSetup { mass, ..setup() }.wheel(wheel, demand, 3.0, 0.33, burnout)
        };
        assert!((wheel(0, 1500.0, false).inertia - 1.2).abs() < 1e-9);
        assert!((wheel(0, 3000.0, false).inertia - 2.4).abs() < 1e-9);
        assert!((wheel(0, 100.0, false).inertia - 0.84).abs() < 1e-9);
        assert!((wheel(1, 1500.0, false).brake - 1320.0).abs() < 1e-9);
        assert_eq!(wheel(1, 1500.0, true).brake, 0.0);
        assert!(wheel(0, 1500.0, true).brake > 0.0);
    }

    #[test]
    fn the_games_states() {
        let setup = setup();
        assert_eq!(setup.game_state(1, WheelState::Spinning, 1.0), 1);
        assert_eq!(setup.game_state(1, WheelState::Spinning, -1.0), 0);
        assert_eq!(setup.game_state(0, WheelState::Locked, 0.0), 3);
    }
}
