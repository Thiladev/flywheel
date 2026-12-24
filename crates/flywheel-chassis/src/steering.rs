//! Steering for a driver with keys: at speed the front wheels follow the way the car is going,
//! as a released steering wheel does, and the input adds to that the slip angle it asks of the
//! tyres, up to about their most.

use crate::PEAK_SLIP;

/// Below the first speed, m/s, the wheels go where the input puts them; above the second they
/// follow the car; in between, some of each.
const BLEND: (f64, f64) = (12.0, 30.0);
/// The slip angle full input asks of the front tyres, in peak slips. At three quarters they
/// give 96 % of their most.
const FULL_INPUT: f64 = 0.75;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Steering {
    /// The most the front wheels turn, rad.
    pub lock: f64,
    /// From the centre of mass forwards to the front axle, m.
    pub front_distance: f64,
    /// The most the tyres give sideways, m/s².
    pub peak_acceleration: f64,
}

/// How the centre of mass moves, for [`Steering::wheels`].
#[derive(Debug, Clone, Copy, Default)]
pub struct Travel {
    /// Along the car's forward axis, m/s.
    pub forward: f64,
    /// To the car's left, m/s.
    pub left: f64,
}

impl Steering {
    /// The front wheels' angle for the driver's `input`, both rad and positive to the left.
    /// At a crawl and in reverse it is the input.
    #[must_use]
    pub fn wheels(&self, input: f64, travel: Travel) -> f64 {
        let speed = travel.forward.hypot(travel.left);
        // Written so that a NaN speed or a car without a lock changes nothing.
        if !(speed > BLEND.0 && travel.forward > 0.0 && self.lock > 0.0) {
            return input;
        }
        let asked = (input / self.lock).clamp(-1.0, 1.0);
        // The front axle turns into the corner ahead of the centre of mass, which takes this
        // much off the tyres' slip once the car is turning.
        let turning = self.front_distance * self.peak_acceleration / (speed * speed);
        let slip = FULL_INPUT * PEAK_SLIP + turning;
        let course = travel.left.atan2(travel.forward);
        let followed = (course + asked * slip).clamp(-self.lock, self.lock);

        let share = ((speed - BLEND.0) / (BLEND.1 - BLEND.0)).min(1.0);
        let share = share * share * (3.0 - 2.0 * share);
        input + (followed - input) * share
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEERING: Steering = Steering {
        lock: 0.61,
        front_distance: 1.5,
        peak_acceleration: 12.0,
    };

    fn driving(forward: f64, left: f64) -> Travel {
        Travel { forward, left }
    }

    #[test]
    fn a_key_asks_for_less_than_the_tyres_peak_at_speed() {
        let full = STEERING.wheels(0.61, driving(34.0, 0.0));
        assert!(full > 0.1 && full < PEAK_SLIP, "{full}");
        assert_eq!(STEERING.wheels(-0.61, driving(34.0, 0.0)), -full);
        // Half the input asks for half as much.
        assert!((STEERING.wheels(0.305, driving(34.0, 0.0)) - full / 2.0).abs() < 1e-12);
    }

    #[test]
    fn released_wheels_point_where_the_car_goes() {
        // Sliding, with the car going to the right of where it points.
        let wheels = STEERING.wheels(0.0, driving(30.0, -5.0));
        assert!((wheels - (-5.0_f64).atan2(30.0)).abs() < 1e-12);
    }

    #[test]
    fn counter_steering_goes_a_little_past_the_slide_and_no_further() {
        let slide = driving(30.0, -5.0);
        let course = (-5.0_f64).atan2(30.0);
        let against = STEERING.wheels(-0.61, slide);
        assert!(
            against < course && against > course - PEAK_SLIP,
            "{against}"
        );
        // Steering into the slide leaves the wheels short of straight ahead.
        assert!(STEERING.wheels(0.61, slide) < 0.0);
    }

    #[test]
    fn it_is_the_input_at_a_crawl_and_in_reverse() {
        for travel in [
            driving(3.0, 1.0),
            driving(-20.0, 0.0),
            driving(f64::NAN, 0.0),
        ] {
            assert_eq!(STEERING.wheels(0.5, travel), 0.5, "{travel:?}");
        }
    }

    #[test]
    fn it_takes_over_gradually() {
        let at = |speed| STEERING.wheels(0.61, driving(speed, 0.0));
        let mut before = at(12.0);
        for tenth in 121..=400 {
            let now = at(f64::from(tenth) / 10.0);
            assert!((before - now).abs() < 0.02, "{tenth}: {before} {now}");
            before = now;
        }
    }
}
