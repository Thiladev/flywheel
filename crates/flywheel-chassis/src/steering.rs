//! Steering for a driver with keys: at speed the front wheels follow the way the car is going,
//! as a released steering wheel does, and the input adds to that the slip angle it asks of the
//! tyres, up to about their most. The following takes a moment, so a car thrown from side to
//! side gets ahead of it.

use crate::PEAK_SLIP;

/// Below the first speed, m/s, the wheels go where the input puts them; above the second they
/// follow the car; in between, some of each.
const BLEND: (f64, f64) = (12.0, 30.0);
/// The slip angle full input asks of the front tyres, in peak slips. Just past the peak, so
/// that throwing the car about can unsettle it.
const FULL_INPUT: f64 = 1.1;
/// How long the wheels take to follow a change in the car's course, s, as a time constant.
/// With none, no amount of sawing at the keys could unsettle the car.
const FOLLOWING: f64 = 0.08;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Steering {
    /// The most the front wheels turn, rad.
    pub lock: f64,
    /// From the centre of mass forwards to the front axle, m.
    pub front_distance: f64,
    /// The most the tyres give sideways, m/s².
    pub peak_acceleration: f64,
}

/// Where one car's steering has got to in following its course. Kept from frame to frame.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Rack {
    /// The course the wheels follow, rad, positive to the left.
    course: f64,
}

impl Rack {
    /// Following a car that goes where it points.
    pub const STRAIGHT: Self = Self { course: 0.0 };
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
    /// The front wheels' angle for the driver's `input`, both rad and positive to the left,
    /// `dt` seconds after the last one. At a crawl and in reverse it is the input.
    pub fn wheels(&self, rack: &mut Rack, input: f64, travel: Travel, dt: f64) -> f64 {
        // Going backwards there is no course to follow.
        let course = if travel.forward > 0.0 {
            travel.left.atan2(travel.forward)
        } else {
            0.0
        };
        if course.is_finite() && dt > 0.0 {
            rack.course += (course - rack.course) * (1.0 - (-dt / FOLLOWING).exp());
        }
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
        let followed = (rack.course + asked * slip).clamp(-self.lock, self.lock);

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

    /// The wheels once they have caught up with the course.
    fn settled(input: f64, travel: Travel) -> f64 {
        STEERING.wheels(&mut Rack::default(), input, travel, 10.0)
    }

    #[test]
    fn a_key_asks_for_about_the_tyres_peak_at_speed() {
        let full = settled(0.61, driving(34.0, 0.0));
        assert!(full > PEAK_SLIP && full < 1.3 * PEAK_SLIP, "{full}");
        assert_eq!(settled(-0.61, driving(34.0, 0.0)), -full);
        // Half the input asks for half as much.
        assert!((settled(0.305, driving(34.0, 0.0)) - full / 2.0).abs() < 1e-12);
    }

    #[test]
    fn released_wheels_point_where_the_car_goes() {
        // Sliding, with the car going to the right of where it points.
        let wheels = settled(0.0, driving(30.0, -5.0));
        assert!((wheels - (-5.0_f64).atan2(30.0)).abs() < 1e-12);
    }

    #[test]
    fn the_wheels_take_a_moment_to_follow() {
        let slide = driving(30.0, -5.0);
        let course = (-5.0_f64).atan2(30.0);
        let mut rack = Rack::default();
        let at_once = STEERING.wheels(&mut rack, 0.0, slide, FOLLOWING);
        assert!((at_once - course * (1.0 - (-1.0_f64).exp())).abs() < 1e-9);
        // A paused game moves nothing.
        assert_eq!(STEERING.wheels(&mut rack, 0.0, slide, 0.0), at_once);
        for _ in 0..30 {
            STEERING.wheels(&mut rack, 0.0, slide, FOLLOWING);
        }
        assert!((STEERING.wheels(&mut rack, 0.0, slide, FOLLOWING) - course).abs() < 1e-9);
    }

    #[test]
    fn counter_steering_goes_a_little_past_the_slide_and_no_further() {
        let slide = driving(30.0, -7.0);
        let course = (-7.0_f64).atan2(30.0);
        let against = settled(-0.61, slide);
        assert!(
            against < course && against > course - 1.3 * PEAK_SLIP,
            "{against}"
        );
        // Steering into the slide leaves the wheels short of straight ahead.
        assert!(settled(0.61, slide) < 0.0);
    }

    #[test]
    fn it_is_the_input_at_a_crawl_and_in_reverse() {
        for travel in [
            driving(3.0, 1.0),
            driving(-20.0, 0.0),
            driving(f64::NAN, 0.0),
        ] {
            assert_eq!(settled(0.5, travel), 0.5, "{travel:?}");
        }
    }

    #[test]
    fn it_takes_over_gradually() {
        let at = |speed| settled(0.61, driving(speed, 0.0));
        let mut before = at(12.0);
        for tenth in 121..=400 {
            let now = at(f64::from(tenth) / 10.0);
            assert!((before - now).abs() < 0.02, "{tenth}: {before} {now}");
            before = now;
        }
    }
}
