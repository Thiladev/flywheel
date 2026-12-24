//! How far the front wheels turn at a speed: not much past what the tyres can use.

/// Below this speed, m/s, the steering is left alone.
const SLOW: f64 = 3.0;
/// Past this slip angle of the rear axle, rad, the car counts as sliding.
const SLIDING: f64 = 0.1;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeringLimit {
    pub wheelbase: f64,
    /// From the centre of mass back to the rear axle, m.
    pub rear_distance: f64,
    /// The most the tyres give sideways, m/s².
    pub peak_acceleration: f64,
    /// Lock allowed past the angle that uses it all, rad.
    pub margin: f64,
}

/// How the car is moving, for [`SteeringLimit::limit`].
#[derive(Debug, Clone, Copy, Default)]
pub struct Travel {
    /// Of the centre of mass along the car's forward axis, m/s.
    pub forward: f64,
    /// To the car's left, m/s.
    pub left: f64,
    /// rad/s, positive turning left.
    pub yaw_rate: f64,
    pub handbrake: bool,
}

impl SteeringLimit {
    /// `steer`, rad and positive to the left, as far as it is allowed. It is left alone at a
    /// crawl or in reverse, with the handbrake on, and when it steers into a slide.
    #[must_use]
    pub fn limit(&self, steer: f64, travel: Travel) -> f64 {
        let speed = travel.forward.hypot(travel.left);
        // Written so that a NaN speed changes nothing.
        let moving = speed >= SLOW && travel.forward > 0.0;
        if !moving || travel.handbrake {
            return steer;
        }
        // The rear wheels do not steer, so their sideways motion is the car's slide: a tail
        // stepping out to the right in a left turn leaves them moving right of where they
        // point, and counter-steering turns that way too.
        let rear_left = travel.left - travel.yaw_rate * self.rear_distance;
        let slip = rear_left.atan2(travel.forward);
        if slip.abs() > SLIDING && slip * steer > 0.0 {
            return steer;
        }
        let needed = self.peak_acceleration * self.wheelbase / (speed * speed);
        let limit = needed.min(1.0).asin() + self.margin;
        steer.clamp(-limit, limit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMIT: SteeringLimit = SteeringLimit {
        wheelbase: 3.0,
        rear_distance: 1.5,
        peak_acceleration: 10.0,
        margin: 0.14,
    };

    fn driving(speed: f64) -> Travel {
        Travel {
            forward: speed,
            ..Travel::default()
        }
    }

    #[test]
    fn the_lock_shrinks_with_speed_on_both_sides() {
        let full = 0.61;
        assert_eq!(LIMIT.limit(full, driving(8.0)), full);
        let at_20 = LIMIT.limit(full, driving(20.0));
        assert!((at_20 - (0.075_f64.asin() + 0.14)).abs() < 1e-12);
        assert!(LIMIT.limit(full, driving(40.0)) < at_20);
        assert_eq!(LIMIT.limit(-full, driving(20.0)), -at_20);
        // Little enough is not touched.
        assert_eq!(LIMIT.limit(0.05, driving(40.0)), 0.05);
    }

    #[test]
    fn it_is_left_alone_at_a_crawl_in_reverse_and_with_the_handbrake() {
        for travel in [
            driving(2.0),
            driving(-20.0),
            Travel {
                handbrake: true,
                ..driving(20.0)
            },
            driving(f64::NAN),
        ] {
            assert_eq!(LIMIT.limit(0.61, travel), 0.61, "{travel:?}");
        }
    }

    #[test]
    fn counter_steering_a_slide_has_the_full_lock() {
        // Turning left with the tail out to the right: velocity right of the heading.
        let slide = Travel {
            forward: 20.0,
            left: -5.0,
            yaw_rate: 0.5,
            handbrake: false,
        };
        assert_eq!(LIMIT.limit(-0.61, slide), -0.61);
        // Steering further into the turn does not.
        assert!(LIMIT.limit(0.61, slide) < 0.3);
        // A grip turn, rear wheels following, is not a slide.
        let grip = Travel {
            forward: 20.0,
            left: 0.75,
            yaw_rate: 0.5,
            handbrake: false,
        };
        assert!(LIMIT.limit(0.61, grip) < 0.3);
        assert!(LIMIT.limit(-0.61, grip) > -0.3);
    }
}
