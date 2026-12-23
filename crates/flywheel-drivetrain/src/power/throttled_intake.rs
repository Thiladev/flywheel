use super::{Exhaust, Intake};

/// The pedal's linkage is progressive: the throttle's opening is the pedal to this power.
const PEDAL_EXPONENT: f64 = 1.5;
/// The opening the engine asks for grows with its speed: this much at rest, and this much more
/// at the redline. An opening well above it fills the engine; one well below it throttles it.
const DEMAND_AT_REST: f64 = 0.06;
const DEMAND_RISE: f64 = 0.5;
/// The manifold fills and empties over this many crankshaft turns, within these times, s.
const FILLING_TURNS: f64 = 2.0;
const QUICKEST: f64 = 0.02;
const SLOWEST: f64 = 0.15;
/// The air that gets past a shut plate, as a share of what an open one lets through.
const SHUT_AIR: f64 = 0.1;
/// The opening below which the blow-off valve is open.
const BLOW_OFF_BELOW: f64 = 0.1;
/// The exhaust's temperature off and on full fuel, K.
const EXHAUST_KELVIN: (f64, f64) = (850.0, 1150.0);

/// A petrol engine: a throttle plate and a manifold behind it. A small opening is nearly as good
/// as a wide one at low revs, far from it at high revs, and the manifold takes a moment to fill.
#[derive(Clone, Copy, Debug)]
pub struct ThrottledIntake;

impl Intake for ThrottledIntake {
    fn id(&self) -> &'static str {
        "throttle"
    }

    fn fill(&self, pedal: f64, speed_share: f64) -> f64 {
        let opening = pedal.clamp(0.0, 1.0).powf(PEDAL_EXPONENT);
        let demand = DEMAND_AT_REST + DEMAND_RISE * speed_share.clamp(0.0, 1.0);
        (-(-opening / demand).exp_m1()) / (-(-1.0 / demand).exp_m1())
    }

    fn lag(&self, rpm: f64) -> f64 {
        (FILLING_TURNS * 60.0 / rpm.max(1.0)).clamp(QUICKEST, SLOWEST)
    }

    fn exhaust(&self, open: f64, fuel: f64) -> Exhaust {
        Exhaust {
            air: SHUT_AIR + (1.0 - SHUT_AIR) * open.clamp(0.0, 1.0),
            kelvin: EXHAUST_KELVIN.0 + (EXHAUST_KELVIN.1 - EXHAUST_KELVIN.0) * fuel.clamp(0.0, 1.0),
            blown_off: open < BLOW_OFF_BELOW,
        }
    }

    fn turbine_per_litre(&self) -> f64 {
        0.07
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closed_is_nothing_and_wide_open_is_everything_at_any_speed() {
        for speed in [0.0, 0.3, 0.7, 1.0] {
            assert_eq!(ThrottledIntake.fill(0.0, speed), 0.0);
            assert!((ThrottledIntake.fill(1.0, speed) - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_small_opening_gives_much_more_at_low_revs_than_at_high() {
        let low = ThrottledIntake.fill(0.25, 0.12);
        let high = ThrottledIntake.fill(0.25, 1.0);
        assert!(low > 0.55 && high < 0.3, "{low} {high}");
        // And more pedal is always more torque.
        let mut last = 0.0;
        for step in 1..=20 {
            let fill = ThrottledIntake.fill(f64::from(step) / 20.0, 0.5);
            assert!(fill > last);
            last = fill;
        }
    }

    #[test]
    fn it_fills_sooner_at_speed() {
        assert!(ThrottledIntake.lag(800.0) > ThrottledIntake.lag(4000.0));
        assert!(ThrottledIntake.lag(0.0) <= SLOWEST);
    }
}
