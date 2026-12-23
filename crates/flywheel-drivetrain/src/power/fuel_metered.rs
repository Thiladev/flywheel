use super::{Exhaust, Intake};

/// The exhaust's temperature off and on full fuel, K: a diesel runs cool without it.
const EXHAUST_KELVIN: (f64, f64) = (450.0, 950.0);

/// A diesel: no throttle plate, the pedal meters the fuel, so the torque follows it straight and
/// at once. What lags in one is its turbo.
#[derive(Clone, Copy, Debug)]
pub struct FuelMetered;

impl Intake for FuelMetered {
    fn id(&self) -> &'static str {
        "fuel-metered"
    }

    fn fill(&self, pedal: f64, _speed_share: f64) -> f64 {
        pedal.clamp(0.0, 1.0)
    }

    fn lag(&self, _rpm: f64) -> f64 {
        0.0
    }

    /// It breathes all it can whatever the pedal does, and has nothing to blow off against.
    fn exhaust(&self, _open: f64, fuel: f64) -> Exhaust {
        Exhaust {
            air: 1.0,
            kelvin: EXHAUST_KELVIN.0 + (EXHAUST_KELVIN.1 - EXHAUST_KELVIN.0) * fuel.clamp(0.0, 1.0),
            blown_off: false,
        }
    }

    /// Truck turbos are small for the engine, to come in low.
    fn turbine_per_litre(&self) -> f64 {
        0.015
    }
}
