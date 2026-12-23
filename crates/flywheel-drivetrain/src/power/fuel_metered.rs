use super::Intake;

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
}
