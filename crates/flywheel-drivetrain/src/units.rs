//! Unit conversions. The simulation works in SI units: metres, kilograms, seconds, newton metres and
//! radians per second. RPM only appears at the edges (configuration and display).

/// Radians per second for one revolution per minute.
pub const RAD_S_PER_RPM: f64 = core::f64::consts::PI / 30.0;

/// Converts revolutions per minute to radians per second.
#[must_use]
pub fn rpm_to_rad_s(rpm: f64) -> f64 {
    rpm * RAD_S_PER_RPM
}

/// Converts radians per second to revolutions per minute.
#[must_use]
pub fn rad_s_to_rpm(rad_s: f64) -> f64 {
    rad_s / RAD_S_PER_RPM
}

/// The inertia, in kg·m², that a vehicle of `mass` kg presents at its driven wheels of radius
/// `wheel_radius` m: the mass seen through the wheel radius. This is what
/// [`Drivetrain::new`](crate::Drivetrain::new) expects as the vehicle inertia. Add the wheels' own
/// rotational inertia if it matters.
#[must_use]
pub fn reflected_vehicle_inertia(mass: f64, wheel_radius: f64) -> f64 {
    mass * wheel_radius * wheel_radius
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rpm_round_trips() {
        assert!((rpm_to_rad_s(60.0) - core::f64::consts::TAU).abs() < 1e-12);
        assert!((rad_s_to_rpm(rpm_to_rad_s(3456.0)) - 3456.0).abs() < 1e-9);
    }

    #[test]
    fn reflected_inertia_is_mass_times_radius_squared() {
        assert!((reflected_vehicle_inertia(1000.0, 0.3) - 90.0).abs() < 1e-12);
    }
}
