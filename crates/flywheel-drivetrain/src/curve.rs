//! Piecewise-linear curves, used for torque curves and the clutch's engagement.

use crate::error::{ConfigError, ensure};

/// A piecewise-linear function of one variable, from sorted `(x, y)` points. Outside the first and
/// last point it holds the end values.
#[derive(Debug, Clone, PartialEq)]
pub struct Curve {
    points: Vec<(f64, f64)>,
}

impl Curve {
    /// Builds a curve from points with strictly increasing `x`.
    ///
    /// # Errors
    /// When there are no points, a value is not finite, or `x` is not strictly increasing.
    pub fn new(points: impl Into<Vec<(f64, f64)>>) -> Result<Self, ConfigError> {
        let points = points.into();
        ensure(!points.is_empty(), "a curve needs at least one point")?;
        ensure(
            points.iter().all(|&(x, y)| x.is_finite() && y.is_finite()),
            "curve points must be finite",
        )?;
        ensure(
            points.windows(2).all(|pair| pair[0].0 < pair[1].0),
            "curve x values must be strictly increasing",
        )?;
        Ok(Self { points })
    }

    /// A curve that is `y` everywhere.
    #[must_use]
    pub fn constant(y: f64) -> Self {
        Self {
            points: vec![(0.0, y)],
        }
    }

    /// The curve's value at `x`.
    #[must_use]
    pub fn eval(&self, x: f64) -> f64 {
        let first = self.points[0];
        let last = self.points[self.points.len() - 1];
        if x.is_nan() || x <= first.0 {
            return first.1;
        }
        if x >= last.0 {
            return last.1;
        }
        // Here first.0 < x < last.0, so the partition point is in 1..len.
        let upper = self.points.partition_point(|&(px, _)| px <= x);
        let (x0, y0) = self.points[upper - 1];
        let (x1, y1) = self.points[upper];
        y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    }

    /// The curve's points.
    #[must_use]
    pub fn points(&self) -> &[(f64, f64)] {
        &self.points
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve() -> Curve {
        Curve::new([(0.0, 0.0), (10.0, 100.0), (20.0, 100.0), (30.0, 40.0)]).unwrap()
    }

    #[test]
    fn interpolates_between_points() {
        assert_eq!(curve().eval(5.0), 50.0);
        assert_eq!(curve().eval(15.0), 100.0);
        assert_eq!(curve().eval(25.0), 70.0);
    }

    #[test]
    fn hits_points_exactly() {
        let c = curve();
        for &(x, y) in c.points() {
            assert_eq!(c.eval(x), y);
        }
    }

    #[test]
    fn holds_the_end_values_outside_the_range() {
        let c = curve();
        assert_eq!(c.eval(-5.0), 0.0);
        assert_eq!(c.eval(99.0), 40.0);
        assert_eq!(c.eval(f64::NAN), 0.0);
    }

    #[test]
    fn a_single_point_is_constant() {
        assert_eq!(Curve::constant(7.0).eval(123.0), 7.0);
    }

    #[test]
    fn rejects_bad_input() {
        assert!(Curve::new(Vec::new()).is_err());
        assert!(Curve::new([(1.0, 0.0), (1.0, 1.0)]).is_err());
        assert!(Curve::new([(2.0, 0.0), (1.0, 1.0)]).is_err());
        assert!(Curve::new([(0.0, f64::NAN)]).is_err());
    }
}
