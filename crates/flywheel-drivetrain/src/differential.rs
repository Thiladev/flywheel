//! Where the drive torque goes: front axle, rear axle, or both.

use crate::error::{ConfigError, ensure};

/// Which axles are driven.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveLayout {
    /// Front-wheel drive.
    Front,
    /// Rear-wheel drive.
    Rear,
    /// All-wheel drive, with this fraction (0 to 1) of the torque to the front axle.
    All {
        /// Share of the torque sent to the front axle.
        front_share: f64,
    },
}

impl DriveLayout {
    /// Checks the layout's numbers.
    ///
    /// # Errors
    /// When an all-wheel-drive split is outside 0 to 1.
    pub fn validate(self) -> Result<(), ConfigError> {
        if let Self::All { front_share } = self {
            ensure(
                (0.0..=1.0).contains(&front_share),
                "the front torque share must be between 0 and 1",
            )?;
        }
        Ok(())
    }

    /// Splits `torque` into `(front, rear)`. The two always add up to `torque`.
    #[must_use]
    pub fn split(self, torque: f64) -> (f64, f64) {
        match self {
            Self::Front => (torque, 0.0),
            Self::Rear => (0.0, torque),
            Self::All { front_share } => {
                let front = torque * front_share.clamp(0.0, 1.0);
                (front, torque - front)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn front_and_rear_send_everything_to_one_axle() {
        assert_eq!(DriveLayout::Front.split(100.0), (100.0, 0.0));
        assert_eq!(DriveLayout::Rear.split(100.0), (0.0, 100.0));
    }

    #[test]
    fn all_wheel_drive_splits_by_share_and_keeps_the_total() {
        let (front, rear) = DriveLayout::All { front_share: 0.4 }.split(250.0);
        assert!((front - 100.0).abs() < 1e-12);
        assert!((rear - 150.0).abs() < 1e-12);
        let (front, rear) = DriveLayout::All { front_share: 0.4 }.split(-80.0);
        assert!((front + rear + 80.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_a_share_outside_zero_to_one() {
        assert!(DriveLayout::All { front_share: 1.2 }.validate().is_err());
        assert!(
            DriveLayout::All {
                front_share: f64::NAN
            }
            .validate()
            .is_err()
        );
        assert!(DriveLayout::All { front_share: 0.5 }.validate().is_ok());
        assert!(DriveLayout::Front.validate().is_ok());
    }
}
