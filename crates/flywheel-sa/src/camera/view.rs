use flywheel_camera::CameraTuning;

use super::CameraSettings;

/// A view of the game's camera that moves with the car. Every other one (cinematic, fixed,
/// top-down, scripted) is left alone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    /// Behind the car, at any distance.
    Chase,
    /// On the bumper.
    Bumper,
}

impl View {
    /// The view of the game's camera mode (`eCamMode`).
    #[must_use]
    pub fn of_mode(mode: u16) -> Option<Self> {
        match mode {
            // Behind a car, on a string, behind a boat.
            3 | 18 | 22 => Some(Self::Chase),
            // First person.
            16 => Some(Self::Bumper),
            _ => None,
        }
    }

    /// How strongly it moves. The field of view widens the same in every view.
    #[must_use]
    pub fn tuning(self, settings: &CameraSettings) -> CameraTuning {
        let share = settings.strength
            * match self {
                Self::Chase => settings.chase,
                Self::Bumper => settings.bumper,
            };
        CameraTuning {
            motion: share,
            shake: share * settings.shake,
            fov: settings.strength * settings.fov,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_views_that_follow_the_car_move() {
        assert_eq!(View::of_mode(18), Some(View::Chase));
        assert_eq!(View::of_mode(16), Some(View::Bumper));
        // Fixed and fly-by cameras, and the camera on foot.
        for mode in [4, 14, 15, 17] {
            assert_eq!(View::of_mode(mode), None);
        }
    }

    #[test]
    fn the_bumper_moves_less_but_widens_as_much() {
        let settings = CameraSettings::default();
        let chase = View::Chase.tuning(&settings);
        let bumper = View::Bumper.tuning(&settings);
        assert!(bumper.motion < chase.motion);
        assert_eq!(bumper.fov, chase.fov);
    }
}
