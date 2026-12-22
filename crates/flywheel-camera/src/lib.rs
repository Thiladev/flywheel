//! Camera motion: the camera drops back when the car pulls, comes forward and dips under
//! braking, nods at a shift, and at speed widens its view and trembles. It knows nothing about
//! any game: [`CameraMotion`] takes the car's speed and what the drivetrain is doing, and says by
//! how much to move the camera ([`Nudge`]).

mod camera_motion;
mod cues;
mod noise;
mod nudge;
mod spring;
mod tuning;

pub use camera_motion::CameraMotion;
pub use cues::Cues;
pub use nudge::Nudge;
pub use tuning::CameraTuning;
