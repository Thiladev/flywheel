//! The camera motion's San Andreas side that needs no game: the settings, which of the game's
//! views move, and how a nudge changes the camera's placement. The hook is `camera_hook.rs`.

mod pose;
mod settings;
mod view;

pub use pose::Pose;
pub use settings::CameraSettings;
pub use view::View;
