use flywheel_drivetrain::Gear;

/// What the drivetrain is doing this frame that the driver would feel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cues {
    /// The gear the box is in or going into.
    pub gear: Gear,
    pub engine_running: bool,
    /// The rev limiter is cutting.
    pub limiter: bool,
}
