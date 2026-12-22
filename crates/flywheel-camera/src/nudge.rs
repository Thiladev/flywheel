/// How far to move the camera from where the game put it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Nudge {
    /// Metres against the car's heading: positive leaves the camera behind, negative brings it
    /// forward.
    pub back: f64,
    /// Radians the view tips down (negative: up), for a view that looks where the car goes.
    pub nod: f64,
    /// The tremble, radians. The camera swings by these around the car, so that the car holds
    /// still on the screen and the world around it shakes.
    pub tremor_pitch: f64,
    pub tremor_yaw: f64,
    /// Metres further from the car, whichever side of it the camera is on.
    pub away: f64,
    /// Metres the camera is raised.
    pub lift: f64,
    /// Degrees added to the field of view.
    pub fov: f64,
}
