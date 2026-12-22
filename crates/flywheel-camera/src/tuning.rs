/// How strong the motion is. All zero leaves the camera alone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraTuning {
    /// The drop back, the dip and the nod at a shift. 1 is the ordinary strength.
    pub motion: f64,
    /// The tremble at speed, at a stall, a start and on the limiter. 1 is the ordinary strength.
    pub shake: f64,
    /// Degrees the field of view widens by at full speed.
    pub fov: f64,
    /// Metres the camera draws further from the car by full speed.
    pub distance: f64,
    /// Metres the camera sits above where the game put it.
    pub height: f64,
}
