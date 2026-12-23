/// A turbo's pressure above the air outside, bar.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Boost {
    /// Now.
    pub bar: f64,
    /// The most this engine's turbo makes.
    pub full_bar: f64,
}

/// What the HUD shows, for one frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Dashboard {
    pub rpm: f64,
    pub redline_rpm: f64,
    /// The gear as the gearbox writes it: "1", "N", "R", "D".
    pub gear: String,
    /// Speed, km/h.
    pub speed: f64,
    /// 0 to 1.
    pub throttle: f64,
    /// 0 (released) to 1 (pressed), for a gearbox with a clutch pedal.
    pub clutch: Option<f64>,
    pub limiter: bool,
    /// For an engine with a turbo.
    pub boost: Option<Boost>,
    /// The kind of gearbox.
    pub gearbox: String,
    /// Something the driver should know: a stalled engine, a refused gear.
    pub message: Option<String>,
}
