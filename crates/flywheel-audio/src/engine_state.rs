/// What the engine is doing right now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineState {
    /// Engine speed, RPM.
    pub rpm: f64,
    /// How hard the engine works, 0 (closed throttle, overrun) to 1 (full throttle).
    pub load: f64,
    /// The turbo's boost as the game works it out, 0 (none) to 1 (full). Only heard on an engine
    /// built with a turbo that the game models.
    pub boost: f64,
    /// That turbo's shaft speed as a share of the one that makes full boost: what its whistle
    /// follows. It keeps turning after a lift-off has let the pressure go.
    pub shaft: f64,
    /// Running on its own. False while cranking or winding down after a stall.
    pub running: bool,
    /// The rev limiter is cutting fuel.
    pub limiter: bool,
    /// The starter is held.
    pub starter: bool,
    /// The gear engaged, 0 for none.
    pub gear: u8,
    /// The vehicle's speed, m/s.
    pub speed: f64,
    /// Overall level, 0 (silent) to 1.
    pub level: f64,
}
