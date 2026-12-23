use super::{PATM, pipe::Pipe};

/// One cylinder, or one face of a rotor, as it is now.
#[derive(Clone, Debug)]
pub(crate) struct Cylinder {
    pub(crate) fire_degrees: f64,
    pub(crate) bank: usize,
    pub(crate) header: usize,
    /// Volume, pressure, temperature, mass, and the mass that can still burn.
    pub(crate) v: f64,
    pub(crate) p: f64,
    pub(crate) t: f64,
    pub(crate) m: f64,
    pub(crate) fresh: f64,
    /// Burnt gas pushed back into the intake.
    pub(crate) back: f64,
    /// Heat release: how much, how much of it is out, when and for how long.
    pub(crate) heat: f64,
    pub(crate) burnt_share: f64,
    pub(crate) burn_start: f64,
    pub(crate) burn_degrees: f64,
    pub(crate) burning: bool,
    /// The last exhaust flow.
    pub(crate) exhaust_flow: f64,
    /// Each cylinder is a little different.
    pub(crate) trim: f64,
    /// Crankcase pressure, for a two-stroke.
    pub(crate) crankcase: f64,
    pub(crate) last_phase: f64,
    pub(crate) runner: Pipe,
}

impl Default for Cylinder {
    fn default() -> Self {
        Self {
            fire_degrees: 0.0,
            bank: 0,
            header: 0,
            v: 0.0,
            p: PATM,
            t: 400.0,
            m: 0.0,
            fresh: 0.0,
            back: 0.0,
            heat: 0.0,
            burnt_share: 0.0,
            burn_start: 0.0,
            burn_degrees: 50.0,
            burning: false,
            exhaust_flow: 0.0,
            trim: 1.0,
            crankcase: PATM,
            last_phase: 0.0,
            runner: Pipe::default(),
        }
    }
}
