use super::{
    aspiration::Aspiration, combustion::Combustion, cycle::Cycle, extra::Extra,
    four_stroke::FourStroke, naturally_aspirated::NaturallyAspirated, no_extra::NoExtra,
    no_relief::NoRelief, petrol::Petrol, relief_valve::ReliefValve,
};

/// One cylinder: when it fires, its bank, and its header pipe.
#[derive(Clone, Copy, Debug)]
pub struct CylinderSpec {
    /// Crank degrees into the cycle.
    pub fire_degrees: f64,
    pub bank: usize,
    /// Metres.
    pub header_length: f64,
    /// The header it shares with others, or its own.
    pub header: Option<usize>,
}

/// One section of exhaust pipe.
#[derive(Clone, Copy, Debug)]
pub struct PipeSpec {
    /// Metres, metres, Hz, 0 to 1.
    pub length: f64,
    pub diameter: f64,
    pub loss_cutoff: f64,
    pub gain: f64,
}

/// An engine as the simulation wants it. The names and defaults are the original's.
#[derive(Clone, Debug)]
pub struct GasSpec {
    pub(crate) cycle: &'static dyn Cycle,
    pub(crate) combustion: &'static dyn Combustion,
    pub cylinders: Vec<CylinderSpec>,

    pub litres: f64,
    pub bore_stroke: f64,
    pub compression: f64,
    pub rod_ratio: f64,
    pub idle: f64,
    pub redline: f64,
    /// Scales the valve areas.
    pub breath: f64,
    /// Valve timing, degrees after firing top dead centre.
    pub evo: f64,
    pub evc: f64,
    pub ivo: f64,
    pub ivc: f64,
    pub friction: f64,
    /// How much each combustion differs.
    pub burn_variation: f64,
    pub burn_degrees: f64,

    pub header_diameter: f64,
    /// Per bank, from the collector to the tip.
    pub exhaust: Vec<PipeSpec>,
    /// An X-pipe after this exhaust section, and how much it mixes.
    pub cross_after: Option<usize>,
    pub cross_mix: f64,
    /// Exhaust rasp, and turbulence hiss.
    pub steepness: f64,
    pub exhaust_noise: f64,
    /// The distance to the listener dulls the exhaust, Hz.
    pub air_cutoff: f64,

    /// Metres, litres, metres.
    pub runner_length: f64,
    pub plenum: f64,
    pub duct_length: f64,

    pub(crate) aspiration: &'static dyn Aspiration,
    pub boost_bar: f64,
    pub spool: f64,
    pub whistle: f64,
    pub(crate) relief: &'static dyn ReliefValve,

    /// Pops on the overrun, 0 to 1.
    pub crackle: f64,
    pub ex_level: f64,
    pub in_level: f64,
    pub mech_level: f64,
    pub gear_whine: f64,
    /// Structure resonances, Hz.
    pub block: [f64; 3],

    /// Top speed, km/h, gears and shift time, s: the gear whine and throttle plate want them.
    pub vmax: f64,
    pub shift_time: f64,
    /// Seconds for the foot to push the gas right down.
    pub pedal_time: f64,

    pub(crate) extra: &'static dyn Extra,
    pub prop_gear: f64,
    pub prop_blades: u32,
    pub prop_level: f64,
}

impl Default for GasSpec {
    fn default() -> Self {
        Self {
            cycle: &FourStroke,
            combustion: &Petrol,
            cylinders: Vec::new(),
            litres: 2.0,
            bore_stroke: 1.0,
            compression: 10.5,
            rod_ratio: 1.7,
            idle: 850.0,
            redline: 6500.0,
            breath: 1.0,
            evo: 128.0,
            evc: 374.0,
            ivo: 346.0,
            ivc: 588.0,
            friction: 1.0,
            burn_variation: 0.03,
            burn_degrees: 52.0,
            header_diameter: 0.042,
            exhaust: Vec::new(),
            cross_after: None,
            cross_mix: 0.0,
            steepness: 1.0,
            exhaust_noise: 1.0,
            air_cutoff: 11_000.0,
            runner_length: 0.32,
            plenum: 3.0,
            duct_length: 0.45,
            aspiration: &NaturallyAspirated,
            boost_bar: 0.0,
            spool: 1.0,
            whistle: 1.0,
            relief: &NoRelief,
            crackle: 0.0,
            ex_level: 1.0,
            in_level: 0.35,
            mech_level: 0.18,
            gear_whine: 0.0,
            block: [850.0, 1900.0, 3600.0],
            vmax: 260.0,
            shift_time: 0.22,
            pedal_time: 0.20,
            extra: &NoExtra,
            prop_gear: 1.0,
            prop_blades: 3,
            prop_level: 0.5,
        }
    }
}

/// What a game knows of an engine, which a preset is fitted to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineFacts {
    pub cylinders: u32,
    /// Displacement, if known.
    pub litres: Option<f64>,
    pub idle_rpm: f64,
    pub redline_rpm: f64,
    pub turbo: bool,
}
