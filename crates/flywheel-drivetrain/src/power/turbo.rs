//! A turbocharger worked out from its size: a turbine in the exhaust and a compressor on one shaft.
//!
//! The shaft's energy rises with what the turbine takes from the exhaust and falls with what the
//! compressor puts into the air and what the bearings lose. The exhaust's push comes from how much
//! the engine breathes, how hot it leaves and how small the turbine is; the pressure comes from
//! how fast the compressor's rim moves; a wastegate holds it at a ceiling. The lag, the speeds the
//! boost comes in at and how it falls on a lift-off are all results of that.

use core::f64::consts::PI;

use crate::curve::Curve;
use crate::error::{ConfigError, ensure, positive};

/// The air outside: pressure (bar), temperature (K), density (kg/m³) and heat capacity (J/kg·K).
const AMBIENT_BAR: f64 = 1.013;
const AMBIENT_K: f64 = 298.0;
const AIR_DENSITY: f64 = 1.18;
const AIR_CP: f64 = 1005.0;
/// Warmed by being compressed (and cooled again after), the charge is denser than it was by less
/// than the pressure ratio: by the ratio to this power.
const CHARGE_EXPONENT: f64 = 0.85;
/// The share of the displacement the cylinders actually fill.
const VOLUMETRIC_EFFICIENCY: f64 = 0.9;
/// The exhaust's heat capacity (J/kg·K) and its `(γ - 1) / γ`, and what the turbine gets of the
/// energy in it.
const EXHAUST_CP: f64 = 1150.0;
const EXHAUST_EXPONENT: f64 = 0.259;
const TURBINE_EFFICIENCY: f64 = 0.65;
/// What an engine driving nothing sends the turbine, against the same engine pulling: it burns
/// little and late, and there is not much in it.
const UNLOADED_SHARE: f64 = 0.15;
/// The work the compressor does on the air, as a share of its rim speed squared, and how much of
/// that becomes pressure.
const WORK_FACTOR: f64 = 0.9;
const COMPRESSOR_EFFICIENCY: f64 = 0.72;
/// The flow at which a wheel is choked, kg/s for each square metre of its diameter, and the least
/// of its pressure it keeps there.
const CHOKE_FLOW: f64 = 130.0;
const CHOKED_SHARE: f64 = 0.3;
/// The rotor's inertia is its diameter to the fifth power times this, kg/m³.
const INERTIA_DENSITY: f64 = 160.0;
/// The time constant with which the bearings alone would stop the shaft's energy, s.
const BEARING_TIME: f64 = 2.0;
/// The time constants with which the manifold fills, and empties through the blow-off valve, s.
const FILL_TIME: f64 = 0.05;
const VENT_TIME: f64 = 0.08;

/// What the engine sends the turbine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exhaust {
    /// The air it breathes, as a share of all it could at this speed and pressure, 0 to 1.
    pub air: f64,
    /// How hot it leaves, K.
    pub kelvin: f64,
    /// The pedal is up on a throttle plate: a blow-off valve lets the pressure out.
    pub blown_off: bool,
}

/// An engine's turbocharging. With it, the engine's `torque_curve` is what it makes at full boost,
/// and `unboosted` is what it makes with none; the pressure blends the two.
#[derive(Debug, Clone)]
pub struct Turbo {
    /// Full-throttle torque with no boost, N·m, against RPM.
    pub unboosted: Curve,
    /// The pressure above the air outside at which the wastegate opens, bar: full boost.
    pub boost_bar: f64,
    /// The compressor wheel's diameter, m. A bigger one has more inertia and flows more.
    pub wheel: f64,
    /// The turbine's size: the exhaust flow that doubles the pressure ahead of it, kg/s. A smaller
    /// one spools at lower revs.
    pub turbine: f64,
    /// How many such turbochargers share the engine.
    pub count: u32,
    /// What the engine breathes in two turns, litres.
    pub litres: f64,
}

impl Turbo {
    /// # Errors
    /// When a number cannot make a working turbo.
    pub(crate) fn check(&self) -> Result<(), ConfigError> {
        ensure(
            positive(self.boost_bar),
            "a turbo must make some boost above the air outside",
        )?;
        ensure(
            positive(self.wheel) && positive(self.turbine) && positive(self.litres),
            "a turbo's wheel, turbine and the engine's litres must be positive",
        )?;
        ensure(self.count > 0, "a turbocharged engine needs a turbo")
    }

    fn inertia(&self) -> f64 {
        INERTIA_DENSITY * self.wheel.powi(5)
    }

    /// The share of its pressure the wheel keeps at `flow` kg/s.
    fn unchoked(&self, flow: f64) -> f64 {
        let choke = CHOKE_FLOW * self.wheel * self.wheel;
        (1.0 - (flow / choke).powi(6)).max(CHOKED_SHARE)
    }

    /// The shaft speed (rad/s) that makes full boost at `flow` kg/s.
    fn full_boost_speed(&self, flow: f64) -> f64 {
        let ratio = 1.0 + self.boost_bar / AMBIENT_BAR;
        let rim_squared = (ratio.powf(1.0 / 3.5) - 1.0) * AIR_CP * AMBIENT_K
            / (COMPRESSOR_EFFICIENCY * WORK_FACTOR * self.unchoked(flow));
        2.0 * rim_squared.sqrt() / self.wheel
    }
}

/// A [`Turbo`] in motion.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Turbocharger {
    /// The kinetic energy of one shaft, J.
    energy: f64,
    /// The manifold's pressure above the air outside, bar.
    pressure: f64,
}

impl Turbocharger {
    /// One step of `dt` seconds, with the engine at `rpm` sending out `exhaust` and `load` of its
    /// torque going into the driveline.
    pub(crate) fn step(&mut self, turbo: &Turbo, rpm: f64, exhaust: Exhaust, load: f64, dt: f64) {
        let inertia = turbo.inertia();
        let rim = (2.0 * self.energy / inertia).sqrt() * turbo.wheel / 2.0;
        // The mass through each turbo, kg/s: the engine's pumping, at the manifold's density.
        let density = AIR_DENSITY * (1.0 + self.pressure / AMBIENT_BAR).powf(CHARGE_EXPONENT);
        let flow = exhaust.air * VOLUMETRIC_EFFICIENCY * turbo.litres * 1e-3 * rpm / 120.0
            * density
            / f64::from(turbo.count);

        let expansion = 1.0 + (flow / turbo.turbine).powi(2);
        let pulling = UNLOADED_SHARE + (1.0 - UNLOADED_SHARE) * load.clamp(0.0, 1.0);
        let turbine = TURBINE_EFFICIENCY
            * flow
            * EXHAUST_CP
            * exhaust.kelvin
            * (1.0 - expansion.powf(-EXHAUST_EXPONENT))
            * pulling;
        let compressor = flow * WORK_FACTOR * rim * rim;
        let gain = turbine - compressor - self.energy / BEARING_TIME;
        if gain > 0.0 {
            // The wastegate: the exhaust goes round the turbine once the pressure is there.
            let speed = turbo.full_boost_speed(flow);
            let ceiling = 0.5 * inertia * speed * speed;
            self.energy = (self.energy + gain * dt).min(ceiling.max(self.energy));
        } else {
            self.energy = (self.energy + gain * dt).max(0.0);
        }

        let ratio = (1.0
            + COMPRESSOR_EFFICIENCY * WORK_FACTOR * turbo.unchoked(flow) * rim * rim
                / (AIR_CP * AMBIENT_K))
            .powf(3.5);
        let (target, time) = if exhaust.blown_off {
            (0.0, VENT_TIME)
        } else {
            (
                ((ratio - 1.0) * AMBIENT_BAR).min(turbo.boost_bar),
                FILL_TIME,
            )
        };
        self.pressure += (target - self.pressure) * (1.0 - (-dt / time).exp());
    }

    /// The pressure as a share of full boost, 0 to 1.
    pub(crate) fn boost(&self, turbo: &Turbo) -> f64 {
        (self.pressure / turbo.boost_bar).clamp(0.0, 1.0)
    }

    /// The shaft's speed, rpm.
    pub(crate) fn rpm(&self, turbo: &Turbo) -> f64 {
        (2.0 * self.energy / turbo.inertia()).sqrt() * 30.0 / PI
    }

    /// The shaft's speed as a share of the one that makes full boost at little flow.
    pub(crate) fn speed_share(&self, turbo: &Turbo) -> f64 {
        (2.0 * self.energy / turbo.inertia()).sqrt() / turbo.full_boost_speed(0.0)
    }
}
