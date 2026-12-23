use super::{DT, GAM, PATM, RGAS};

/// The gas on one side of a valve and the pipe on the other.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ValveGas {
    /// The volume's pressure, temperature and size.
    pub(crate) pressure: f64,
    pub(crate) temperature: f64,
    pub(crate) volume: f64,
    /// The pipe's pressure, temperature and impedance.
    pub(crate) pipe_pressure: f64,
    pub(crate) pipe_temperature: f64,
    pub(crate) pipe_impedance: f64,
}

/// Gas flow through a valve of `area` between a volume and the end of a pipe. Solved implicitly,
/// so it stays stable however far the valve is open. Returns the mass flow out of the volume,
/// kg/s, and the flow entering the pipe.
pub(crate) fn valve_flow(gas: ValveGas, area: f64) -> (f64, f64) {
    let (pc, tc, tp, z) = (
        gas.pressure,
        gas.temperature,
        gas.pipe_temperature,
        gas.pipe_impedance,
    );
    let pp = if gas.pipe_pressure < 0.1 * PATM {
        0.1 * PATM
    } else {
        gas.pipe_pressure
    };
    let d = pc - pp;
    let out = d >= 0.0;
    let (pu, pd, tu) = if out { (pc, pp, tc) } else { (pp, pc, tp) };
    let rho = pu / (RGAS * tu);
    // The gas expands on the way through, and takes on the pipe's temperature.
    let ratio = (pu / pd).min(6.0) * if out { tp / tc } else { 1.0 };
    let comp = GAM * pc * DT / gas.volume;
    let zt = if out {
        z * ratio + comp
    } else {
        z + comp * ratio
    };
    let k = 2.0 * area * area / rho;
    let flow = 0.5 * (-k * zt + (k * k * zt * zt + 4.0 * k * d.abs()).sqrt());
    // Choked at the speed of sound.
    let flow = flow.min(0.67 * area * (RGAS * tu).sqrt());
    if out {
        (flow * rho, flow * ratio)
    } else {
        // The density at the actual port pressure.
        (-flow * (pp - z * flow).max(0.1 * PATM) / (RGAS * tp), -flow)
    }
}
