use core::f64::consts::PI;

use super::{
    DT, GAS_RATE, clamp, gas_core::GasCore, gas_spec::GasSpec, microphone::Microphone,
    studio::Studio,
};
use crate::{engine_state::EngineState, engine_voice::EngineVoice};

/// How fast the crank follows the revs it is given, and the output its level, s.
const RPM_FOLLOW_TIME: f64 = 0.025;
const LEVEL_FOLLOW_TIME: f64 = 0.03;
/// Below this crank speed (rad/s) a switched-off engine is at rest.
const REST_SPEED: f64 = 1.0;
/// How long it is simulated at rest, to let the pipes ring out, output samples.
const RING_OUT: u32 = GAS_RATE * 2;

/// An engine sound from the gas simulation, at [`GAS_RATE`] in stereo.
#[derive(Debug)]
pub struct GasEngine {
    core: GasCore,
    studio: Studio,
    level: f64,
    at_rest: u32,
    /// The pedal over the last moment, for how hard a gear lands.
    drive: f64,
    started: bool,
}

impl GasEngine {
    /// Building it runs the engine for most of a second of its own time to set the levels.
    #[must_use]
    pub fn new(spec: GasSpec, microphone: Box<dyn Microphone>) -> Self {
        Self {
            core: GasCore::new(spec),
            studio: Studio::new(microphone),
            level: 0.0,
            at_rest: 0,
            drive: 0.0,
            started: false,
        }
    }

    /// Takes over what the game says, and returns the crank speed it asks for.
    fn drive(&mut self, state: &EngineState) -> f64 {
        let core = &mut self.core;
        let target = state.rpm.max(0.0) * 2.0 * PI / 60.0;
        core.pedal_target = clamp(state.load, 0.0, 1.0);
        core.cranking = state.starter && !state.running;
        core.ignition = state.running || state.starter;
        core.limiting = state.limiter;
        core.speed = state.speed.abs();
        if !self.started {
            // Getting into a car with the engine running: it is already at its speed.
            self.started = true;
            core.omega = target;
            core.last_rpm = core.rpm();
            core.gear = state.gear;
        }
        if state.gear != core.gear {
            if state.gear != 0 {
                // Dogs and synchros engaging.
                core.clunk = 6.0 + 9.0 * clamp(self.drive, 0.0, 1.0);
            }
            core.gear = state.gear;
        }
        target
    }
}

impl EngineVoice for GasEngine {
    fn render(&mut self, state: &EngineState, out: &mut [f32]) {
        let mut stereo = [0.0_f32; 512];
        for chunk in out.chunks_mut(stereo.len() / 2) {
            self.render_stereo(state, &mut stereo[..chunk.len() * 2]);
            for (sample, pair) in chunk.iter_mut().zip(stereo.as_chunks::<2>().0) {
                *sample = 0.5 * (pair[0] + pair[1]);
            }
        }
    }

    fn render_stereo(&mut self, state: &EngineState, out: &mut [f32]) {
        let target = self.drive(state);
        let level = clamp(state.level, 0.0, 1.0);
        let crank = DT / RPM_FOLLOW_TIME;
        let fade = 1.0 / (LEVEL_FOLLOW_TIME * f64::from(GAS_RATE));
        for frame in out.as_chunks_mut::<2>().0 {
            let rest = !self.core.ignition && self.core.omega < REST_SPEED && target < REST_SPEED;
            self.at_rest = if rest {
                self.at_rest.saturating_add(1)
            } else {
                0
            };
            // Nothing to hear: not worth simulating.
            if self.at_rest > RING_OUT || (level == 0.0 && self.level < 1e-4) {
                self.level = 0.0;
                frame.fill(0.0);
                continue;
            }
            for _ in 0..2 {
                self.core.omega += (target - self.core.omega) * crank;
                let signals = self.core.step();
                self.studio.hear(signals);
            }
            self.drive += (self.core.pedal - self.drive) * fade * 0.2;
            self.level += (level - self.level) * fade;
            let (left, right) = self.studio.frame();
            frame[0] = (left * self.level) as f32;
            frame[1] = (right * self.level) as f32;
        }
    }
}
