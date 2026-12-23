//! A synthesized internal combustion engine sound for the simulated revs.
//!
//! The engine is built the way it makes noise: a cylinder fires every half turn of the crankshaft
//! divided by the number of cylinders, each firing is a pulse, and the exhaust shapes the pulses
//! with resonances that stay at fixed frequencies whatever the revs. So the pitch follows the
//! revs while the body of the sound does not, which is what makes it sound like an engine and
//! not like a recording played faster. The sound is a sum of harmonics of the crankshaft
//! frequency, plus intake noise, with a little irregularity so that it is not a perfect tone.
//!
//! Three sounds are made, each from the engine's state: [`EngineSound`], the synthesizer;
//! [`SampledEngine`], recordings played faster and slower; and [`HybridEngine`], the synthesizer
//! for the pitch with the recordings for the texture.
//!
//! The crate knows nothing about any game. A game gives it the engine's state and a buffer to
//! fill, from whatever thread plays the sound.

#![forbid(unsafe_code)]

mod delay_line;
mod engine_sound;
mod engine_state;
mod engine_voice;
mod gas;
mod high_pass;
mod hybrid_engine;
mod loop_player;
mod low_pass;
mod noise;
mod one_pole;
mod one_shot;
mod pipe_cylinder;
mod pipe_engine;
mod pipe_tuning;
mod recording;
mod sampled_engine;
mod softened;
mod spec_error;
mod waveguide;

pub use engine_sound::{EngineSound, EngineSoundSpec};
pub use engine_state::EngineState;
pub use engine_voice::EngineVoice;
pub use gas::{
    CylinderSpec, EngineFacts, GAS_RATE, GasEngine, GasPreset, GasSpec, MIC_POSITIONS, MicPosition,
    Microphone, PipeSpec,
};
pub use hybrid_engine::{HybridEngine, HybridSpec};
pub use pipe_engine::PipeEngine;
pub use pipe_tuning::PipeTuning;
pub use recording::Recording;
pub use sampled_engine::{SampledEngine, SamplerSpec};
pub use softened::Softened;
pub use spec_error::SpecError;

use delay_line::DelayLine;
use high_pass::HighPass;
use loop_player::LoopPlayer;
use low_pass::LowPass;
use noise::Noise;
use one_pole::OnePole;
use one_shot::OneShot;
use waveguide::WaveGuide;
