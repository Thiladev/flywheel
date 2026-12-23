//! The sound of an internal combustion engine, made from the state of a simulated one.
//!
//! [`GasEngine`] simulates the gas in the engine: its cylinders, valves and pipes, so that the
//! sound comes out of how the engine works and not out of recordings. A game gives it the
//! engine's state and a buffer to fill, from whatever thread plays the sound. [`GasPreset`] has
//! the engines it knows how to build.
//!
//! The crate knows nothing about any game.

#![forbid(unsafe_code)]

mod engine_state;
mod gas;

pub use engine_state::EngineState;
pub use gas::{
    CylinderSpec, EngineFacts, GAS_RATE, GasEngine, GasPreset, GasSpec, MIC_POSITIONS, MicPosition,
    Microphone, PipeSpec,
};
