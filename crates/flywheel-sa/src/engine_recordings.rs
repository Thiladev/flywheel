//! The recordings of one vehicle model's engine, taken from the game's sound banks.
//!
//! The dummy bank of a model (the one other cars' engines use) has the idle loop; the player bank
//! has the pulling recording, the cruise loop and the lift-off sound.

use flywheel_audio::{Recording, SamplerSpec};

use crate::{banks::Bank, banks::BankFiles, engine_banks::EngineBanks};

/// Where each recording is in its bank.
const IDLE: usize = 1;
const ACCEL: usize = 0;
const CRUISE: usize = 1;
const LIFT_OFF: usize = 2;

/// The four recordings of an engine, ready to play.
#[derive(Clone, Debug)]
pub struct EngineRecordings {
    idle: Recording,
    cruise: Recording,
    accel: Recording,
    lift_off: Recording,
}

fn recording(bank: &Bank, sound: usize, what: &str) -> Result<Recording, String> {
    let sound = bank
        .sounds
        .get(sound)
        .ok_or_else(|| format!("the bank has no {what} sound"))?;
    Recording::new(&sound.samples, sound.sample_rate, sound.loop_start)
        .ok_or_else(|| format!("the {what} sound is too short"))
}

impl EngineRecordings {
    /// Reads the recordings of the banks `banks` from the game's files.
    ///
    /// # Errors
    /// When a bank cannot be read or lacks a sound.
    pub fn load(files: &BankFiles, banks: EngineBanks) -> Result<Self, String> {
        let player = files.load(banks.player).map_err(|e| e.to_string())?;
        let dummy = files.load(banks.dummy).map_err(|e| e.to_string())?;
        Ok(Self {
            idle: recording(&dummy, IDLE, "idle")?,
            cruise: recording(&player, CRUISE, "cruise")?,
            accel: recording(&player, ACCEL, "acceleration")?,
            lift_off: recording(&player, LIFT_OFF, "lift-off")?,
        })
    }

    /// The recordings with the revs they are played over.
    #[must_use]
    pub fn into_spec(self, idle_rpm: f64, redline_rpm: f64) -> SamplerSpec {
        SamplerSpec {
            idle: self.idle,
            cruise: self.cruise,
            accel: self.accel,
            lift_off: self.lift_off,
            idle_rpm,
            redline_rpm,
        }
    }
}
