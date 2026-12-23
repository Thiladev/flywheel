//! Writes WAV files of the gas simulation's engines, to listen to them without starting the game:
//!
//! ```text
//! cargo run -p flywheel-audio --example gas_preview --release [output folder] [microphone]
//! ```
//!
//! Each file is stereo, 48 kHz, 16 bit: the engine is started, idles, pulls through two gears to
//! the redline, holds it on the limiter, lifts off and falls back to idle. The microphone is
//! `outside` (the default), `engine-bay` or `cabin`. It also says how much faster than real time
//! each engine is simulated.

use std::{fs, io, path::PathBuf, time::Instant};

use flywheel_audio::{EngineState, GAS_RATE, GasEngine, GasPreset, MIC_POSITIONS};

/// Frames a call, as the game's sound thread asks for them.
const BLOCK: usize = 1024;

fn main() -> io::Result<()> {
    let mut arguments = std::env::args().skip(1);
    let folder = arguments
        .next()
        .map_or_else(|| PathBuf::from("target/gas-preview"), PathBuf::from);
    let wanted = arguments.next();
    let position = MIC_POSITIONS
        .iter()
        .find(|p| wanted.as_deref().is_none_or(|w| w == p.id))
        .ok_or_else(|| io::Error::other("no such microphone"))?;
    fs::create_dir_all(&folder)?;

    for preset in GasPreset::all() {
        let spec = preset.spec();
        let (idle, redline) = (spec.idle, spec.redline);
        let mut engine = GasEngine::new(spec, (position.build)());
        let mut samples: Vec<i16> = Vec::new();
        let mut spent = 0.0;
        let mut render = |seconds: f64, state: &dyn Fn(f64) -> EngineState| {
            let blocks = (seconds * f64::from(GAS_RATE)) as usize / BLOCK;
            let mut block = vec![0.0f32; BLOCK * 2];
            for i in 0..blocks {
                let now = state(i as f64 / blocks as f64);
                let started = Instant::now();
                engine.render(&now, &mut block);
                spent += started.elapsed().as_secs_f64();
                samples.extend(block.iter().map(|&x| (x * 32767.0) as i16));
            }
        };
        let running = |rpm: f64, load: f64, gear: u8| EngineState {
            rpm,
            load,
            boost: 0.0,
            shaft: 0.0,
            running: true,
            limiter: false,
            starter: false,
            gear,
            speed: f64::from(gear) * rpm / redline * 20.0,
            level: 1.0,
        };
        let span = redline - idle;
        render(1.0, &|_| EngineState {
            running: false,
            starter: true,
            ..running(idle * 0.3, 0.0, 0)
        });
        render(3.0, &|_| running(idle, 0.0, 0));
        render(3.0, &|t| running(idle + span * t, 1.0, 1));
        render(0.3, &|_| running(redline * 0.75, 0.0, 0));
        render(3.5, &|t| running(redline * (0.65 + 0.35 * t), 1.0, 2));
        render(1.5, &|t| EngineState {
            limiter: (t * 18.0).fract() < 0.5,
            ..running(redline, 1.0, 2)
        });
        render(4.0, &|t| running(redline - 0.8 * span * t, 0.0, 2));
        render(3.0, &|t| running(idle + 0.2 * span * (1.0 - t), 0.0, 0));

        let path = folder.join(format!("{}.wav", preset.id()));
        fs::write(&path, wav(&samples))?;
        let level = (samples.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>()
            / samples.len() as f64)
            .sqrt()
            / 32768.0;
        let seconds = samples.len() as f64 / 2.0 / f64::from(GAS_RATE);
        println!(
            "{} (rms {level:.3}, {:.0}x real time)",
            path.display(),
            seconds / spent
        );
    }
    Ok(())
}

fn wav(samples: &[i16]) -> Vec<u8> {
    let data_len = (samples.len() * 2) as u32;
    let mut out = Vec::with_capacity(44 + samples.len() * 2);
    out.extend(b"RIFF");
    out.extend((36 + data_len).to_le_bytes());
    out.extend(b"WAVEfmt ");
    out.extend(16u32.to_le_bytes());
    out.extend(1u16.to_le_bytes()); // PCM
    out.extend(2u16.to_le_bytes()); // stereo
    out.extend(GAS_RATE.to_le_bytes());
    out.extend((GAS_RATE * 4).to_le_bytes());
    out.extend(4u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend(data_len.to_le_bytes());
    for sample in samples {
        out.extend(sample.to_le_bytes());
    }
    out
}
