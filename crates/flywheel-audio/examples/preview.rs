//! Writes WAV files of the engine sound, to listen to it without starting the game:
//!
//! ```text
//! cargo run -p flywheel-audio --example preview --release [output folder]
//! ```
//!
//! Each file is mono, 44.1 kHz, 16 bit: an engine idling, revving up under load to the redline,
//! holding it against the limiter, then lifting off and falling back to idle. They are the pipe
//! model with 4 and 8 cylinders, at several roughnesses (see `PipeTuning`), with everything above
//! 3000 Hz taken off.

use std::{fs, io, path::PathBuf};

use flywheel_audio::{EngineSoundSpec, EngineState, EngineVoice, PipeEngine, PipeTuning, Softened};

const RATE: u32 = 44_100;

/// Nothing above this is kept, as in the game.
const CUTOFF_HZ: f64 = 3000.0;

fn main() -> io::Result<()> {
    let folder = std::env::args_os()
        .nth(1)
        .map_or_else(|| PathBuf::from("target/engine-preview"), PathBuf::from);
    fs::create_dir_all(&folder)?;

    let tuned = |crank_wander, intake_hiss, unevenness| PipeTuning {
        crank_wander,
        intake_hiss,
        unevenness,
    };
    let tunings = [
        ("a-as-before", tuned(1.0, 1.0, 1.0)),
        ("b-steady-crank", tuned(0.25, 1.0, 1.0)),
        ("c-less-hiss", tuned(1.0, 0.25, 1.0)),
        ("d-even-pipes", tuned(1.0, 1.0, 0.3)),
        ("e-all-three-halfway", tuned(0.5, 0.5, 0.6)),
        ("f-all-three", tuned(0.25, 0.25, 0.3)),
    ];
    let variants = [4, 8]
        .into_iter()
        .flat_map(|cylinders| tunings.map(|(label, tuning)| (cylinders, label, tuning)));
    for (cylinders, label, tuning) in variants {
        let rate = f64::from(RATE);
        let spec = EngineSoundSpec {
            cylinders,
            idle_rpm: 850.0,
            redline_rpm: 6500.0,
        };
        let pipes = PipeEngine::with_tuning(rate, spec, tuning).expect("a valid engine");
        let mut engine = Softened::new(pipes, rate, CUTOFF_HZ);
        let mut samples = Vec::new();
        let mut render = |seconds: f64, state: &dyn Fn(f64) -> EngineState| {
            let frames = (seconds * f64::from(RATE)) as usize;
            let mut chunk = vec![0.0f32; 441];
            let mut done = 0;
            while done < frames {
                let t = done as f64 / frames as f64;
                engine.render(&state(t), &mut chunk);
                samples.extend(chunk.iter().map(|&x| (x * 32767.0) as i16));
                done += chunk.len();
            }
        };
        let running = |rpm: f64, load: f64, limiter: bool| EngineState {
            rpm,
            load,
            running: true,
            limiter,
            level: 1.0,
        };
        render(3.0, &|_| running(850.0, 0.05, false)); // idle
        render(5.0, &|t| running(850.0 + 5650.0 * t, 1.0, false)); // full throttle to the redline
        render(1.5, &|_| running(6500.0, 1.0, true)); // against the limiter
        render(4.0, &|t| running(6500.0 - 4500.0 * t, 0.0, false)); // off the throttle
        render(3.0, &|_| running(2000.0, 0.35, false)); // cruising
        render(3.0, &|t| running(2000.0 - 1150.0 * t, 0.0, false)); // back to idle

        let name = format!("pipes-{cylinders}-cylinders-{label}.wav");
        let path = folder.join(name);
        fs::write(&path, wav(&samples))?;
        let level = (samples.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>()
            / samples.len() as f64)
            .sqrt()
            / 32768.0;
        println!("{} (rms {level:.3})", path.display());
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
    out.extend(1u16.to_le_bytes()); // mono
    out.extend(RATE.to_le_bytes());
    out.extend((RATE * 2).to_le_bytes());
    out.extend(2u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend(data_len.to_le_bytes());
    for sample in samples {
        out.extend(sample.to_le_bytes());
    }
    out
}
