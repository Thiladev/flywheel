//! Writes WAV files of the engine sound, to listen to it without starting the game:
//!
//! ```text
//! cargo run -p flywheel-audio --example preview --release [output folder]
//! ```
//!
//! Each file is mono, 44.1 kHz, 16 bit: an engine idling, revving up under load to the redline,
//! holding it against the limiter, then lifting off and falling back to idle, for 4, 6 and 8
//! cylinders, and for 8 cylinders again with everything above 3000, 2000, 1200 and 800 Hz taken
//! off (`engine-8-cylinders-below-2000-hz.wav`, and so on).

use std::{fs, io, path::PathBuf};

use flywheel_audio::{EngineSound, EngineSoundSpec, EngineState, EngineVoice, Softened};

const RATE: u32 = 44_100;

fn main() -> io::Result<()> {
    let folder = std::env::args_os()
        .nth(1)
        .map_or_else(|| PathBuf::from("target/engine-preview"), PathBuf::from);
    fs::create_dir_all(&folder)?;

    let variants = [
        (4, None),
        (6, None),
        (8, None),
        (8, Some(3000.0)),
        (8, Some(2000.0)),
        (8, Some(1200.0)),
        (8, Some(800.0)),
    ];
    for (cylinders, cutoff) in variants {
        let spec = EngineSoundSpec {
            cylinders,
            idle_rpm: 850.0,
            redline_rpm: 6500.0,
        };
        let engine = EngineSound::new(f64::from(RATE), spec).expect("a valid engine");
        let mut engine: Box<dyn EngineVoice> = match cutoff {
            Some(hz) => Box::new(Softened::new(engine, f64::from(RATE), hz)),
            None => Box::new(engine),
        };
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

        let name = match cutoff {
            Some(hz) => format!("engine-{cylinders}-cylinders-below-{hz:.0}-hz.wav"),
            None => format!("engine-{cylinders}-cylinders.wav"),
        };
        let path = folder.join(name);
        fs::write(&path, wav(&samples))?;
        println!("{}", path.display());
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
