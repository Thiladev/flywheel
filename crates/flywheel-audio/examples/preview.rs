//! Writes WAV files of the engine sound, to listen to it without starting the game:
//!
//! ```text
//! cargo run -p flywheel-audio --example preview --release [output folder]
//! ```
//!
//! Each file is mono, 44.1 kHz, 16 bit: an engine idling, revving up under load to the redline,
//! holding it against the limiter, then lifting off and falling back to idle. There is one for
//! each kind of engine (the pipe model, with everything above 3000 Hz taken off).

use std::{fs, io, path::PathBuf};

use flywheel_audio::{EngineSoundSpec, EngineState, EngineVoice, PipeEngine, Softened};
use flywheel_drivetrain::{
    EngineLayout, FlatLayout, FlatPlaneVLayout, InlineLayout, RotaryLayout, VLayout,
};

const RATE: u32 = 44_100;

/// Nothing above this is kept, as in the game.
const CUTOFF_HZ: f64 = 3000.0;

fn main() -> io::Result<()> {
    let folder = std::env::args_os()
        .nth(1)
        .map_or_else(|| PathBuf::from("target/engine-preview"), PathBuf::from);
    fs::create_dir_all(&folder)?;

    let engines: [(&str, &dyn EngineLayout, u32, f64, f64); 12] = [
        ("inline-4", &InlineLayout, 4, 800.0, 6500.0),
        ("flat-4-boxer", &FlatLayout, 4, 800.0, 7000.0),
        ("flat-6", &FlatLayout, 6, 800.0, 7500.0),
        ("inline-6-truck-diesel", &InlineLayout, 6, 650.0, 2800.0),
        ("v6", &FlatPlaneVLayout, 6, 650.0, 5500.0),
        ("v8-cross-plane", &VLayout, 8, 700.0, 5800.0),
        ("v8-flat-plane", &FlatPlaneVLayout, 8, 1000.0, 8500.0),
        ("v12", &FlatPlaneVLayout, 12, 1000.0, 8000.0),
        ("v-twin", &FlatPlaneVLayout, 2, 900.0, 5500.0),
        ("v4-bike", &FlatPlaneVLayout, 4, 1100.0, 11000.0),
        ("single-bike", &InlineLayout, 1, 1800.0, 10500.0),
        ("rotary", &RotaryLayout, 4, 850.0, 8000.0),
    ];
    for (label, layout, cylinders, idle, redline) in engines {
        let rate = f64::from(RATE);
        let spec = EngineSoundSpec {
            cylinders,
            idle_rpm: idle,
            redline_rpm: redline,
        };
        let pipes = PipeEngine::new(rate, spec, layout).expect("a valid engine");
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
            starter: false,
            gear: 0,
            speed: 0.0,
            level: 1.0,
        };
        let span = redline - idle;
        render(3.0, &|_| running(idle, 0.05, false)); // idle
        render(5.0, &|t| running(idle + span * t, 1.0, false)); // full throttle to the redline
        render(1.5, &|_| running(redline, 1.0, true)); // against the limiter
        render(4.0, &|t| running(redline - 0.8 * span * t, 0.0, false)); // off the throttle
        render(3.0, &|_| running(idle + 0.2 * span, 0.35, false)); // cruising
        render(3.0, &|t| running(idle + 0.2 * span * (1.0 - t), 0.0, false)); // back to idle

        let name = format!("{label}.wav");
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
