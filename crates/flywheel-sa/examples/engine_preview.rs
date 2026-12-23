//! Writes WAV files of an engine sound (the synthesizer with the game's own recordings as texture), to listen to it
//! without starting the game:
//!
//! `cargo run -p flywheel-sa --example engine_preview --release -- <game folder> <out folder> <model id>...`
//!
//! The model ids are the game's (475 is the Sabre, 558 the Uranus, 451 the Turismo, 461 the PCJ).
//! Each file is mono, 44.1 kHz: the engine idling, pulling hard to the redline, against the
//! limiter, lifting off, cruising and back to idle, with the recordings of the sound its engine names and the
//! idle and redline of the engine the plugin gives it.

use std::{env, fs, path::PathBuf};

use flywheel_audio::{EngineSoundSpec, EngineState};
use flywheel_sa::{engine_voices::EngineVoices, vehicles::Vehicles};

const RATE: u32 = 44_100;

fn wav(samples: &[i16]) -> Vec<u8> {
    let data_len = (samples.len() * 2) as u32;
    let mut out = Vec::new();
    out.extend(b"RIFF");
    out.extend((36 + data_len).to_le_bytes());
    out.extend(b"WAVEfmt ");
    out.extend(16u32.to_le_bytes());
    out.extend(1u16.to_le_bytes());
    out.extend(1u16.to_le_bytes());
    out.extend(RATE.to_le_bytes());
    out.extend((RATE * 2).to_le_bytes());
    out.extend(2u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend(data_len.to_le_bytes());
    out.extend(samples.iter().flat_map(|s| s.to_le_bytes()));
    out
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    let [game, out, models @ ..] = args.as_slice() else {
        eprintln!("usage: engine_preview <game folder> <out folder> <model id>...");
        return;
    };
    let voices = EngineVoices::open(Some(&PathBuf::from(game).join("audio")));
    let vehicles = Vehicles::load(None);
    fs::create_dir_all(out).expect("the output folder");

    for model in models {
        let model: u32 = model.parse().expect("a model id is a number");
        let name = vehicles
            .catalog()
            .vehicle(model)
            .map_or_else(|| model.to_string(), |entry| entry.name.clone());
        let engine = vehicles
            .tuning_for(i16::try_from(model).unwrap_or(0))
            .map(|tuning| tuning.engine)
            .unwrap_or_default();
        let idle_rpm = engine.idle_rpm.unwrap_or(850.0);
        let redline_rpm = engine.redline_rpm.unwrap_or(6500.0);
        let built = voices
            .build(
                f64::from(RATE),
                engine.sound.as_deref(),
                EngineSoundSpec {
                    cylinders: engine.cylinders.unwrap_or(6).clamp(1, 12),
                    idle_rpm,
                    redline_rpm,
                },
            )
            .expect("a valid engine");
        let mut sound = built.voice;

        let mut samples = Vec::new();
        let mut play = |seconds: f64, state: &dyn Fn(f64) -> EngineState| {
            let frames = (seconds * f64::from(RATE)) as usize;
            let mut chunk = vec![0.0f32; 441];
            let mut done = 0;
            while done < frames {
                sound.render(&state(done as f64 / frames as f64), &mut chunk);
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
        let span = redline_rpm - idle_rpm;
        play(3.0, &|_| running(idle_rpm, 0.05, false));
        play(5.0, &|t| running(idle_rpm + span * t, 1.0, false));
        play(1.5, &|_| running(redline_rpm, 1.0, true));
        play(4.0, &|t| running(redline_rpm - 0.75 * span * t, 0.0, false));
        play(3.0, &|_| running(idle_rpm + 0.2 * span, 0.3, false));
        play(3.0, &|t| {
            running(idle_rpm + 0.2 * span * (1.0 - t), 0.0, false)
        });
        // The same stretch of pulling in short pulls: through to the redline in 3 s, let go,
        // twice, as a car does between gear changes.
        for _ in 0..2 {
            play(3.0, &|t| {
                running(idle_rpm + 0.3 * span + 0.7 * span * t, 1.0, false)
            });
            play(1.5, &|t| {
                running(idle_rpm + span * (1.0 - 0.5 * t), 0.0, false)
            });
        }

        let path = PathBuf::from(out).join(format!("{name}-{model}.wav"));
        fs::write(&path, wav(&samples)).expect("a wav file");
        println!(
            "{}: sound {}{}, idle {idle_rpm:.0} to redline {redline_rpm:.0} rpm",
            path.display(),
            engine.sound.as_deref().unwrap_or("none"),
            built
                .without_recordings
                .map_or(String::new(), |reason| format!(
                    " ({reason}, synthesizer alone)"
                )),
        );
    }
}
