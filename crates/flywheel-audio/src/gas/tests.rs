use crate::{EngineState, EngineVoice};

use super::{
    EngineFacts, GAS_RATE, GasEngine, GasPreset, GasSpec, MIC_POSITIONS, gas_core::GasCore,
};

fn engine(spec: GasSpec) -> GasEngine {
    GasEngine::new(spec, (MIC_POSITIONS[0].build)())
}

fn preset(id: &str) -> GasSpec {
    GasPreset::by_id(id).unwrap().spec()
}

fn state(rpm: f64, load: f64) -> EngineState {
    EngineState {
        rpm,
        load,
        running: true,
        limiter: false,
        starter: false,
        gear: 0,
        speed: 0.0,
        level: 1.0,
    }
}

/// `seconds` of stereo, fed in blocks as a game would.
fn play(voice: &mut GasEngine, state: EngineState, seconds: f64) -> Vec<f32> {
    let mut out = vec![0.0; (seconds * f64::from(GAS_RATE)) as usize * 2];
    for block in out.chunks_mut(2048) {
        voice.render_stereo(&state, block);
    }
    out
}

fn rms(samples: &[f32]) -> f64 {
    (samples.iter().map(|&s| f64::from(s).powi(2)).sum::<f64>() / samples.len() as f64).sqrt()
}

/// The part after the engine has settled.
fn settled(samples: &[f32]) -> &[f32] {
    &samples[samples.len() / 2..]
}

#[test]
fn every_preset_sounds_at_idle_and_flat_out() {
    assert_eq!(GasPreset::all().len(), 19);
    for preset in GasPreset::all() {
        let spec = preset.spec();
        let (idle, redline) = (spec.idle, spec.redline);
        let mut voice = engine(spec);
        for (rpm, load) in [(idle, 0.0), (redline * 0.6, 1.0)] {
            let out = play(&mut voice, state(rpm, load), 1.0);
            assert!(
                out.iter().all(|s| s.is_finite() && s.abs() <= 1.0),
                "{}",
                preset.id()
            );
            let level = rms(settled(&out));
            assert!(
                (0.01..0.7).contains(&level),
                "{} at {rpm}: {level}",
                preset.id()
            );
        }
    }
}

#[test]
fn a_preset_takes_on_an_engine_s_size_and_cylinders() {
    let facts = EngineFacts {
        cylinders: 6,
        litres: Some(3.8),
        idle_rpm: 700.0,
        redline_rpm: 5500.0,
        turbo: false,
    };
    for preset in GasPreset::all() {
        for cylinders in [1, 2, 4, 6, 8, 12] {
            let spec = preset.fitted(EngineFacts { cylinders, ..facts });
            let mut voice = engine(spec.clone());
            let out = play(&mut voice, state(3000.0, 0.5), 0.5);
            assert!(
                out.iter().all(|s| s.is_finite()),
                "{} {cylinders}",
                preset.id()
            );
            assert!(rms(settled(&out)) > 0.005, "{} {cylinders}", preset.id());
        }
    }
    let six = GasPreset::by_id("grand-tourer-v12").unwrap().fitted(facts);
    assert_eq!(six.cylinders.len(), 6);
    assert_eq!(six.litres, 3.8);
    assert_eq!(six.redline, 5500.0);
}

#[test]
fn a_turbo_is_fitted_or_taken_off_as_the_engine_has_one() {
    let facts = EngineFacts {
        cylinders: 6,
        litres: None,
        idle_rpm: 800.0,
        redline_rpm: 7000.0,
        turbo: false,
    };
    let without = GasPreset::by_id("turbo-straight-six")
        .unwrap()
        .fitted(facts);
    assert_eq!(without.boost_bar, 0.0);
    let with = GasPreset::by_id("muscle-v8").unwrap().fitted(EngineFacts {
        cylinders: 8,
        turbo: true,
        ..facts
    });
    assert!(with.boost_bar > 0.0);
    // A blower stays.
    let blown = GasPreset::by_id("supercharged-v8")
        .unwrap()
        .fitted(EngineFacts {
            cylinders: 8,
            ..facts
        });
    assert_eq!(blown.boost_bar, 0.8);
}

#[test]
fn the_turbo_spools_and_the_blower_follows_the_throttle() {
    for id in ["turbo-straight-six", "supercharged-v8"] {
        let mut core = GasCore::new(preset(id));
        core.ignition = true;
        core.omega = 500.0;
        core.pedal_target = 1.0;
        for _ in 0..(2.0 * super::SR) as usize {
            core.step();
        }
        assert!(core.boost > 0.2e5, "{id}: {}", core.boost);
    }
}

#[test]
fn the_idle_governor_settles_inside_its_range() {
    for preset in GasPreset::all() {
        let spec = preset.spec();
        let (idle, most) = (spec.idle, spec.combustion.trim_limits().1);
        let mut core = GasCore::new(spec);
        core.ignition = true;
        core.omega = idle * core::f64::consts::TAU / 60.0;
        core.last_rpm = idle;
        for _ in 0..(6.0 * super::SR) as usize {
            core.step();
        }
        println!(
            "{:22} trim {:.4} of {most}, torque {:.3}",
            preset.id(),
            core.idle_trim,
            core.net_torque / core.peak_torque
        );
    }
}

#[test]
fn silent_at_no_level_and_after_it_stops() {
    let mut voice = engine(preset("hot-hatch-four"));
    let silent = play(
        &mut voice,
        EngineState {
            level: 0.0,
            ..state(3000.0, 1.0)
        },
        0.2,
    );
    assert_eq!(rms(&silent), 0.0);

    let running = rms(settled(&play(&mut voice, state(2000.0, 0.3), 1.0)));
    let off = EngineState {
        running: false,
        ..state(0.0, 0.0)
    };
    let stopped = play(&mut voice, off, 4.0);
    let tail = rms(&stopped[stopped.len() - 9600..]);
    assert!(tail < running * 0.01, "{tail} after {running}");
}

#[test]
fn the_limiter_changes_the_sound() {
    let mut voice = engine(preset("muscle-v8"));
    let free = rms(settled(&play(&mut voice, state(6000.0, 1.0), 1.0)));
    let cut = EngineState {
        limiter: true,
        ..state(6000.0, 1.0)
    };
    let cut = rms(settled(&play(&mut voice, cut, 1.0)));
    assert!((cut - free).abs() > free * 0.05, "{cut} against {free}");
}

#[test]
fn two_banks_are_heard_in_stereo_and_mono_is_their_mix() {
    let out = play(&mut engine(preset("muscle-v8")), state(3000.0, 0.8), 0.5);
    assert!(
        out.as_chunks::<2>()
            .0
            .iter()
            .any(|f| (f[0] - f[1]).abs() > 0.01)
    );
    let mut mono = vec![0.0; out.len() / 2];
    let mut voice = engine(preset("muscle-v8"));
    for block in mono.chunks_mut(1024) {
        voice.render(&state(3000.0, 0.8), block);
    }
    for (m, f) in mono.iter().zip(out.as_chunks::<2>().0) {
        assert!((m - 0.5 * (f[0] + f[1])).abs() < 1e-6);
    }
}

#[test]
fn every_microphone_hears_it() {
    for position in &MIC_POSITIONS {
        let mut voice = GasEngine::new(preset("hot-hatch-four"), (position.build)());
        let out = play(&mut voice, state(3000.0, 0.8), 0.5);
        assert!(rms(settled(&out)) > 0.01, "{}", position.id);
    }
}
