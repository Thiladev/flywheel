//! The synthesized engine sound (one of `sound_models`), played through the Windows wave out API
//! on a thread of its own.
//!
//! The game thread says what the engine is doing, once a frame ([`update`]). The thread renders
//! the sound in small buffers from the latest state and keeps the device fed. If the game stops
//! calling (paused, left the car, Flywheel switched off) the sound fades out by itself.

use core::ffi::c_void;
use std::{
    sync::{
        Mutex, OnceLock, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use flywheel_audio::{EngineState, EngineVoice};

use crate::{
    session::Voice,
    sound_models::{Build, SAMPLE_RATE},
    sound_settings::SoundSettings,
};

const BUFFER_FRAMES: usize = 1024;
const BUFFERS: usize = 4;
const CHANNELS: usize = 2;
const BYTES_PER_FRAME: u32 = CHANNELS as u32 * 2;
/// The sound fades out if the game has not updated it for this long.
const STALE_AFTER: Duration = Duration::from_millis(150);

const WAVE_MAPPER: u32 = u32::MAX;
const CALLBACK_NULL: u32 = 0;
const WAVE_FORMAT_PCM: u16 = 1;
const WHDR_DONE: u32 = 1;
const MMSYSERR_NOERROR: u32 = 0;

#[repr(C)]
struct WaveFormat {
    format_tag: u16,
    channels: u16,
    samples_per_second: u32,
    bytes_per_second: u32,
    block_align: u16,
    bits_per_sample: u16,
    extra_size: u16,
}

#[repr(C)]
struct WaveHeader {
    data: *mut u8,
    length: u32,
    recorded: u32,
    user: usize,
    flags: u32,
    loops: u32,
    next: *mut WaveHeader,
    reserved: usize,
}

#[link(name = "winmm")]
unsafe extern "system" {
    fn waveOutOpen(
        device: *mut *mut c_void,
        id: u32,
        format: *const WaveFormat,
        callback: usize,
        instance: usize,
        flags: u32,
    ) -> u32;
    fn waveOutPrepareHeader(device: *mut c_void, header: *mut WaveHeader, size: u32) -> u32;
    fn waveOutWrite(device: *mut c_void, header: *mut WaveHeader, size: u32) -> u32;
}

/// What the game thread last said.
#[derive(Clone, Copy)]
struct Latest {
    voice: Voice,
    settings: SoundSettings,
    at: Instant,
}

/// The state the game thread hands to the sound thread.
struct Shared {
    /// Behind a lock, which is only ever held to copy it.
    latest: Mutex<Option<Latest>>,
    /// The device is open and the thread is playing.
    playing: AtomicBool,
}

static SHARED: OnceLock<Shared> = OnceLock::new();
static STARTED: Mutex<bool> = Mutex::new(false);

fn shared() -> &'static Shared {
    SHARED.get_or_init(|| Shared {
        latest: Mutex::new(None),
        playing: AtomicBool::new(false),
    })
}

/// Whether the synthesized sound is playing, so that the game's own engine sound should be muted.
pub fn is_playing() -> bool {
    SHARED
        .get()
        .is_some_and(|shared| shared.playing.load(Ordering::Relaxed))
}

/// Tells the sound what the engine is doing. Starts the sound thread the first time.
pub fn update(voice: &Voice, settings: SoundSettings) {
    ensure_started();
    *shared()
        .latest
        .lock()
        .unwrap_or_else(PoisonError::into_inner) = Some(Latest {
        voice: *voice,
        settings,
        at: Instant::now(),
    });
}

fn ensure_started() {
    let mut started = STARTED.lock().unwrap_or_else(PoisonError::into_inner);
    if *started {
        return;
    }
    *started = true;
    let shared = shared();
    let spawned = thread::Builder::new()
        .name("flywheel-sound".to_owned())
        .spawn(move || {
            if let Err(reason) = play(shared) {
                tracing::error!("engine sound stopped: {reason}");
            }
            // The game's own engine sound takes over again.
            shared.playing.store(false, Ordering::Relaxed);
        });
    if let Err(e) = spawned {
        tracing::error!("starting the engine sound thread failed: {e}");
    }
}

/// The sound thread. Only returns on an error.
fn play(shared: &'static Shared) -> Result<(), String> {
    let format = WaveFormat {
        format_tag: WAVE_FORMAT_PCM,
        channels: CHANNELS as u16,
        samples_per_second: SAMPLE_RATE,
        bytes_per_second: SAMPLE_RATE * BYTES_PER_FRAME,
        block_align: BYTES_PER_FRAME as u16,
        bits_per_sample: 16,
        extra_size: 0,
    };
    let mut device: *mut c_void = core::ptr::null_mut();
    // SAFETY: `device` and `format` are valid for the call; no callback is used.
    let result = unsafe {
        waveOutOpen(
            &raw mut device,
            WAVE_MAPPER,
            &raw const format,
            0,
            0,
            CALLBACK_NULL,
        )
    };
    if result != MMSYSERR_NOERROR {
        return Err(format!("waveOutOpen failed with code {result}"));
    }

    // The buffers and their headers live as long as the thread, at stable addresses.
    let mut buffers: Vec<Vec<i16>> = (0..BUFFERS)
        .map(|_| vec![0; BUFFER_FRAMES * CHANNELS])
        .collect();
    let mut headers: Vec<Box<WaveHeader>> = buffers
        .iter_mut()
        .map(|buffer| {
            Box::new(WaveHeader {
                data: buffer.as_mut_ptr().cast(),
                length: BUFFER_FRAMES as u32 * BYTES_PER_FRAME,
                recorded: 0,
                user: 0,
                flags: 0,
                loops: 0,
                next: core::ptr::null_mut(),
                reserved: 0,
            })
        })
        .collect();
    let header_size = core::mem::size_of::<WaveHeader>() as u32;

    let mut synth: Option<(Option<Box<dyn EngineVoice>>, Build)> = None;
    let mut float_buffer = vec![0.0f32; BUFFER_FRAMES * CHANNELS];
    let mut first = true;
    shared.playing.store(true, Ordering::Relaxed);

    loop {
        for (index, header) in headers.iter_mut().enumerate() {
            let header_ptr: *mut WaveHeader = &raw mut **header;
            // SAFETY: the header is ours; the driver sets the flags from another thread.
            let flags = unsafe { core::ptr::read_volatile(&raw const (*header_ptr).flags) };
            if !first && flags & WHDR_DONE == 0 {
                continue;
            }

            let latest = *shared.latest.lock().unwrap_or_else(PoisonError::into_inner);
            float_buffer.fill(0.0);
            if let Some(Latest {
                voice,
                settings,
                at,
            }) = latest
            {
                // The engine is built anew if the vehicle's engine or the settings changed.
                let wanted = Build::new(&voice, settings.model, settings.mic);
                if synth.as_ref().is_none_or(|(_, built)| *built != wanted) {
                    let started = Instant::now();
                    synth = Some(((settings.model.build)(&voice, settings.mic), wanted));
                    tracing::info!(
                        "engine sound: model {}, preset {}, heard from {}, built in {} ms",
                        settings.model.id,
                        voice
                            .preset
                            .map_or("by cylinder count", flywheel_audio::GasPreset::id),
                        settings.mic.id,
                        started.elapsed().as_millis(),
                    );
                }
                if let Some((Some(engine), _)) = &mut synth {
                    let state = state_of(&voice, at.elapsed() < STALE_AFTER);
                    engine.render_stereo(&state, &mut float_buffer);
                }
            }
            for (out, sample) in buffers[index].iter_mut().zip(&float_buffer) {
                *out = (sample * 32767.0) as i16;
            }

            // SAFETY: the header points into `buffers[index]`, which outlives the device use.
            let result = unsafe {
                if first {
                    let prepared = waveOutPrepareHeader(device, header_ptr, header_size);
                    if prepared != MMSYSERR_NOERROR {
                        return Err(format!("waveOutPrepareHeader failed with code {prepared}"));
                    }
                }
                waveOutWrite(device, header_ptr, header_size)
            };
            if result != MMSYSERR_NOERROR {
                return Err(format!("waveOutWrite failed with code {result}"));
            }
        }
        first = false;
        thread::sleep(Duration::from_millis(4));
    }
}

/// `fresh`: the game is still saying what the engine does.
fn state_of(voice: &Voice, fresh: bool) -> EngineState {
    EngineState {
        rpm: voice.rpm,
        load: voice.load,
        running: voice.running,
        limiter: voice.limiter,
        starter: voice.starter,
        gear: voice.gear,
        speed: voice.speed,
        level: if fresh { 1.0 } else { 0.0 },
    }
}
