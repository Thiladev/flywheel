//! The synthesized engine sound (the pipe model, `PipeEngine`), played through the Windows wave out API on a thread of its own.
//!
//! The game thread says what the engine is doing, once a frame ([`update`]). The thread renders
//! the sound in small buffers from the latest state and keeps the device fed. If the game stops
//! calling (paused, left the car, Flywheel switched off) the sound fades out by itself.

use core::ffi::c_void;
use std::{
    sync::{
        Mutex, OnceLock, PoisonError,
        atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

use flywheel_audio::{EngineSoundSpec, EngineState, EngineVoice, PipeEngine, Softened};
use flywheel_drivetrain::{EngineLayout, InlineLayout};

use crate::session::Voice;

const SAMPLE_RATE: u32 = 44_100;
/// Samples per buffer (23 ms) and the number of buffers queued: a little under 100 ms of delay.
const BUFFER_SAMPLES: usize = 1024;
const BUFFERS: usize = 4;
/// Nothing above this frequency is played: the top of the sound is harsh. Chosen by ear.
const CUTOFF_HZ: f64 = 3000.0;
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

/// The state the game thread hands to the sound thread, as atomics so that neither waits.
struct Shared {
    start: Instant,
    /// Milliseconds since `start` of the last update.
    stamp: AtomicU64,
    rpm: AtomicU32,
    load: AtomicU32,
    running: AtomicBool,
    limiter: AtomicBool,
    cylinders: AtomicU32,
    /// How the cylinders are arranged. Behind a lock, which is only ever held to copy it.
    layout: Mutex<&'static dyn EngineLayout>,
    idle_rpm: AtomicU32,
    redline_rpm: AtomicU32,
    /// The device is open and the thread is playing.
    playing: AtomicBool,
}

static SHARED: OnceLock<Shared> = OnceLock::new();
static STARTED: Mutex<bool> = Mutex::new(false);

fn shared() -> &'static Shared {
    SHARED.get_or_init(|| Shared {
        start: Instant::now(),
        stamp: AtomicU64::new(0),
        rpm: AtomicU32::new(0),
        load: AtomicU32::new(0),
        running: AtomicBool::new(false),
        limiter: AtomicBool::new(false),
        cylinders: AtomicU32::new(4),
        layout: Mutex::new(&InlineLayout),
        idle_rpm: AtomicU32::new(850.0f32.to_bits()),
        redline_rpm: AtomicU32::new(6500.0f32.to_bits()),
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
pub fn update(voice: &Voice) {
    ensure_started();
    let shared = shared();
    shared
        .rpm
        .store((voice.rpm as f32).to_bits(), Ordering::Relaxed);
    shared
        .load
        .store((voice.load as f32).to_bits(), Ordering::Relaxed);
    shared.running.store(voice.running, Ordering::Relaxed);
    shared.limiter.store(voice.limiter, Ordering::Relaxed);
    shared.cylinders.store(voice.cylinders, Ordering::Relaxed);
    *shared.layout.lock().unwrap_or_else(PoisonError::into_inner) = voice.layout;
    shared
        .idle_rpm
        .store((voice.idle_rpm as f32).to_bits(), Ordering::Relaxed);
    shared
        .redline_rpm
        .store((voice.redline_rpm as f32).to_bits(), Ordering::Relaxed);
    shared
        .stamp
        .store(shared.start.elapsed().as_millis() as u64, Ordering::Release);
}

/// A number that differs from one layout's name to another's, for telling when it changes.
fn hash_of(name: &str) -> u32 {
    name.bytes().fold(0x811c_9dc5, |hash, byte| {
        (hash ^ u32::from(byte)).wrapping_mul(0x0100_0193)
    })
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
        channels: 1,
        samples_per_second: SAMPLE_RATE,
        bytes_per_second: SAMPLE_RATE * 2,
        block_align: 2,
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
    let mut buffers: Vec<Vec<i16>> = (0..BUFFERS).map(|_| vec![0; BUFFER_SAMPLES]).collect();
    let mut headers: Vec<Box<WaveHeader>> = buffers
        .iter_mut()
        .map(|buffer| {
            Box::new(WaveHeader {
                data: buffer.as_mut_ptr().cast(),
                length: (BUFFER_SAMPLES * 2) as u32,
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

    let mut synth: Option<(Softened<PipeEngine>, u32)> = None;
    let mut float_buffer = vec![0.0f32; BUFFER_SAMPLES];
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

            let state = read_state(shared);
            // The engine is rebuilt if the vehicle's engine changed.
            let wanted = (
                shared.cylinders.load(Ordering::Relaxed),
                f32::from_bits(shared.idle_rpm.load(Ordering::Relaxed)),
                f32::from_bits(shared.redline_rpm.load(Ordering::Relaxed)),
            );
            let layout = *shared.layout.lock().unwrap_or_else(PoisonError::into_inner);
            let key = wanted.0
                ^ wanted.1.to_bits()
                ^ wanted.2.to_bits().rotate_left(7)
                ^ hash_of(layout.id());
            if synth.as_ref().is_none_or(|(_, built)| *built != key) {
                synth = PipeEngine::new(
                    f64::from(SAMPLE_RATE),
                    EngineSoundSpec {
                        cylinders: wanted.0.clamp(1, 12),
                        idle_rpm: f64::from(wanted.1),
                        redline_rpm: f64::from(wanted.2),
                    },
                    layout,
                )
                .ok()
                .map(|engine| {
                    let rate = f64::from(SAMPLE_RATE);
                    (Softened::new(engine, rate, CUTOFF_HZ), key)
                });
            }
            match &mut synth {
                Some((engine, _)) => engine.render(&state, &mut float_buffer),
                None => float_buffer.fill(0.0),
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

fn read_state(shared: &Shared) -> EngineState {
    let age = shared
        .start
        .elapsed()
        .saturating_sub(Duration::from_millis(shared.stamp.load(Ordering::Acquire)));
    let fresh = age < STALE_AFTER;
    EngineState {
        rpm: f64::from(f32::from_bits(shared.rpm.load(Ordering::Relaxed))),
        load: f64::from(f32::from_bits(shared.load.load(Ordering::Relaxed))),
        running: shared.running.load(Ordering::Relaxed),
        limiter: shared.limiter.load(Ordering::Relaxed),
        level: if fresh { 1.0 } else { 0.0 },
    }
}
