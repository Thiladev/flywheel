//! Writes the recordings of the game's sound banks to WAV files, to listen to or to look at.
//!
//! `cargo run -p flywheel-sa --example banks -- <game folder> <out folder> <bank id>...`
//!
//! With no bank ids it only counts the banks. The ids are the game's `eSoundBank` numbers (the
//! GENRL player engine banks are the `*_P` ones: 8 is 90S, 38 is COBRA, 84 is MACKTRUCK).

use std::{env, fs, path::PathBuf};

use flywheel_sa::banks::{BankFiles, Sound};

fn wav(sound: &Sound) -> Vec<u8> {
    let data: Vec<u8> = sound.samples.iter().flat_map(|s| s.to_le_bytes()).collect();
    let mut out = Vec::new();
    out.extend(b"RIFF");
    out.extend((36 + data.len() as u32).to_le_bytes());
    out.extend(b"WAVEfmt ");
    out.extend(16u32.to_le_bytes());
    out.extend(1u16.to_le_bytes()); // PCM
    out.extend(1u16.to_le_bytes()); // mono
    out.extend(sound.sample_rate.to_le_bytes());
    out.extend((sound.sample_rate * 2).to_le_bytes());
    out.extend(2u16.to_le_bytes());
    out.extend(16u16.to_le_bytes());
    out.extend(b"data");
    out.extend((data.len() as u32).to_le_bytes());
    out.extend(data);
    out
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    let [game, out, ids @ ..] = args.as_slice() else {
        eprintln!("usage: banks <game folder> <out folder> [bank id...]");
        return;
    };
    let files = BankFiles::open(&PathBuf::from(game).join("audio")).expect("the audio folder");
    println!("{} banks", files.count());
    fs::create_dir_all(out).expect("the output folder");
    for id in ids {
        let id: usize = id.parse().expect("a bank id is a number");
        match files.load(id) {
            Ok(bank) => {
                for (n, sound) in bank.sounds.iter().enumerate() {
                    println!(
                        "bank {id} sound {n}: {:.2} s at {} Hz, loop {:?}",
                        sound.seconds(),
                        sound.sample_rate,
                        sound.loop_start
                    );
                    fs::write(
                        PathBuf::from(out).join(format!("bank{id}_{n}.wav")),
                        wav(sound),
                    )
                    .expect("a wav file");
                }
            }
            Err(error) => eprintln!("bank {id}: {error}"),
        }
    }
}
