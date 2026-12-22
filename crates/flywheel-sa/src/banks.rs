//! The game's own sound banks, read from its `audio` folder (phase 7).
//!
//! A bank is a short list of recordings. The files, all little-endian:
//!
//! - `CONFIG/PakFiles.dat`: 52-byte records, the first 12 bytes the name of a pak file in `sfx/`.
//! - `CONFIG/BankLkup.dat`: 12-byte records, one per bank id: the pak (a byte and three of
//!   padding), where the bank starts in it and how long it is, both in bytes.
//! - A bank: an `i16` sound count (`-1` for a bank of one sound), two bytes of padding, 400
//!   12-byte sound records (where its samples start in the bank's data, in bytes; the sample the
//!   loop comes back to, or `0xFFFF_FFFF` for none; the sample rate; a headroom), then the data:
//!   16-bit mono PCM, each sound running to the start of the next.
//!
//! Nothing here is the game's data itself: it only knows how to read the player's own copy.

use std::fs;
use std::path::{Path, PathBuf};

const PAK_RECORD: usize = 52;
const PAK_NAME: usize = 12;
const LOOKUP_RECORD: usize = 12;
const SOUND_RECORD: usize = 12;
const SOUND_SLOTS: usize = 400;
const HEADER: usize = 4 + SOUND_SLOTS * SOUND_RECORD;
const NO_LOOP: u32 = 0xFFFF_FFFF;

/// One recording.
#[derive(Clone, Debug, PartialEq)]
pub struct Sound {
    pub samples: Vec<i16>,
    pub sample_rate: u32,
    /// The sample that playing comes back to at the end, if the sound loops.
    pub loop_start: Option<usize>,
}

impl Sound {
    /// How long it lasts, s.
    #[must_use]
    pub fn seconds(&self) -> f64 {
        self.samples.len() as f64 / f64::from(self.sample_rate.max(1))
    }
}

/// The recordings of one bank, by their number in it.
#[derive(Clone, Debug, PartialEq)]
pub struct Bank {
    pub sounds: Vec<Sound>,
}

/// Why a bank could not be read.
#[derive(Debug)]
pub struct BankError(pub String);

impl std::fmt::Display for BankError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for BankError {}

fn err<T>(text: impl Into<String>) -> Result<T, BankError> {
    Err(BankError(text.into()))
}

fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

fn u16_at(bytes: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(bytes.get(at..at + 2)?.try_into().ok()?))
}

/// Reads one bank from its bytes.
///
/// # Errors
/// When the bytes are not a bank: too short, or sounds that run outside the data.
pub fn parse_bank(raw: &[u8]) -> Result<Bank, BankError> {
    let Some(count) = u16_at(raw, 0).map(|n| n as i16) else {
        return err("a bank needs a header");
    };
    if raw.len() < HEADER {
        return err("a bank is shorter than its header");
    }
    let count = if count == -1 {
        1
    } else if (1..=SOUND_SLOTS as i16).contains(&count) {
        count as usize
    } else {
        return err(format!("a bank of {count} sounds"));
    };
    let data = &raw[HEADER..];
    let record = |n: usize| -> Option<(usize, u32, u32)> {
        let at = 4 + n * SOUND_RECORD;
        Some((
            u32_at(raw, at)? as usize,
            u32_at(raw, at + 4)?,
            u32::from(u16_at(raw, at + 8)?),
        ))
    };
    let mut sounds = Vec::with_capacity(count);
    for n in 0..count {
        let Some((start, loop_start, sample_rate)) = record(n) else {
            return err("a sound record is cut short");
        };
        let end = if n + 1 < count {
            match record(n + 1) {
                Some((next, _, _)) => next,
                None => return err("a sound record is cut short"),
            }
        } else {
            data.len()
        };
        if start > end || end > data.len() {
            return err(format!(
                "sound {n} runs from {start} to {end} of {}",
                data.len()
            ));
        }
        let samples: Vec<i16> = data[start..end]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| i16::from_le_bytes(*pair))
            .collect();
        sounds.push(Sound {
            loop_start: (loop_start != NO_LOOP && (loop_start as usize) < samples.len())
                .then_some(loop_start as usize),
            samples,
            sample_rate,
        });
    }
    Ok(Bank { sounds })
}

/// Where a bank is: in which pak file, and from which byte for how many.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Lookup {
    pak: usize,
    offset: u64,
    bytes: usize,
}

/// The game's audio folder, ready to hand out banks.
#[derive(Clone, Debug)]
pub struct BankFiles {
    folder: PathBuf,
    paks: Vec<String>,
    lookups: Vec<Lookup>,
}

impl BankFiles {
    /// Reads the lookup tables of the `audio` folder (the one with `CONFIG` and `sfx` in it).
    ///
    /// # Errors
    /// When a table is missing or does not make sense.
    pub fn open(audio: &Path) -> Result<Self, BankError> {
        let read = |name: &str| {
            let path = audio.join("CONFIG").join(name);
            fs::read(&path).map_err(|e| BankError(format!("{}: {e}", path.display())))
        };
        Self::from_tables(audio, &read("PakFiles.dat")?, &read("BankLkup.dat")?)
    }

    fn from_tables(audio: &Path, paks: &[u8], lookups: &[u8]) -> Result<Self, BankError> {
        let paks: Vec<String> = paks
            .as_chunks::<PAK_RECORD>()
            .0
            .iter()
            .map(|record| {
                let name = &record[..PAK_NAME];
                let end = name.iter().position(|&b| b == 0).unwrap_or(PAK_NAME);
                String::from_utf8_lossy(&name[..end]).into_owned()
            })
            .collect();
        let lookups: Vec<Lookup> = lookups
            .as_chunks::<LOOKUP_RECORD>()
            .0
            .iter()
            .map(|record| Lookup {
                pak: usize::from(record[0]),
                offset: u64::from(u32_at(record, 4).unwrap_or(0)),
                bytes: u32_at(record, 8).unwrap_or(0) as usize,
            })
            .collect();
        if paks.is_empty() || lookups.is_empty() {
            return err("the pak and bank tables are empty");
        }
        if let Some(bad) = lookups.iter().find(|l| l.pak >= paks.len()) {
            return err(format!("a bank in pak {} of {}", bad.pak, paks.len()));
        }
        Ok(Self {
            folder: audio.to_path_buf(),
            paks,
            lookups,
        })
    }

    /// How many banks the game has.
    #[must_use]
    pub fn count(&self) -> usize {
        self.lookups.len()
    }

    /// Reads bank number `id` from its pak file.
    ///
    /// # Errors
    /// When there is no such bank, or its file cannot be read or is not a bank.
    pub fn load(&self, id: usize) -> Result<Bank, BankError> {
        use std::io::{Read, Seek, SeekFrom};
        let Some(lookup) = self.lookups.get(id) else {
            return err(format!("no bank {id} of {}", self.lookups.len()));
        };
        let path = self.folder.join("sfx").join(&self.paks[lookup.pak]);
        let mut raw = vec![0; lookup.bytes];
        let mut file =
            fs::File::open(&path).map_err(|e| BankError(format!("{}: {e}", path.display())))?;
        file.seek(SeekFrom::Start(lookup.offset))
            .and_then(|_| file.read_exact(&mut raw))
            .map_err(|e| BankError(format!("{}: {e}", path.display())))?;
        parse_bank(&raw).map_err(|e| BankError(format!("bank {id}: {e}")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bank of the given sounds: (samples, loop start in samples or none, sample rate).
    fn bank_bytes(sounds: &[(&[i16], Option<u32>, u16)]) -> Vec<u8> {
        let mut raw = vec![0u8; HEADER];
        raw[..2].copy_from_slice(&(sounds.len() as i16).to_le_bytes());
        let mut data = Vec::new();
        for (n, (samples, loop_start, rate)) in sounds.iter().enumerate() {
            let at = 4 + n * SOUND_RECORD;
            raw[at..at + 4].copy_from_slice(&(data.len() as u32).to_le_bytes());
            raw[at + 4..at + 8].copy_from_slice(&loop_start.unwrap_or(NO_LOOP).to_le_bytes());
            raw[at + 8..at + 10].copy_from_slice(&rate.to_le_bytes());
            for sample in *samples {
                data.extend_from_slice(&sample.to_le_bytes());
            }
        }
        raw.extend(data);
        raw
    }

    #[test]
    fn a_bank_gives_each_sound_up_to_the_start_of_the_next() {
        let raw = bank_bytes(&[
            (&[1, 2, 3, 4], Some(2), 18_000),
            (&[5, -6], None, 11_025),
            (&[7], Some(0), 22_050),
        ]);
        let bank = parse_bank(&raw).unwrap();
        assert_eq!(bank.sounds.len(), 3);
        assert_eq!(bank.sounds[0].samples, [1, 2, 3, 4]);
        assert_eq!(bank.sounds[0].loop_start, Some(2));
        assert_eq!(bank.sounds[0].sample_rate, 18_000);
        assert_eq!(bank.sounds[1].samples, [5, -6]);
        assert_eq!(bank.sounds[1].loop_start, None);
        assert_eq!(bank.sounds[2].samples, [7]);
        assert_eq!(bank.sounds[2].loop_start, Some(0));
        assert!((bank.sounds[0].seconds() - 4.0 / 18_000.0).abs() < 1e-12);
    }

    #[test]
    fn a_bank_of_one_sound_has_a_count_of_minus_one() {
        let mut raw = bank_bytes(&[(&[9, 8, 7], None, 8_000)]);
        raw[..2].copy_from_slice(&(-1i16).to_le_bytes());
        let bank = parse_bank(&raw).unwrap();
        assert_eq!(bank.sounds.len(), 1);
        assert_eq!(bank.sounds[0].samples, [9, 8, 7]);
    }

    #[test]
    fn a_bank_that_is_not_one_is_refused() {
        assert!(parse_bank(&[]).is_err());
        assert!(parse_bank(&[1, 0, 0, 0]).is_err());
        let mut raw = bank_bytes(&[(&[1, 2], None, 8_000)]);
        raw[..2].copy_from_slice(&1000i16.to_le_bytes());
        assert!(parse_bank(&raw).is_err());
        // A sound that starts past the end of the data.
        let mut raw = bank_bytes(&[(&[1, 2], None, 8_000)]);
        raw[4..8].copy_from_slice(&100u32.to_le_bytes());
        assert!(parse_bank(&raw).is_err());
    }

    #[test]
    fn the_tables_say_which_pak_file_holds_a_bank_and_where() {
        let mut paks = vec![0u8; 2 * PAK_RECORD];
        paks[..4].copy_from_slice(b"FEET");
        paks[PAK_RECORD..PAK_RECORD + 5].copy_from_slice(b"GENRL");
        let mut lookups = vec![0u8; 2 * LOOKUP_RECORD];
        lookups[LOOKUP_RECORD] = 1;
        lookups[LOOKUP_RECORD + 4..LOOKUP_RECORD + 8].copy_from_slice(&7u32.to_le_bytes());
        lookups[LOOKUP_RECORD + 8..LOOKUP_RECORD + 12].copy_from_slice(&99u32.to_le_bytes());
        let files = BankFiles::from_tables(Path::new("audio"), &paks, &lookups).unwrap();
        assert_eq!(files.count(), 2);
        assert_eq!(files.paks, ["FEET", "GENRL"]);
        assert_eq!(
            files.lookups[1],
            Lookup {
                pak: 1,
                offset: 7,
                bytes: 99
            }
        );
        // A bank in a pak that is not listed.
        lookups[0] = 5;
        assert!(BankFiles::from_tables(Path::new("audio"), &paks, &lookups).is_err());
        assert!(BankFiles::from_tables(Path::new("audio"), &[], &lookups).is_err());
    }

    #[test]
    fn a_bank_is_read_from_its_place_in_a_pak_file() {
        let folder = std::env::temp_dir().join(format!("flywheel-banks-{}", std::process::id()));
        fs::create_dir_all(folder.join("sfx")).unwrap();
        let bank = bank_bytes(&[(&[10, 20, 30], Some(1), 18_000)]);
        let mut pak = vec![0xAA; 5];
        pak.extend(&bank);
        pak.extend([0xBB; 7]);
        fs::write(folder.join("sfx").join("GENRL"), &pak).unwrap();
        let mut paks = vec![0u8; PAK_RECORD];
        paks[..5].copy_from_slice(b"GENRL");
        let mut lookups = vec![0u8; LOOKUP_RECORD];
        lookups[4..8].copy_from_slice(&5u32.to_le_bytes());
        lookups[8..12].copy_from_slice(&(bank.len() as u32).to_le_bytes());
        let files = BankFiles::from_tables(&folder, &paks, &lookups).unwrap();
        let loaded = files.load(0).unwrap();
        assert_eq!(loaded.sounds[0].samples, [10, 20, 30]);
        assert_eq!(loaded.sounds[0].loop_start, Some(1));
        assert!(files.load(1).is_err());
        let _ = fs::remove_dir_all(&folder);
    }
}
