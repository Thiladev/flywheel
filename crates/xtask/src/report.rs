//! `cargo xtask report`: how vehicles with an entry drive against how they would with the stock
//! handling alone. The stock numbers are read from the game's data files, so they are close (about
//! 1 %) but not the game's own.

use std::{env, fs, path::PathBuf};

use flywheel_drivetrain::{GearboxType, Tuning, VehicleParams, full_throttle_run, resolve};
use flywheel_sa::{derive::spec_for, stock_data, vehicles::Vehicles};

use crate::Result;

/// Seconds of full throttle: long enough for a bus to settle.
const RUN_SECONDS: f64 = 90.0;
/// A vehicle whose 0 to 100 differs from the stock-derived one by more than this factor is
/// flagged: the engine and the stock car are very far apart.
const FLAG_FACTOR: f64 = 1.6;

pub fn run(args: &[String]) -> Result<()> {
    let dir = PathBuf::from(
        env::var("GTASA_DIR")
            .map_err(|_| "GTASA_DIR is not set: copy .env.example to .env and set it")?,
    );
    let ide = fs::read_to_string(dir.join("data/vehicles.ide"))?;
    let cfg = fs::read_to_string(dir.join("data/handling.cfg"))?;
    let stock = stock_data::parse(&ide, &cfg);
    let vehicles = Vehicles::load(Some(&dir.join("flywheel")));
    for warning in &vehicles.warnings {
        println!("warning: {warning}");
    }

    let all = args.iter().any(|a| a == "all");
    let wanted: Vec<String> = args.iter().map(|a| a.to_lowercase()).collect();
    let with_entry = stock
        .iter()
        .filter(|v| u32::try_from(v.model).is_ok_and(|m| vehicles.catalog().vehicle(m).is_some()))
        .count();
    println!(
        "{} of {} stock cars and bikes have an entry ({} entries in all)\n",
        with_entry,
        stock.len(),
        vehicles.count()
    );
    println!(
        "{:>4} {:<12} {:<28} {:>7} {:>7}   {:>9} {:>9}   {:>8} {:>8}",
        "id", "name", "engine", "Nm", "stock", "0-100 s", "(stock)", "top km/h", "stock cap"
    );
    for v in &stock {
        let chosen = if all {
            true
        } else if wanted.is_empty() {
            vehicles.tuning_for(v.model).is_some()
        } else {
            wanted.contains(&v.name.to_lowercase()) || wanted.contains(&v.handling.to_lowercase())
        };
        if !chosen {
            continue;
        }
        let spec = match spec_for(&v.info, v.class) {
            Ok(spec) => spec,
            Err(error) => {
                println!("{:>4} {:<12} cannot be derived: {error}", v.model, v.name);
                continue;
            }
        };
        let derived = resolve(&spec, &Tuning::default());
        let tuning = vehicles.tuning_for(v.model);
        let tuned = match &tuning {
            Some(tuning) => resolve(&spec, tuning),
            None => derived.clone(),
        };
        let (Ok(derived), Ok(tuned)) = (derived, tuned) else {
            println!("{:>4} {:<12} does not resolve", v.model, v.name);
            continue;
        };
        let trial = |params: &VehicleParams| {
            full_throttle_run(params, GearboxType::HYDRAULIC_AUTOMATIC, RUN_SECONDS)
        };
        let (Ok(d), Ok(t)) = (trial(&derived), trial(&tuned)) else {
            println!("{:>4} {:<12} cannot be run", v.model, v.name);
            continue;
        };
        if env::var("TRACE").is_ok() {
            for (name, trial) in [("derived", &d), ("authored", &t)] {
                println!("  {name}:");
                for (time, speed, gear, rpm, boost) in trial.trace.iter().step_by(3) {
                    println!(
                        "    {time:5.0} s {:6.1} km/h  {gear:?}  {rpm:5.0} rpm  boost {boost:.2}",
                        speed * 3.6
                    );
                }
            }
        }
        let time = |x: Option<f64>| x.map_or("  never".to_owned(), |s| format!("{s:7.1}"));
        let flag = match (d.zero_to_100, t.zero_to_100) {
            (Some(a), Some(b)) if b > FLAG_FACTOR * a || a > FLAG_FACTOR * b => {
                "  <-- far from stock"
            }
            (Some(_), None) => "  <-- never reaches 100",
            _ => "",
        };
        println!(
            "{:>4} {:<12} {:<28} {:>7.0} {:>7.0}   {:>9} {:>9}   {:>8.0} {:>8.0}{flag}",
            v.model,
            v.name,
            tuned.engine.name,
            tuned.engine.peak_torque(),
            derived.engine.peak_torque(),
            time(t.zero_to_100),
            time(d.zero_to_100),
            t.top_speed * 3.6,
            spec.gear_top_speeds.last().copied().unwrap_or(0.0) * 3.6,
        );
    }
    Ok(())
}
