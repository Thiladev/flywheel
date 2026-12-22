//! The stock handling of every vehicle, read from the game's own data files (`data/vehicles.ide`
//! and `data/handling.cfg`) instead of from the running game.
//!
//! It is for tools: the numbers are what the game would hold in memory, but the conversion from
//! the file's units is worked out here, and the one that depends on the game's drag
//! calculation (the top speed) is a fit, good to about 1 %. Nothing in the plugin depends on it.

use flywheel_drivetrain::VehicleClass;

use crate::derive::UNITS_TO_MS;
use crate::stock::VehicleInfo;

/// The file's engine acceleration to the game's units: first gear's pull is
/// `1000 * accel * (1 + boost) * wheels` m/s² in those.
const ACCELERATION_UNITS: f64 = 0.00008;
/// The game limits a vehicle's top speed to what its engine can push against its drag: the speed
/// in km/h is at most `sqrt(K * acceleration / drag)`. A fit to the three vehicles whose real
/// numbers were logged.
const TOP_SPEED_FIT: f64 = 2460.0;

/// One vehicle model of the stock game.
#[derive(Clone, Debug, PartialEq)]
pub struct StockVehicle {
    /// The model id (400 to 611).
    pub model: i16,
    /// The model's name in `vehicles.ide`, e.g. `sabre`.
    pub name: String,
    /// The handling entry it uses, e.g. `SABRE`.
    pub handling: String,
    pub class: VehicleClass,
    pub info: VehicleInfo,
}

/// A line's fields: commas and any whitespace both separate them.
fn fields(line: &str) -> Vec<&str> {
    line.split(|c: char| c == ',' || c.is_whitespace())
        .filter(|f| !f.is_empty())
        .collect()
}

/// Every car, monster truck, quad and motorbike of `vehicles.ide`, with the handling of
/// `handling.cfg`. Vehicles without a handling line are left out.
#[must_use]
pub fn parse(vehicles_ide: &str, handling_cfg: &str) -> Vec<StockVehicle> {
    let handling: std::collections::HashMap<&str, Vec<&str>> = handling_cfg
        .lines()
        .filter(|l| l.chars().next().is_some_and(|c| c.is_ascii_alphabetic()))
        .map(fields)
        .filter(|f| f.len() >= 33)
        .map(|f| (f[0], f))
        .collect();
    let mut vehicles = Vec::new();
    for line in vehicles_ide.lines() {
        let line = line.split('#').next().unwrap_or("");
        let f = fields(line);
        if f.len() < 5 {
            continue;
        }
        let Ok(model) = f[0].parse::<i16>() else {
            continue;
        };
        let class = match f[3] {
            "car" | "mtruck" | "quad" => VehicleClass::Car,
            "bike" => VehicleClass::Bike,
            _ => continue,
        };
        let Some(row) = handling.get(f[4]) else {
            continue;
        };
        if let Some(info) = info_from(model, row) {
            vehicles.push(StockVehicle {
                model,
                name: f[1].to_owned(),
                handling: f[4].to_owned(),
                class,
                info,
            });
        }
    }
    vehicles
}

/// A handling row as the game holds it.
fn info_from(model: i16, row: &[&str]) -> Option<VehicleInfo> {
    let number = |i: usize| row.get(i)?.parse::<f64>().ok();
    let mass = number(1)?;
    let drag = number(3)?;
    let gear_count = row.get(11)?.parse::<u8>().ok()?;
    let max_kmh = number(12)?;
    let accel = number(13)?;
    let inertia = number(14)?;
    let flags = u32::from_str_radix(row.get(32)?, 16).ok()?;
    if !(1..=5).contains(&gear_count) || drag <= 0.0 || accel <= 0.0 {
        return None;
    }
    // The game's own top speed and the table it makes up from it.
    let top_kmh = max_kmh.min((TOP_SPEED_FIT * accel / drag).sqrt());
    let max_velocity = top_kmh / 3.6 / UNITS_TO_MS;
    let half = 0.5 * max_velocity / f64::from(gear_count);
    let mut gears = [[0.0_f32; 3]; 6];
    for (g, gear) in gears
        .iter_mut()
        .enumerate()
        .take(usize::from(gear_count) + 1)
        .skip(1)
    {
        gear[0] = (g as f64 * (max_velocity - half) / f64::from(gear_count) + half) as f32;
    }
    Some(VehicleInfo {
        model,
        mass: mass as f32,
        drag_mult: drag as f32,
        velocity_frequency: 1.0,
        brake_deceleration: 0.0,
        handling_flags: flags,
        gear_count,
        drive_type: row.get(15)?.bytes().next()?,
        engine_type: row.get(16)?.bytes().next()?,
        engine_acceleration: (accel * ACCELERATION_UNITS) as f32,
        engine_inertia: inertia as f32,
        max_velocity: max_velocity as f32,
        gears,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derive::fixtures::*;

    const IDE: &str = "cars\n\
        575,\tbroadway\tbroadway,\tcar,\t\tBROADWAY,\tBROADWAY,\tnull,\tnormal,\t10,\t0,\t0,\t-1, 0.7, 0.7,\t0\n\
        586,\twayfarer\twayfarer,\tbike,\tWAYFARER,\tWAYFARE,\twayfarer,motorbike,\t6,\t0,\t0,\t23, 0.654, 0.654,\t-1\n\
        593,\tdodo\t\tdodo,\tplane,\tDODO,\tDODO,\tvan,\tignore,\t10,\t0,\t0,\t-1, 0.56, 0.56,\t-1\n\
        999,\tghost\tghost,\tcar,\tGHOST,\tGHOST,\tnull,\tnormal,\t10,\t0,\t0,\t-1, 0.7, 0.7,\t0\n\
        end\n";

    const CFG: &str = ";comment\n\
        BROADWAY     1700.0    4166.4   2.0    0.0 0.1  0.1  70  0.65 0.75 0.46 \t4 160.0 20.0 10.0 R P \t6.0   0.55 0 25.0  \t0.8  0.07  0.0   0.30 -0.14 0.5  0.25\t\t0.3  0.52 19000 \t220000\t\t2012100\t\t1  1\t0\n\
        WAYFARER      800.0     600.0   4.0    0.0 0.1   0.0  103 1.4 0.85 0.48 \t4 190.0 40.0 5.0  R P \t10.0  0.55 0 35.0  \t0.65 0.20  0.0   0.09 -0.11 0.5  0.0\t\t0.0  0.15 10000 \t1002000\t\t0\t\t1  1\t4\n\
        DODO\t     5000.0   27083.3   12.0   0.0 0.3  0.0  75  0.65 0.9  0.5  \t1 200.0 16.0 5.0  4 P \t1.5   0.45 0 45.0  \t1.5  0.15  0.0   0.50 -0.05 0.2  0.0\t\t0.0  0.5 1000 \t0\t\t0\t\t1  1\t0\n";

    #[test]
    fn it_reads_cars_and_bikes_and_leaves_the_rest() {
        let all = parse(IDE, CFG);
        let names: Vec<_> = all.iter().map(|v| v.name.as_str()).collect();
        assert_eq!(names, ["broadway", "wayfarer"]);
        assert_eq!(all[0].model, 575);
        assert_eq!(all[0].handling, "BROADWAY");
        assert_eq!(all[0].class, VehicleClass::Car);
        assert_eq!(all[1].class, VehicleClass::Bike);
    }

    #[test]
    fn the_numbers_match_what_the_game_held_for_the_logged_vehicle() {
        let all = parse(IDE, CFG);
        let read = all[0].info;
        let logged = broadway();
        assert_eq!(read.mass, logged.mass);
        assert_eq!(read.gear_count, logged.gear_count);
        assert_eq!(read.drive_type, logged.drive_type);
        assert_eq!(read.engine_type, logged.engine_type);
        // The flags are a hex field of the file (the fixture leaves them out).
        assert_eq!(read.handling_flags, 0x0201_2100);
        let close = |a: f32, b: f32| (a / b - 1.0).abs() < 0.02;
        assert!(close(read.engine_acceleration, logged.engine_acceleration));
        assert!(close(read.max_velocity, logged.max_velocity));
        for g in 1..=4 {
            assert!(close(read.gears[g][0], logged.gears[g][0]), "gear {g}");
        }
    }
}
