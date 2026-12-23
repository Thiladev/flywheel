//! Engines and vehicles read from TOML files.
//!
//! A catalogue holds three kinds of entries, all optional in every way, and puts them together
//! into a [`Tuning`] for a vehicle:
//!
//! ```toml
//! [[engine]]                       # an engine, shared by any number of vehicles
//! id = "rocketeer-455"
//! name = "Rocketeer 455 V8"
//! cylinders = 8
//! layout = "v"                     # "inline", "v" (cross-plane), "flat-plane-v", "flat" or "rotary"
//! redline_rpm = 5200
//! idle_rpm = 750
//! sound = "cutlass" # the recordings the plugin plays for it (a name the game's plugin knows)
//! inertia = 0.28                   # kg·m²
//! torque_curve = [[1000, 420], [3200, 640], [5200, 470]]     # rpm, N·m
//! [engine.turbo]                   # optional: the curve above is then the torque at full boost
//! unboosted_curve = [[1000, 300], [3200, 380], [5200, 330]]  # rpm, N·m with no boost
//! boost_rpm = [2200, 3600]         # boost starts to build here and is full here
//! spool_time = 0.8                 # s, time constant of boost building (at full-boost rpm)
//! release_time = 0.5               # s, falling with the throttle still open
//! vent_time = 0.12                 # s, falling with the throttle closed (default: release / 4)
//! boost_load = [0.1, 0.5]          # engine load where boost starts and is full (default as shown)
//!
//! [[archetype]]                    # what a kind of vehicle starts from
//! id = "muscle"
//! engine = "rocketeer-455"
//! wheel_radius = 0.34              # m
//! mass = 265                       # kg the simulation moves; a bike with its rider, say
//! top_speed = 230                  # km/h full throttle settles at (default: the game's stock top speed)
//! [archetype.gearbox]
//! final_drive = 3.42
//!
//! [[vehicle]]                      # one vehicle model, by the game's id for it
//! model = 475
//! name = "sabre"                   # for logs
//! inspired_by = "a late 60s GM muscle car"       # a note, nothing more
//! archetype = "muscle"
//! engine = "rocketeer-455"
//! [vehicle.gearbox]
//! forward = [2.5, 1.6, 1.0]        # ratios in the box, not counting the final drive
//! reverse = 2.2
//! ```
//!
//! The layers go archetype, then the vehicle's engine, then the vehicle's own gearbox and wheels:
//! whatever a later layer sets wins, field by field. Several files can be added; an entry with an
//! id (or a model) that is already there replaces it, so a user's file overrides the built-in
//! ones. A bad entry (a typo in a key, a number of the wrong kind) is skipped with a warning and
//! the rest of the file still loads.

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use serde::Deserialize;

use crate::layout::{
    EngineLayout, FlatLayout, FlatPlaneVLayout, InlineLayout, RotaryLayout, VLayout,
};
use crate::power::DEFAULT_BOOST_LOAD;
use crate::vehicle::{EngineTuning, GearboxTuning, Tuning, TurboDef};

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
enum LayoutEntry {
    Inline,
    V,
    #[serde(rename = "flat-plane-v")]
    FlatPlaneV,
    Flat,
    Rotary,
}

impl From<LayoutEntry> for &'static dyn EngineLayout {
    fn from(layout: LayoutEntry) -> Self {
        match layout {
            LayoutEntry::Inline => &InlineLayout,
            LayoutEntry::V => &VLayout,
            LayoutEntry::FlatPlaneV => &FlatPlaneVLayout,
            LayoutEntry::Flat => &FlatLayout,
            LayoutEntry::Rotary => &RotaryLayout,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct TurboEntry {
    unboosted_curve: Vec<(f64, f64)>,
    boost_rpm: (f64, f64),
    spool_time: f64,
    release_time: f64,
    /// Defaults to a quarter of the release time.
    vent_time: Option<f64>,
    /// The engine loads where boost starts and where it is full; defaults to [0.1, 0.5].
    boost_load: Option<(f64, f64)>,
}

impl TurboEntry {
    fn def(&self) -> TurboDef {
        TurboDef {
            unboosted_curve: self.unboosted_curve.clone(),
            boost_rpm: self.boost_rpm,
            spool_time: self.spool_time,
            release_time: self.release_time,
            vent_time: self.vent_time.unwrap_or(0.25 * self.release_time),
            boost_load: self.boost_load.unwrap_or(DEFAULT_BOOST_LOAD),
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct EngineEntry {
    id: String,
    name: Option<String>,
    cylinders: Option<u32>,
    layout: Option<LayoutEntry>,
    redline_rpm: Option<f64>,
    idle_rpm: Option<f64>,
    sound: Option<String>,
    litres: Option<f64>,
    voice: Option<String>,
    inertia: Option<f64>,
    torque_curve: Option<Vec<(f64, f64)>>,
    turbo: Option<TurboEntry>,
}

impl EngineEntry {
    fn tuning(&self) -> EngineTuning {
        EngineTuning {
            name: self.name.clone(),
            cylinders: self.cylinders,
            layout: self.layout.map(Into::into),
            redline_rpm: self.redline_rpm,
            idle_rpm: self.idle_rpm,
            sound: self.sound.clone(),
            litres: self.litres,
            voice: self.voice.clone(),
            inertia: self.inertia,
            torque_curve: self.torque_curve.clone(),
            turbo: self.turbo.as_ref().map(TurboEntry::def),
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct GearboxEntry {
    forward: Option<Vec<f64>>,
    reverse: Option<f64>,
    final_drive: Option<f64>,
}

impl GearboxEntry {
    fn tuning(&self) -> GearboxTuning {
        GearboxTuning {
            forward: self.forward.clone(),
            reverse: self.reverse,
            final_drive: self.final_drive,
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct ArchetypeEntry {
    id: String,
    engine: Option<String>,
    wheel_radius: Option<f64>,
    mass: Option<f64>,
    top_speed: Option<f64>,
    #[serde(default)]
    gearbox: GearboxEntry,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct VehicleFileEntry {
    model: u32,
    name: Option<String>,
    inspired_by: Option<String>,
    archetype: Option<String>,
    engine: Option<String>,
    wheel_radius: Option<f64>,
    mass: Option<f64>,
    top_speed: Option<f64>,
    #[serde(default)]
    gearbox: GearboxEntry,
}

/// One vehicle model's entry.
#[derive(Clone, Debug)]
pub struct VehicleEntry {
    pub model: u32,
    pub name: String,
    /// A note on what the vehicle is a parody of; nothing reads it.
    pub inspired_by: Option<String>,
    archetype: Option<String>,
    engine: Option<String>,
    own: Tuning,
}

/// Engines, archetypes and vehicles, put together by [`Catalog::tuning_for`].
#[derive(Clone, Debug, Default)]
pub struct Catalog {
    engines: HashMap<String, EngineTuning>,
    archetypes: HashMap<String, (Option<String>, Tuning)>,
    vehicles: HashMap<u32, VehicleEntry>,
}

impl Catalog {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds the entries of one file's text. Problems go to `warnings`, each saying which `source`
    /// they are in.
    pub fn add_str(&mut self, source: &str, text: &str, warnings: &mut Vec<String>) {
        let table: toml::Table = match text.parse() {
            Ok(table) => table,
            Err(error) => {
                warnings.push(format!("{source}: {}", error.message()));
                return;
            }
        };
        for (key, value) in &table {
            let toml::Value::Array(items) = value else {
                warnings.push(format!(
                    "{source}: `{key}` should be a list of [[{key}]] tables"
                ));
                continue;
            };
            for (n, item) in items.iter().enumerate() {
                let source = &format!("{source}: [[{key}]] #{}", n + 1);
                match key.as_str() {
                    "engine" => self.add_with(source, item, warnings, |c, e: EngineEntry| {
                        let tuning = e.tuning();
                        c.engines.insert(e.id, tuning);
                    }),
                    "archetype" => self.add_with(source, item, warnings, |c, a: ArchetypeEntry| {
                        let tuning = Tuning {
                            engine: EngineTuning::default(),
                            gearbox: a.gearbox.tuning(),
                            wheel_radius: a.wheel_radius,
                            mass: a.mass,
                            top_speed: a.top_speed.map(|kmh| kmh / 3.6),
                        };
                        c.archetypes.insert(a.id, (a.engine, tuning));
                    }),
                    "vehicle" => self.add_with(source, item, warnings, |c, v: VehicleFileEntry| {
                        let entry = VehicleEntry {
                            model: v.model,
                            name: v.name.unwrap_or_else(|| format!("model {}", v.model)),
                            inspired_by: v.inspired_by,
                            archetype: v.archetype,
                            engine: v.engine,
                            own: Tuning {
                                engine: EngineTuning::default(),
                                gearbox: v.gearbox.tuning(),
                                wheel_radius: v.wheel_radius,
                                mass: v.mass,
                                top_speed: v.top_speed.map(|kmh| kmh / 3.6),
                            },
                        };
                        c.vehicles.insert(v.model, entry);
                    }),
                    other => warnings.push(format!(
                        "{source}: unknown section `{other}` (expected engine, archetype or vehicle)"
                    )),
                }
            }
        }
    }

    fn add_with<T: serde::de::DeserializeOwned>(
        &mut self,
        source: &str,
        item: &toml::Value,
        warnings: &mut Vec<String>,
        add: impl FnOnce(&mut Self, T),
    ) {
        match item.clone().try_into::<T>() {
            Ok(entry) => add(self, entry),
            Err(error) => warnings.push(format!("{source}: {}", error.message())),
        }
    }

    /// Adds every `*.toml` file in `dir`, in name order. A folder that is not there adds nothing.
    pub fn add_dir(&mut self, dir: &Path, warnings: &mut Vec<String>) {
        let Ok(read) = fs::read_dir(dir) else {
            return;
        };
        let mut files: Vec<_> = read
            .filter_map(Result::ok)
            .map(|entry| entry.path())
            .filter(|path| path.extension().is_some_and(|ext| ext == "toml"))
            .collect();
        files.sort();
        for path in files {
            let source = path.display().to_string();
            match fs::read_to_string(&path) {
                Ok(text) => self.add_str(&source, &text, warnings),
                Err(error) => warnings.push(format!("{source}: {error}")),
            }
        }
    }

    /// The references that lead nowhere (an engine or archetype no file defines).
    #[must_use]
    pub fn check(&self) -> Vec<String> {
        let mut problems = Vec::new();
        let mut missing_engine = |owner: String, id: &Option<String>| {
            if let Some(id) = id.as_ref().filter(|id| !self.engines.contains_key(*id)) {
                problems.push(format!("{owner}: no engine `{id}`"));
            }
        };
        for (id, (engine, _)) in &self.archetypes {
            missing_engine(format!("archetype `{id}`"), engine);
        }
        for vehicle in self.vehicles.values() {
            missing_engine(
                format!("vehicle {} ({})", vehicle.model, vehicle.name),
                &vehicle.engine,
            );
        }
        for vehicle in self.vehicles.values() {
            if let Some(id) = vehicle
                .archetype
                .as_ref()
                .filter(|id| !self.archetypes.contains_key(*id))
            {
                problems.push(format!(
                    "vehicle {} ({}): no archetype `{id}`",
                    vehicle.model, vehicle.name
                ));
            }
        }
        problems.sort();
        problems
    }

    /// The entry for a vehicle model, if there is one.
    #[must_use]
    pub fn vehicle(&self, model: u32) -> Option<&VehicleEntry> {
        self.vehicles.get(&model)
    }

    /// How many vehicle models have an entry.
    #[must_use]
    pub fn vehicle_count(&self) -> usize {
        self.vehicles.len()
    }

    /// Every vehicle entry, by model id.
    #[must_use]
    pub fn vehicles(&self) -> Vec<&VehicleEntry> {
        let mut all: Vec<_> = self.vehicles.values().collect();
        all.sort_by_key(|v| v.model);
        all
    }

    /// The tuning for a vehicle model: its archetype, then its engine, then its own gearbox and
    /// wheels, each over the one before. A reference that leads nowhere is skipped (see
    /// [`Catalog::check`]). `None` when the model has no entry.
    #[must_use]
    pub fn tuning_for(&self, model: u32) -> Option<Tuning> {
        let vehicle = self.vehicles.get(&model)?;
        let mut tuning = Tuning::default();
        if let Some((engine, archetype)) = vehicle
            .archetype
            .as_ref()
            .and_then(|id| self.archetypes.get(id))
        {
            if let Some(engine) = engine.as_ref().and_then(|id| self.engines.get(id)) {
                tuning.engine = tuning.engine.over(engine);
            }
            tuning = tuning.over(archetype);
        }
        if let Some(engine) = vehicle.engine.as_ref().and_then(|id| self.engines.get(id)) {
            tuning.engine = tuning.engine.over(engine);
        }
        Some(tuning.over(&vehicle.own))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = r#"
        [[engine]]
        id = "rocketeer-455"
        name = "Rocketeer 455 V8"
        cylinders = 8
        layout = "v"
        redline_rpm = 5200
        idle_rpm = 750
        inertia = 0.28
        torque_curve = [[1000, 420], [3200, 640], [5200, 470]]

        [[engine]]
        id = "buzzbox"
        name = "Buzzbox 1.3"
        cylinders = 4

        [[archetype]]
        id = "muscle"
        engine = "buzzbox"
        wheel_radius = 0.34
        mass = 265
        top_speed = 200
        [archetype.gearbox]
        final_drive = 3.42

        [[vehicle]]
        model = 475
        name = "sabre"
        inspired_by = "a late 60s GM muscle car"
        archetype = "muscle"
        engine = "rocketeer-455"
        [vehicle.gearbox]
        forward = [2.5, 1.6, 1.0]
        reverse = 2.2
    "#;

    fn load(text: &str) -> (Catalog, Vec<String>) {
        let mut catalog = Catalog::new();
        let mut warnings = Vec::new();
        catalog.add_str("test.toml", text, &mut warnings);
        (catalog, warnings)
    }

    #[test]
    fn a_vehicle_is_its_archetype_then_its_engine_then_itself() {
        let (catalog, warnings) = load(FILE);
        assert!(warnings.is_empty(), "{warnings:?}");
        assert!(catalog.check().is_empty());
        let tuning = catalog.tuning_for(475).unwrap();
        // The engine comes from the vehicle and wins over the archetype's.
        assert_eq!(tuning.engine.name.as_deref(), Some("Rocketeer 455 V8"));
        assert_eq!(tuning.engine.cylinders, Some(8));
        // Kilometres per hour in the file, metres per second in the tuning.
        assert!((tuning.top_speed.unwrap() - 200.0 / 3.6).abs() < 1e-9);
        assert_eq!(tuning.engine.layout.map(EngineLayout::id), Some("v"));
        assert_eq!(
            tuning.engine.torque_curve,
            Some(vec![(1000.0, 420.0), (3200.0, 640.0), (5200.0, 470.0)])
        );
        // The wheel and the final drive come from the archetype, the ratios from the vehicle.
        assert_eq!(tuning.wheel_radius, Some(0.34));
        assert_eq!(tuning.mass, Some(265.0));
        assert_eq!(tuning.gearbox.final_drive, Some(3.42));
        assert_eq!(tuning.gearbox.forward, Some(vec![2.5, 1.6, 1.0]));
        assert_eq!(tuning.gearbox.reverse, Some(2.2));
        let entry = catalog.vehicle(475).unwrap();
        assert_eq!(entry.name, "sabre");
        assert_eq!(
            entry.inspired_by.as_deref(),
            Some("a late 60s GM muscle car")
        );
    }

    #[test]
    fn a_vehicle_with_no_entry_has_no_tuning() {
        let (catalog, _) = load(FILE);
        assert!(catalog.tuning_for(999).is_none());
        assert_eq!(catalog.vehicle_count(), 1);
    }

    #[test]
    fn the_archetype_engine_is_used_when_the_vehicle_names_none() {
        let (catalog, _) = load(
            r#"
            [[engine]]
            id = "buzzbox"
            name = "Buzzbox 1.3"
            [[archetype]]
            id = "econo"
            engine = "buzzbox"
            [[vehicle]]
            model = 1
            archetype = "econo"
        "#,
        );
        let tuning = catalog.tuning_for(1).unwrap();
        assert_eq!(tuning.engine.name.as_deref(), Some("Buzzbox 1.3"));
        assert_eq!(catalog.vehicle(1).unwrap().name, "model 1");
    }

    #[test]
    fn a_later_file_replaces_entries_with_the_same_id_or_model() {
        let (mut catalog, _) = load(FILE);
        let mut warnings = Vec::new();
        catalog.add_str(
            "user.toml",
            r#"
            [[engine]]
            id = "rocketeer-455"
            name = "Hot Rocketeer"
            [[vehicle]]
            model = 475
            name = "my sabre"
        "#,
            &mut warnings,
        );
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(catalog.vehicle(475).unwrap().name, "my sabre");
        assert_eq!(catalog.vehicle_count(), 1);
        // The replaced vehicle names no engine and no archetype any more.
        let tuning = catalog.tuning_for(475).unwrap();
        assert_eq!(tuning, Tuning::default());
    }

    #[test]
    fn a_bad_entry_is_skipped_with_a_warning_and_the_rest_loads() {
        let (catalog, warnings) = load(
            r#"
            [[vehicle]]
            model = 475
            redlin_rpm = 1
            [[vehicle]]
            model = 476
            [[engine]]
            id = "ok"
            cylinders = "eight"
            [[engine]]
            id = "fine"
            cylinders = 6
            [garage]
            x = 1
        "#,
        );
        assert_eq!(warnings.len(), 3, "{warnings:?}");
        assert!(warnings.iter().all(|w| w.starts_with("test.toml: ")));
        assert!(warnings.iter().any(|w| w.contains("[[vehicle]] #1")));
        assert!(catalog.vehicle(475).is_none());
        assert!(catalog.vehicle(476).is_some());
        assert_eq!(
            catalog.engines.get("fine").and_then(|e| e.cylinders),
            Some(6)
        );
        assert!(!catalog.engines.contains_key("ok"));
    }

    #[test]
    fn a_file_that_does_not_parse_adds_nothing_and_warns() {
        let (catalog, warnings) = load("[[vehicle]\nmodel = 1");
        assert_eq!(warnings.len(), 1);
        assert_eq!(catalog.vehicle_count(), 0);
    }

    #[test]
    fn references_to_nothing_are_reported_and_skipped() {
        let (catalog, _) = load(
            r#"
            [[vehicle]]
            model = 5
            name = "ghost"
            archetype = "nowhere"
            engine = "nothing"
            [vehicle.gearbox]
            final_drive = 3.0
        "#,
        );
        let problems = catalog.check();
        assert_eq!(problems.len(), 2, "{problems:?}");
        assert!(problems.iter().any(|p| p.contains("no engine `nothing`")));
        assert!(
            problems
                .iter()
                .any(|p| p.contains("no archetype `nowhere`"))
        );
        let tuning = catalog.tuning_for(5).unwrap();
        assert_eq!(tuning.gearbox.final_drive, Some(3.0));
        assert_eq!(tuning.engine, EngineTuning::default());
    }

    #[test]
    fn a_folder_is_read_in_name_order_and_a_missing_one_adds_nothing() {
        let dir = std::env::temp_dir().join(format!("flywheel-catalog-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        fs::write(
            dir.join("b.toml"),
            "[[vehicle]]\nmodel = 1\nname = \"second\"\n",
        )
        .unwrap();
        fs::write(
            dir.join("a.toml"),
            "[[vehicle]]\nmodel = 1\nname = \"first\"\n",
        )
        .unwrap();
        fs::write(dir.join("notes.txt"), "not toml").unwrap();
        let mut catalog = Catalog::new();
        let mut warnings = Vec::new();
        catalog.add_dir(&dir, &mut warnings);
        catalog.add_dir(&dir.join("missing"), &mut warnings);
        fs::remove_dir_all(&dir).unwrap();
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(catalog.vehicle(1).unwrap().name, "second");
    }

    #[test]
    fn an_engine_can_have_a_turbo() {
        let (catalog, warnings) = load(
            r#"
            [[engine]]
            id = "t"
            torque_curve = [[1000, 300], [5000, 400]]
            [engine.turbo]
            unboosted_curve = [[1000, 200], [5000, 250]]
            boost_rpm = [2000, 3500]
            spool_time = 0.8
            release_time = 0.4
            [[vehicle]]
            model = 9
            engine = "t"
        "#,
        );
        assert!(warnings.is_empty(), "{warnings:?}");
        let turbo = catalog.tuning_for(9).unwrap().engine.turbo.unwrap();
        assert_eq!(turbo.boost_rpm, (2000.0, 3500.0));
        assert_eq!(
            turbo.unboosted_curve,
            vec![(1000.0, 200.0), (5000.0, 250.0)]
        );
        assert!((turbo.vent_time - 0.1).abs() < 1e-12);
        assert_eq!(turbo.boost_load, DEFAULT_BOOST_LOAD);
    }

    #[test]
    fn a_turbo_can_say_at_what_load_it_builds_boost() {
        let (catalog, warnings) = load(
            r#"
            [[engine]]
            id = "t"
            torque_curve = [[1000, 300], [5000, 400]]
            [engine.turbo]
            unboosted_curve = [[1000, 200], [5000, 250]]
            boost_rpm = [2000, 3500]
            spool_time = 0.8
            release_time = 0.4
            boost_load = [0.3, 0.9]
            [[vehicle]]
            model = 9
            engine = "t"
        "#,
        );
        assert!(warnings.is_empty(), "{warnings:?}");
        let turbo = catalog.tuning_for(9).unwrap().engine.turbo.unwrap();
        assert_eq!(turbo.boost_load, (0.3, 0.9));
    }

    #[test]
    fn a_turbo_with_a_missing_number_skips_the_engine() {
        let (catalog, warnings) = load(
            r#"
            [[engine]]
            id = "t"
            [engine.turbo]
            boost_rpm = [2000, 3500]
        "#,
        );
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(catalog.engines.is_empty());
    }
}
