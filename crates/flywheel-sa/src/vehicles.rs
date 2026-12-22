//! The engines and vehicles the plugin knows: the built-in data, then whatever the user adds in
//! the `flywheel` folder next to the game's exe (every `*.toml` in it, in name order, replacing
//! entries with the same id or model).

use std::path::Path;

use flywheel_drivetrain::{Catalog, Tuning};

const ENGINES: &str = include_str!("../data/engines.toml");
const ARCHETYPES: &str = include_str!("../data/archetypes.toml");
const VEHICLES: &str = include_str!("../data/vehicles.toml");

/// What the plugin knows, and the problems found loading it (for the log).
pub struct Vehicles {
    catalog: Catalog,
    pub warnings: Vec<String>,
}

impl Vehicles {
    /// The built-in data and, if `user_dir` is given, the files in it.
    #[must_use]
    pub fn load(user_dir: Option<&Path>) -> Self {
        let mut catalog = Catalog::new();
        let mut warnings = Vec::new();
        catalog.add_str("built-in engines", ENGINES, &mut warnings);
        catalog.add_str("built-in archetypes", ARCHETYPES, &mut warnings);
        catalog.add_str("built-in vehicles", VEHICLES, &mut warnings);
        if let Some(dir) = user_dir {
            catalog.add_dir(dir, &mut warnings);
        }
        warnings.extend(catalog.check());
        Self { catalog, warnings }
    }

    /// The tuning for a vehicle model: its entry, or none if the model has no entry (the stock
    /// handling alone then decides everything).
    #[must_use]
    pub fn tuning_for(&self, model: i16) -> Option<Tuning> {
        self.catalog.tuning_for(u32::try_from(model).ok()?)
    }

    /// How many vehicle models have an entry.
    #[must_use]
    pub fn count(&self) -> usize {
        self.catalog.vehicle_count()
    }

    /// The underlying catalogue.
    #[must_use]
    pub fn catalog(&self) -> &Catalog {
        &self.catalog
    }
}

#[cfg(test)]
mod tests {
    use flywheel_drivetrain::{GearboxType, VehicleClass};

    use super::*;
    use crate::derive::{build_tuned, fixtures::*};

    #[test]
    fn the_built_in_data_loads_without_a_problem() {
        let vehicles = Vehicles::load(None);
        assert!(vehicles.warnings.is_empty(), "{:?}", vehicles.warnings);
        assert!(vehicles.count() >= 6);
    }

    #[test]
    fn every_built_in_entry_gives_a_working_vehicle_for_either_gearbox() {
        let vehicles = Vehicles::load(None);
        for entry in vehicles.catalog().vehicles() {
            let tuning = vehicles.tuning_for(entry.model as i16).unwrap();
            // Only the bikes give the mass the simulation moves (the rider included).
            let (info, class) = if tuning.mass.is_some() {
                (hpv1000(), VehicleClass::Bike)
            } else {
                (broadway(), VehicleClass::Car)
            };
            for gearbox in GearboxType::ALL {
                let vehicle = build_tuned(&info, class, 0.0, gearbox, &tuning)
                    .unwrap_or_else(|e| panic!("{} ({}): {e}", entry.name, entry.model));
                assert!(vehicle.peak_torque > 0.0, "{}", entry.name);
            }
        }
    }

    #[test]
    fn a_user_file_adds_to_and_replaces_the_built_in_data() {
        let dir = std::env::temp_dir().join(format!("flywheel-vehicles-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(
            dir.join("mine.toml"),
            "[[vehicle]]\nmodel = 475\nname = \"my sabre\"\n[[vehicle]]\nmodel = 402\nname = \"buffalo\"\n",
        )
        .unwrap();
        let vehicles = Vehicles::load(Some(&dir));
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(vehicles.warnings.is_empty(), "{:?}", vehicles.warnings);
        assert_eq!(vehicles.catalog().vehicle(475).unwrap().name, "my sabre");
        assert!(vehicles.catalog().vehicle(402).is_some());
        // The replaced entry keeps nothing of the built-in one.
        assert_eq!(vehicles.tuning_for(475), Some(Tuning::default()));
    }

    #[test]
    fn a_model_without_an_entry_has_no_tuning() {
        let vehicles = Vehicles::load(None);
        assert!(vehicles.tuning_for(-1).is_none());
        assert!(vehicles.tuning_for(1).is_none());
    }
}
