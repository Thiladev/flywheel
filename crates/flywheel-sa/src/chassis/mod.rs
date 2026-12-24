//! The vehicle physics' San Andreas side that needs no game: what the stock handling gives, and
//! the measurements of how the car behaves. The hooks are `chassis_hook.rs`. The plan is
//! `docs/vehicle-physics-plan.md`.

mod derive;
mod measure;
mod settings;
mod support;
mod tyres;

pub use derive::{Axle, DeriveError, Geometry, Setup, Stock, SuspensionLine};
pub use measure::{Frame, Recorder, WheelCall};
pub use settings::PhysicsSettings;
pub use support::{Candidate, game_keeps_frame};
pub use tyres::{AxleDemand, Demand, Ground, TyreSetup, speed_in_air};
