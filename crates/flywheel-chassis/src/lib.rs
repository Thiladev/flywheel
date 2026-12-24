//! A car's body on its four springs: how it leans, dives, squats and settles, and how far its
//! steering should turn at a speed. It knows nothing about any game.
//!
//! Everything is in SI units with `f64`. The world's z axis is up, and a car's axes are
//! `right`, `forward` and `up`. Arrays of four are front left, rear left, front right, rear
//! right.

#![forbid(unsafe_code)]

mod body;
mod damper;
mod spring;
mod steering;
mod suspension;
mod vector;

pub use body::{Axes, Body, Inertia};
pub use damper::Damper;
pub use spring::Spring;
pub use steering::{SteeringLimit, Travel};
pub use suspension::{Contact, Corner, Suspension};
pub use vector::Vec3;
