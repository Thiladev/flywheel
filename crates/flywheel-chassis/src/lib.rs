//! A car's body on its four springs, tyres and wheels: how it leans, dives, squats and settles,
//! how its wheels turn and its tyres grip and slide, and how far its steering should turn at a
//! speed. It knows nothing about any game.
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
mod tyre;
mod vector;
mod wheel;

pub use body::{Axes, Body, Inertia};
pub use damper::Damper;
pub use spring::Spring;
pub use steering::{Rack, Steering, Travel};
pub use suspension::{Contact, Corner, Suspension};
pub use tyre::{PEAK_SLIP, PEAK_SLIP_RATIO, Stepped, Tyre, WheelState, curve, step_tyres};
pub use vector::Vec3;
pub use wheel::{Spinner, Steady, Wheel, WheelDrive};
