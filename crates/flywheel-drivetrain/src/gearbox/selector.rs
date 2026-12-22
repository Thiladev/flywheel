//! The part every gearbox shares: which gear it is in and a shift that is under way.

use super::{Gear, GearRatios, ShiftOutcome};

/// The part every gearbox shares: the current gear and a shift in progress.
#[derive(Debug, Clone)]
pub(super) struct Selector {
    pub(super) ratios: GearRatios,
    pub(super) current: Gear,
    pub(super) pending: Option<(Gear, f64)>,
    pub(super) shift_time: f64,
}

/// An automatic or single-speed box refuses to change between reverse and forward faster than this
/// wheel speed, rad/s (about 1.5 m/s on a typical wheel).
const RANGE_CHANGE_MAX_WHEEL_SPEED: f64 = 5.0;

impl Selector {
    pub(super) fn new(ratios: GearRatios, shift_time: f64) -> Self {
        Self {
            ratios,
            current: Gear::Neutral,
            pending: None,
            shift_time,
        }
    }

    pub(super) fn tick(&mut self, dt: f64) {
        if let Some((target, remaining)) = self.pending {
            let remaining = remaining - dt;
            if remaining <= 0.0 {
                self.current = target;
                self.pending = None;
            } else {
                self.pending = Some((target, remaining));
            }
        }
    }

    pub(super) fn target(&self) -> Gear {
        self.pending.map_or(self.current, |(target, _)| target)
    }

    /// Starts a shift to `target`. During the shift the box sits in neutral.
    pub(super) fn begin(&mut self, target: Gear) -> ShiftOutcome {
        if self.pending.is_some() || !self.ratios.has(target) {
            return ShiftOutcome::Rejected;
        }
        if target == self.current {
            return ShiftOutcome::None;
        }
        if self.shift_time > 0.0 {
            self.current = Gear::Neutral;
            self.pending = Some((target, self.shift_time));
        } else {
            self.current = target;
        }
        ShiftOutcome::Started
    }

    /// The gear one step up (`direction` 1) or down (-1) from the current one, in the order
    /// reverse, neutral, 1, 2, 3...
    pub(super) fn adjacent(&self, direction: i32) -> Option<Gear> {
        let index = match self.current {
            Gear::Reverse => 0,
            Gear::Neutral => 1,
            Gear::Forward(n) => 1 + i32::from(n),
        };
        match index + direction {
            i32::MIN..=-1 => None,
            0 => Some(Gear::Reverse),
            1 => Some(Gear::Neutral),
            n => u8::try_from(n - 1)
                .ok()
                .filter(|&gear| gear <= self.ratios.forward_gears())
                .map(Gear::Forward),
        }
    }

    /// Range selection for gearboxes without a gate: reverse, neutral, or drive (any forward gear).
    pub(super) fn select_range(&mut self, requested: Gear, wheel_speed: f64) -> ShiftOutcome {
        let target = match requested {
            Gear::Reverse => Gear::Reverse,
            Gear::Neutral => Gear::Neutral,
            Gear::Forward(_) => match self.current {
                Gear::Forward(_) => self.current,
                _ => Gear::Forward(1),
            },
        };
        let crosses_direction = target == Gear::Reverse || self.current == Gear::Reverse;
        if crosses_direction
            && target != self.current
            && wheel_speed.abs() > RANGE_CHANGE_MAX_WHEEL_SPEED
        {
            return ShiftOutcome::Rejected;
        }
        self.begin(target)
    }
}
