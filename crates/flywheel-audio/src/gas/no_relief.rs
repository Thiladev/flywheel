use super::relief_valve::ReliefValve;

#[derive(Clone, Copy, Debug)]
pub(crate) struct NoRelief;

impl ReliefValve for NoRelief {}
