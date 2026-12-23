use super::extra::Extra;

#[derive(Clone, Copy, Debug)]
pub(crate) struct NoExtra;

impl Extra for NoExtra {}
