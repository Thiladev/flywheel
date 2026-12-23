use super::aspiration::Aspiration;

#[derive(Clone, Copy, Debug)]
pub(crate) struct NaturallyAspirated;

impl Aspiration for NaturallyAspirated {}
