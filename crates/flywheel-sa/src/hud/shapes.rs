//! The shapes the HUD is made of, as quads.

use super::{Canvas, Color, Point};

/// The point `radius` from `centre` at `angle`, radians clockwise from the right.
pub(crate) fn polar(centre: Point, radius: f32, angle: f32) -> Point {
    (
        centre.0 + radius * angle.cos(),
        centre.1 + radius * angle.sin(),
    )
}

/// A rectangle from its top left corner.
pub(crate) fn rect(canvas: &mut dyn Canvas, at: Point, size: (f32, f32), color: Color) {
    let (x, y) = at;
    let (w, h) = size;
    canvas.quad([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], color);
}

/// The part of a ring between the radii `inner` and `outer`, from the angle `from` to `to`. With
/// an inner radius of 0 it is a slice of a disc.
pub(crate) fn ring(
    canvas: &mut dyn Canvas,
    centre: Point,
    (inner, outer): (f32, f32),
    (from, to): (f32, f32),
    color: Color,
) {
    if to <= from {
        return;
    }
    // Pieces of at most 8 degrees.
    let pieces = ((to - from) / 0.14).ceil().max(1.0) as usize;
    let step = (to - from) / pieces as f32;
    for i in 0..pieces {
        let a = from + step * i as f32;
        let b = a + step;
        canvas.quad(
            [
                polar(centre, inner, a),
                polar(centre, outer, a),
                polar(centre, outer, b),
                polar(centre, inner, b),
            ],
            color,
        );
    }
}
