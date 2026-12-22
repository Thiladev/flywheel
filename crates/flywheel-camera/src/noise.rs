/// New random values a second: fine enough to read as vibration, not as a swing.
const RATE: f64 = 22.0;

/// A value between -1 and 1 for this knot of this stream.
fn value(knot: u64, stream: u64) -> f64 {
    // splitmix64.
    let mut x = knot
        .wrapping_add(stream.wrapping_mul(0xA24B_AED4_963E_E407))
        .wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    (x >> 11) as f64 / (1_u64 << 52) as f64 - 1.0
}

/// Irregular, unbroken jitter between -1 and 1 at `time` seconds. Different streams move
/// independently.
pub(crate) fn jitter(time: f64, stream: u64) -> f64 {
    let at = time.max(0.0) * RATE;
    let knot = at.floor();
    let t = at - knot;
    let t = t * t * (3.0 - 2.0 * t);
    let from = value(knot as u64, stream);
    let to = value(knot as u64 + 1, stream);
    from + (to - from) * t
}
