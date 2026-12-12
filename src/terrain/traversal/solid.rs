//! Distance helpers the route primitives are built from.

/// Signed distance to an axis-aligned slab of half-thickness `half` centred on
/// `centre`, along one axis. Negative inside.
pub(super) fn slab(value: f32, centre: f32, half: f32) -> f32 {
    (value - centre).abs() - half
}

/// Signed distance to the half-space below `top`. Negative below.
pub(super) fn below(value: f32, top: f32) -> f32 {
    value - top
}

/// Signed distance to the half-space above `bottom`. Negative above.
pub(super) fn above(value: f32, bottom: f32) -> f32 {
    bottom - value
}
