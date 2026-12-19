pub mod framework;
pub mod geometry;
pub mod scenarios;
#[cfg(test)]
pub mod triangle_twin;

#[cfg(all(test, feature = "physics_scenarios"))]
mod tests;
