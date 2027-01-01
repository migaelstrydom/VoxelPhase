//! Numbers declared both in a shader and in Rust.
//!
//! glslc checks GLSL only against itself, so a number that has drifted from
//! its twin is caught by nothing but a test that reads both.

/// The number `source`, the text of a shader, gives the constant `name`, which
/// it must declare on one line: `const <type> <name> = <number>;`.
pub fn constant(source: &str, name: &str) -> f32 {
    let declared = source.lines().find_map(|line| {
        let (declaration, value) = line.trim().strip_prefix("const ")?.split_once('=')?;
        let named = declaration.split_whitespace().nth(1)? == name;
        named.then(|| value.split(';').next())?
    });
    declared
        .and_then(|value| value.trim().parse().ok())
        .unwrap_or_else(|| panic!("no `const <type> {name} = <number>;` on a line of its own"))
}
