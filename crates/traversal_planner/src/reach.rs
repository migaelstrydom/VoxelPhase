//! Whether a foot on the ground is within reach of the body, on the hips the
//! legs give it there.
//!
//! ```text
//!        ○ body               the capsule rests clear of a slope beneath it,
//!       ( )                   and the legs lower the hips by as much: a foot
//!     __hips__/               reaches as far as it does on the flat, less
//!       /\  /                 what the slope itself takes
//!      /  \/ ground
//! ```

use crate::params::GaitParams;
use crate::path::PathVec;
use crate::section::SectionQuery;

/// How near its floor's height a body is resting on it, in metres.
const RESTING: f32 = 1.0e-3;

/// Whether a foot at `foot`, on ground of unit normal `foot_normal`, is within
/// reach of the body with its bottom-sphere centre at `body_s`, `body_z`.
///
/// The hips are lowered only under a body resting on its floor, and by the
/// gentler of the slopes under the body and under the foot: a body rounding
/// the lip of a step leans on its edge as on a slope, and stands on the level.
pub fn foot_reaches(
    params: &GaitParams,
    query: &dyn SectionQuery,
    body_s: f32,
    body_z: f32,
    foot: &PathVec,
    foot_normal: &PathVec,
) -> bool {
    let drop = query
        .floor(body_s)
        .filter(|floor| (floor.z - body_z).abs() <= RESTING)
        .map_or(0.0, |floor| {
            let (under_body, under_foot) = (grade(&floor.normal), grade(foot_normal));
            if under_body * under_foot <= 0.0 {
                return 0.0;
            }
            params.hip_drop(under_body.abs().min(under_foot.abs()))
        });
    params.foot_reaches(body_s, body_z, drop, foot)
}

/// Metres ground of unit normal `normal` rises a metre along the path.
fn grade(normal: &PathVec) -> f32 {
    -normal.s / normal.z.max(f32::EPSILON)
}
