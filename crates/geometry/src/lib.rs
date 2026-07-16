//! Geometry derived from authoritative `f64` engineering coordinates.

use model::{Hook, LiftPoint};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use thiserror::Error;
use units::{Length, meter};

/// Geometry for one straight sling leg.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SlingGeometry {
    /// Unit vector from lift point toward hook.
    pub direction_to_hook: Vector3<f64>,
    /// Straight-line sling length.
    pub length: Length,
    /// Angle measured upward from the horizontal plane, in radians.
    pub angle_from_horizontal_rad: f64,
}

/// Geometry construction failure.
#[derive(Debug, Clone, Error, PartialEq)]
pub enum GeometryError {
    /// The hook and lift point have no measurable separation.
    #[error("hook and lift point are coincident")]
    CoincidentEndpoints,
}

/// Computes geometry for a straight sling leg.
///
/// # Errors
///
/// Returns [`GeometryError::CoincidentEndpoints`] when the hook and lift point
/// occupy the same location.
pub fn sling_geometry(point: &LiftPoint, hook: &Hook) -> Result<SlingGeometry, GeometryError> {
    let delta = hook.position_m - point.position_m;
    let length_m = delta.norm();

    if length_m <= 1.0e-9 {
        return Err(GeometryError::CoincidentEndpoints);
    }

    let direction = delta / length_m;
    let horizontal = (direction.x * direction.x + direction.z * direction.z).sqrt();
    let angle_from_horizontal_rad = direction.y.atan2(horizontal);

    Ok(SlingGeometry {
        direction_to_hook: direction,
        length: Length::new::<meter>(length_m),
        angle_from_horizontal_rad,
    })
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use model::LiftPlan;

    use super::*;

    #[test]
    fn demo_leg_has_expected_geometry() {
        let plan = LiftPlan::demo_two_leg();
        let geometry = sling_geometry(&plan.load.lift_points[0], &plan.hook).unwrap();

        assert_relative_eq!(geometry.length.get::<meter>(), 20.0_f64.sqrt());
        assert_relative_eq!(geometry.direction_to_hook.y, 4.0 / 20.0_f64.sqrt());
        assert_relative_eq!(
            geometry.angle_from_horizontal_rad.to_degrees(),
            63.434_948_82,
            epsilon = 1.0e-8
        );
    }
}
