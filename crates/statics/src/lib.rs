//! Static-equilibrium solvers.

use geometry::{GeometryError, sling_geometry};
use model::{EntityId, LiftPlan};
use nalgebra::{SMatrix, SVector, Vector3};
use serde::{Deserialize, Serialize};
use thiserror::Error;
use units::{Force, ForceVector3, Length, MomentVector3, newton, weight_from_mass};

const LEG_COUNT: usize = 2;
const EQUILIBRIUM_ROWS: usize = 6;

/// Result from one sling leg.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SlingLegResult {
    /// Source lift-point identifier.
    pub lift_point_id: EntityId,
    /// Leg tension.
    pub tension: Force,
    /// Unit direction from lift point to hook.
    pub direction_to_hook: Vector3<f64>,
    /// Straight-line length.
    pub length: Length,
    /// Angle upward from horizontal, in radians.
    pub angle_from_horizontal_rad: f64,
}

/// Residuals from the solved equilibrium equations.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EquilibriumResiduals {
    /// Remaining force imbalance.
    pub force: ForceVector3,
    /// Remaining moment imbalance about the load COG.
    pub moment: MomentVector3,
    /// Force residual normalized by load weight.
    pub relative_force: f64,
    /// Moment residual normalized by weight times characteristic length
    pub relative_moment: f64,
}

/// Successful two-leg bridle result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TwoLegBridleResult {
    /// Load weight used by the solver.
    pub load_weight: Force,
    /// Per-leg results in the same order as model lift points.
    pub legs: [SlingLegResult; LEG_COUNT],
    /// Force and moment equilibrium residuals.
    pub residuals: EquilibriumResiduals,
}

/// Static-solver failure.
#[derive(Debug, Error)]
pub enum StaticsError {
    /// The current solver requires exactly two lift points.
    #[error("two-leg solver requires exactly two lift points, received {actual}")]
    WrongLiftPointCount {
        /// Number supplied by the model.
        actual: usize,
    },
    /// Invalid derived sling geometry.
    #[error(transparent)]
    Geometry(#[from] GeometryError),
    /// The least-squares normal matrix cannot be inverted.
    #[error("rigging geometry is singular or too poorly conditioned")]
    SingularGeometry,
    /// A tension-only leg would have to act in compression.
    #[error("solution requires compression in leg {leg_index}: {newtons:.6} N")]
    CompressionRequired {
        /// Zero-based leg index.
        leg_index: usize,
        /// Calculated signed force.
        newtons: f64,
    },
}

/// Solves force and moment equilibrium for a common-hook two-leg bridle.
///
/// # Errors
///
/// Returns an error for the wrong number of lift points, invalid sling geometry,
/// singular geometry, or a result requiring compression in a tension-only leg.
///
/// The six-row system contains three force equations followed by three moment
/// equations about the load center of gravity. Moment rows are normalized by a
/// characteristic length before solving so the least-squares objective is
/// dimensionally consistent. The two unknowns are sling-leg tensions. Residuals
/// remain visible when submitted geometry is not in exact rigid-body equilibrium.
pub fn solve_two_leg_bridle(plan: &LiftPlan) -> Result<TwoLegBridleResult, StaticsError> {
    if plan.load.lift_points.len() != LEG_COUNT {
        return Err(StaticsError::WrongLiftPointCount {
            actual: plan.load.lift_points.len(),
        });
    }

    let characteristic_length_m = plan
        .load
        .lift_points
        .iter()
        .map(|point| (point.position_m - plan.load.center_of_gravity_m).norm())
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let mut matrix = SMatrix::<f64, EQUILIBRIUM_ROWS, LEG_COUNT>::zeros();
    let mut geometries = Vec::with_capacity(LEG_COUNT);

    for (column, point) in plan.load.lift_points.iter().enumerate() {
        let geometry = sling_geometry(point, &plan.hook)?;
        let direction = geometry.direction_to_hook;
        let radius = point.position_m - plan.load.center_of_gravity_m;
        let unit_moment = radius.cross(&direction);

        matrix[(0, column)] = direction.x;
        matrix[(1, column)] = direction.y;
        matrix[(2, column)] = direction.z;

        // Normalize moment rows by a characteristic length so the least-squares
        // objective does not mix force and moment dimensions arbitrarily.
        matrix[(3, column)] = unit_moment.x / characteristic_length_m;
        matrix[(4, column)] = unit_moment.y / characteristic_length_m;
        matrix[(5, column)] = unit_moment.z / characteristic_length_m;

        geometries.push(geometry);
    }

    let weight = weight_from_mass(plan.load.mass);
    let weight_n = weight.get::<newton>();
    let target = SVector::<f64, EQUILIBRIUM_ROWS>::new(0.0, weight_n, 0.0, 0.0, 0.0, 0.0);

    let normal_matrix = matrix.transpose() * matrix;
    let Some(normal_inverse) = normal_matrix.try_inverse() else {
        return Err(StaticsError::SingularGeometry);
    };
    let tensions_n = normal_inverse * matrix.transpose() * target;

    for (leg_index, tension) in tensions_n.iter().enumerate() {
        if *tension < -1.0e-8 {
            return Err(StaticsError::CompressionRequired {
                leg_index,
                newtons: *tension,
            });
        }
    }

    let solved = matrix * tensions_n;
    let residual = solved - target;
    let force_residual_n = Vector3::new(residual[0], residual[1], residual[2]);
    let moment_residual_nm =
        Vector3::new(residual[3], residual[4], residual[5]) * characteristic_length_m;

    let force_norm_n = force_residual_n.norm();
    let moment_norm_nm = moment_residual_nm.norm();

    let residuals = EquilibriumResiduals {
        force: ForceVector3::from_newtons(
            force_residual_n.x,
            force_residual_n.y,
            force_residual_n.z,
        ),
        moment: MomentVector3::from_newton_meters(
            moment_residual_nm.x,
            moment_residual_nm.y,
            moment_residual_nm.z,
        ),
        relative_force: force_norm_n / weight_n.max(f64::EPSILON),
        relative_moment: moment_norm_nm / (weight_n * characteristic_length_m).max(f64::EPSILON),
    };

    let legs = std::array::from_fn(|index| SlingLegResult {
        lift_point_id: plan.load.lift_points[index].id,
        tension: Force::new::<newton>(tensions_n[index].max(0.0)),
        direction_to_hook: geometries[index].direction_to_hook,
        length: geometries[index].length,
        angle_from_horizontal_rad: geometries[index].angle_from_horizontal_rad,
    });

    Ok(TwoLegBridleResult {
        load_weight: weight,
        legs,
        residuals,
    })
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use model::LiftPlan;
    use units::kilonewton;

    use super::*;

    #[test]
    fn solves_symmetric_demo_bridle() {
        let result = solve_two_leg_bridle(&LiftPlan::demo_two_leg()).unwrap();
        for leg in &result.legs {
            assert_relative_eq!(
                leg.tension.get::<kilonewton>(),
                54.820_840_078_9,
                epsilon = 1.0e-8
            );
            assert!(leg.angle_from_horizontal_rad.to_degrees() > 60.0);
        }

        assert!(result.residuals.relative_force < 1.0e-12);
        assert!(result.residuals.relative_moment < 1.0e-12);
    }

    #[test]
    fn rejects_wrong_number_of_lift_points() {
        let mut plan = LiftPlan::demo_two_leg();
        plan.load.lift_points.pop();

        let error = solve_two_leg_bridle(&plan).unwrap_err();
        assert!(matches!(
            error,
            StaticsError::WrongLiftPointCount { actual: 1 }
        ));
    }
}
