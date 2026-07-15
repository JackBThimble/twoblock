//! Analysis orchestration, acceptance criteria, and user-facing warnings.

use model::LiftPlan;
use serde::{Deserialize, Serialize};
use statics::{StaticsError, TwoLegBridleResult, solve_two_leg_bridle};
use thiserror::Error;

/// Default maximum normalized force residual.
pub const DEFAULT_MAX_RELATIVE_FORCE_RESIDUAL: f64 = 1.0e-8;
/// Default maximum normalized moment residual.
pub const DEFAULT_MAX_RELATIVE_MOMENT_RESIDUAL: f64 = 1.0e-8;
/// Default mimimum sling angle measured upward from horizontal.
pub const DEFAULT_MIN_SLING_ANGLE_DEG: f64 = 60.0;

/// Analysis acceptance settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AnalysisCriteria {
    /// Maximum normalized force residual.
    pub max_relative_force_residual: f64,
    /// Maximum normalized moment residual.
    pub max_relative_moment_residual: f64,
    /// Minimum permitted angle upward from horizontal.
    pub minimum_sling_angle_deg: f64,
}

impl Default for AnalysisCriteria {
    fn default() -> Self {
        Self {
            max_relative_force_residual: DEFAULT_MAX_RELATIVE_FORCE_RESIDUAL,
            max_relative_moment_residual: DEFAULT_MAX_RELATIVE_MOMENT_RESIDUAL,
            minimum_sling_angle_deg: DEFAULT_MIN_SLING_ANGLE_DEG,
        }
    }
}

/// Overall classification for a successful analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AnalysisStatus {
    /// Equilibrium and all configured checks passed.
    Pass,

    /// Equilibrium passed, but one or more warnings were produced.
    Warning,
}

/// Non-fatal analysis finding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum AnalysisWarning {
    /// A sling leg is flatter than the configured minimum.
    SlingAngleBelowMinimum {
        /// Zero-based leg index.
        leg_index: usize,
        /// Calculated angle.
        actual_deg: f64,
        /// Required minimum.
        minimum_deg: f64,
    },
}

/// Stable analysis envelope for UI, reports, APIs, and persistence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LiftAnalysis {
    /// Input schema version analyzed.
    pub input_schema_version: u32,

    /// Calculation-engine version.
    pub engine_version: String,

    /// Overall successful-analysis classification.
    pub status: AnalysisStatus,

    /// Static-equilibrium result.
    pub statics: TwoLegBridleResult,

    /// Non-fatal findings.
    pub warnings: Vec<AnalysisWarning>,
}

/// Analysis failure.
#[derive(Debug, Error)]
pub enum AnalysisError {
    /// Underlying static solver failed.
    #[error(transparent)]
    Statics(#[from] StaticsError),

    /// Calculated tensions failed equilibrium acceptance criteria.
    #[error(
        "equilibrium residual exceeded limits: \
         force={relative_force:.3e} \
         (maximum {max_relative_force:.3e}), \
         moment={relative_moment:.3e} \
         (maximum {max_relative_moment:.3e})"
    )]
    EquilibriumResidualExceeded {
        /// Calculated normalized force residual.
        relative_force: f64,

        /// Maximum permitted normalized force residual.
        max_relative_force: f64,

        /// Calculated normalized moment residual.
        relative_moment: f64,

        /// Maximum permitted normalized moment residual.
        max_relative_moment: f64,
    },
}

/// Analyzes one static lift pose.
///
/// # Errors
///
/// Returns [`AnalysisError`] when the underlying static solver cannot produce a
/// physically admissable result or when equilibrium residuals exceed
/// their limits.
pub fn analyze(plan: &LiftPlan, criteria: AnalysisCriteria) -> Result<LiftAnalysis, AnalysisError> {
    let statics = solve_two_leg_bridle(plan)?;

    validate_equilibrium(&statics, criteria)?;

    let warnings = collect_warnings(&statics, criteria);

    let status = if warnings.is_empty() {
        AnalysisStatus::Pass
    } else {
        AnalysisStatus::Warning
    };

    Ok(LiftAnalysis {
        input_schema_version: plan.schema_version,
        engine_version: env!("CARGO_PKG_VERSION").to_owned(),
        status,
        statics,
        warnings,
    })
}

fn validate_equilibrium(
    statics: &TwoLegBridleResult,
    criteria: AnalysisCriteria,
) -> Result<(), AnalysisError> {
    let force_failed = statics.residuals.relative_force > criteria.max_relative_force_residual;

    let moment_failed = statics.residuals.relative_moment > criteria.max_relative_moment_residual;

    if force_failed || moment_failed {
        return Err(AnalysisError::EquilibriumResidualExceeded {
            relative_force: statics.residuals.relative_force,

            max_relative_force: criteria.max_relative_force_residual,

            relative_moment: statics.residuals.relative_moment,

            max_relative_moment: criteria.max_relative_moment_residual,
        });
    }

    Ok(())
}

fn collect_warnings(
    statics: &TwoLegBridleResult,
    criteria: AnalysisCriteria,
) -> Vec<AnalysisWarning> {
    let mut warnings = Vec::new();

    for (leg_index, leg) in statics.legs.iter().enumerate() {
        let actual_deg = leg.angle_from_horizontal_rad.to_degrees();

        if actual_deg < criteria.minimum_sling_angle_deg {
            warnings.push(AnalysisWarning::SlingAngleBelowMinimum {
                leg_index,
                actual_deg,
                minimum_deg: criteria.minimum_sling_angle_deg,
            });
        }
    }

    warnings
}

#[cfg(test)]
mod tests {
    use model::LiftPlan;

    use super::*;

    #[test]
    fn demo_analysis_passes_default_criteria() {
        let analysis = analyze(&LiftPlan::demo_two_leg(), AnalysisCriteria::default()).unwrap();
        assert_eq!(analysis.status, AnalysisStatus::Pass);
        assert!(analysis.warnings.is_empty());
    }

    #[test]
    fn low_sling_angle_produces_warning() {
        let mut plan = LiftPlan::demo_two_leg();

        plan.hook.position_m.y = 1.5;

        let analysis = analyze(&plan, AnalysisCriteria::default()).unwrap();

        assert_eq!(analysis.warnings.len(), 2);
    }

    #[test]
    fn non_equilibrium_geometry_is_rejected() {
        let mut plan = LiftPlan::demo_two_leg();

        plan.load.center_of_gravity_m.x = 0.5;

        let error = analyze(&plan, AnalysisCriteria::default()).unwrap_err();

        assert!(matches!(
            error,
            AnalysisError::EquilibriumResidualExceeded { .. }
        ));
    }
}
