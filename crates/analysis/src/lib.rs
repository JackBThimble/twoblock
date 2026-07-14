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

/// Non-fatal analysis finding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum AnalysisWarning {
    /// Force equilibrium residual exceeds acceptance criteria.
    ForceResidualExceeded {
        /// Calculated ratio.
        actual: f64,
        /// Permitted ratio.
        maximum: f64,
    },
    /// Moment equilibrium residual exceeds acceptance criteria.
    MomentResidualExceeded {
        /// Calculated ratio.
        actual: f64,
        /// Permitted ratio.
        maximum: f64,
    },
    /// A leg is flatter than the configured minimum.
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
    /// Static result.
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
}

/// Analyzes one static lift pose.
///
/// # Errors
///
/// Returns [`AnalysisError`] when the underlying static solver cannot produce a
/// physically admissable result.
pub fn analyze(plan: &LiftPlan, criteria: AnalysisCriteria) -> Result<LiftAnalysis, AnalysisError> {
    let statics = solve_two_leg_bridle(plan)?;
    let mut warnings = Vec::new();

    if statics.residuals.relative_force > criteria.max_relative_force_residual {
        warnings.push(AnalysisWarning::MomentResidualExceeded {
            actual: statics.residuals.relative_moment,
            maximum: criteria.max_relative_moment_residual,
        });
    }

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

    Ok(LiftAnalysis {
        input_schema_version: plan.schema_version,
        engine_version: env!("CARGO_PKG_VERSION").to_owned(),
        statics,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use model::LiftPlan;

    use super::*;

    #[test]
    fn demo_analysis_passes_default_criteria() {
        let analysis = analyze(&LiftPlan::demo_two_leg(), AnalysisCriteria::default()).unwrap();
        assert!(analysis.warnings.is_empty());
    }
}
