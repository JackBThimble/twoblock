//! Headless smoke-test and automation entry point for the engineering kernel.

use analysis::{Analysis, AnalysisCriteria, analyze};
use anyhow::Result;
use model::LiftPlan;
use serde::Serialize;
use units::kilonewton;

#[derive(Debug, Serialize)]
struct CliLegResult {
    name: String,
    tension_kilonewtons: f64,
    angle_from_horizontal_degrees: f64,
}

#[derive(Debug, Serialize)]
struct CliOutput {
    engine_version: String,
    load_name: String,
    load_weight_kilonewtons: f64,
    legs: Vec<CliLegResult>,
    relative_force_residual: f64,
    relative_moment_residual: f64,
    warnings: Vec<AnalysisWarning>,
}

fn main() -> Result<()> {
    let plan = LiftPlan::demo_two_leg();
    let analysis = analyze(&plan, AnalysisCriteria::default())?;

    let legs = plan
        .load
        .lift_points
        .iter()
        .zip(&analysis.statics.legs)
        .map(|(point, result)| CliLegResult {
            name: point.name.clone(),
            tension_kilonewtons: result.tension.get::<kilonewton>(),
            angle_from_horizontal_degrees: result.angle_from_horizontal_rad.to_degrees(),
        })
        .collect();

    let output = CliOutput {
        engine_version: analysis.engine_version,
        load_name: plan.load.name,
        load_weight_kilonewtons: analysis.statics.load_weight.get::<kilonewton>(),
        legs,
        relative_force_residual: analysis.statics.residuals.relative_force,
        relative_moment_residual: analysis.statics.residuals.relative_moment,
        warnings: analysis.warnings,
    };

    println!("{}", serde_json::to_string_pretty(&output)?);
    Ok(())
}
