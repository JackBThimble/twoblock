//! Headless smoke-test and automation entry point for the engineering kernel.

use std::{fs, path::PathBuf};

use analysis::{AnalysisCriteria, AnalysisStatus, AnalysisWarning, analyze};
use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use project::LiftProject;
use serde::Serialize;
use units::{kilonewton, meter};

/// TwoBlock command-line tools.
#[derive(Debug, Parser)]
#[command(version, about)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Creates a new two-leg lift-project JSON file.
    New {
        /// Destination JSON path.
        path: PathBuf,

        /// Replaces an existing file.
        #[arg(long)]
        force: bool,
    },

    /// Validates a lift-project file without running calculations.
    Validate {
        /// Lift project JSON path.
        path: PathBuf,
    },

    /// Analyzes a lift-project file and emits JSON results.
    Analyze {
        /// Lift-project JSON path.
        path: PathBuf,

        /// Overrides the minimum sling angle stored in the project.
        #[arg(long)]
        minimum_sling_angle_deg: Option<f64>,
    },
}

#[derive(Debug, Serialize)]
struct CliLegResult {
    name: String,
    tension_kilonewtons: f64,
    angle_from_horizontal_degrees: f64,
    sling_length_meters: f64,
}

#[derive(Debug, Serialize)]
struct CliOutput {
    project_name: String,
    engine_version: String,
    status: AnalysisStatus,
    load_name: String,
    load_weight_kilonewtons: f64,
    legs: Vec<CliLegResult>,
    relative_force_residual: f64,
    relative_moment_residual: f64,
    warnings: Vec<AnalysisWarning>,
}

fn main() -> Result<()> {
    let cli = Cli::parse();

    match cli.command {
        Command::New { path, force } => create_project(path, force),

        Command::Validate { path } => validate_project(path),

        Command::Analyze {
            path,
            minimum_sling_angle_deg,
        } => analyze_project(path, minimum_sling_angle_deg),
    }
}

fn create_project(path: PathBuf, force: bool) -> Result<()> {
    if path.exists() && !force {
        bail!(
            "{} already exists; pass --force to replace it",
            path.display()
        );
    }

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .with_context(|| format!("failed to create directory {}", parent.display()))?;
    }

    LiftProject::two_leg_template()
        .write_pretty(&path)
        .with_context(|| format!("failed to write {}", path.display()))?;

    println!("created {}", path.display());

    Ok(())
}

fn validate_project(path: PathBuf) -> Result<()> {
    let project = LiftProject::read(&path)
        .with_context(|| format!("failed to validate {}", path.display()))?;

    let plan = project.to_lift_plan()?;

    println!(
        "valid: {} - {:.3} kg, {} lift points",
        project.project_name,
        project.load.mass_kg,
        plan.load.lift_points.len()
    );

    Ok(())
}

fn analyze_project(path: PathBuf, minimum_sling_angle_deg: Option<f64>) -> Result<()> {
    let project =
        LiftProject::read(&path).with_context(|| format!("failed to read {}", path.display()))?;

    let plan = project.to_lift_plan()?;

    let criteria = AnalysisCriteria {
        minimum_sling_angle_deg: minimum_sling_angle_deg
            .unwrap_or(project.analysis.minimum_sling_angle_deg),
        ..AnalysisCriteria::default()
    };

    let analysis = analyze(&plan, criteria)?;

    let legs = plan
        .load
        .lift_points
        .iter()
        .zip(&analysis.statics.legs)
        .map(|(point, result)| CliLegResult {
            name: point.name.clone(),

            tension_kilonewtons: result.tension.get::<kilonewton>(),

            angle_from_horizontal_degrees: result.angle_from_horizontal_rad.to_degrees(),

            sling_length_meters: result.length.get::<meter>(),
        })
        .collect();

    let output = CliOutput {
        project_name: project.project_name,
        engine_version: analysis.engine_version,
        status: analysis.status,
        load_name: plan.load.name,
        load_weight_kilonewtons: analysis.statics.load_weight.get::<kilonewton>(),
        legs,
        relative_force_residual: analysis.statics.residuals.relative_force,

        relative_moment_residual: analysis.statics.residuals.relative_moment,

        warnings: analysis.warnings,
    };

    let encoded = serde_json::to_string_pretty(&output)?;

    println!("{encoded}");
    Ok(())
}
