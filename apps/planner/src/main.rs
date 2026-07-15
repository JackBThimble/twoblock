//! Desktop composition root for LiftPlanner.

use std::path::PathBuf;

use analysis::{AnalysisCriteria, analyze};
use anyhow::{Context, Result};
use bevy::prelude::*;
use clap::Parser;
use project::LiftProject;
use render::LiftRenderPlugin;

/// Opens and visualizes one analyzed lift project.
#[derive(Debug, Parser)]
#[command(version, about)]
struct PlannerArgs {
    /// Lift-project JSON path.
    path: PathBuf,

    /// Overrides the project's minimum sling angle.
    #[arg(long)]
    minimum_sling_angle_deg: Option<f64>,
}

fn main() -> Result<()> {
    let args = PlannerArgs::parse();

    let project = LiftProject::read(&args.path)
        .with_context(|| format!("failed to open {}", args.path.display()))?;

    let plan = project.to_lift_plan()?;

    let criteria = AnalysisCriteria {
        minimum_sling_angle_deg: args
            .minimum_sling_angle_deg
            .unwrap_or(project.analysis.minimum_sling_angle_deg),
        ..AnalysisCriteria::default()
    };

    let analysis = analyze(&plan, criteria)?;

    let window_title = format!("2Block - {}", project.project_name);

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: window_title,
                resolution: (1280, 800).into(),
                ..default()
            }),

            ..default()
        }))
        .add_plugins(LiftRenderPlugin::new(project.project_name, plan, analysis))
        .run();
    Ok(())
}
