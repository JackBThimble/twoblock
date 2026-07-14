//! Desktop composition root for LiftPlanner.

use analysis::{AnalysisCriteria, analyze};
use anyhow::Result;
use bevy::prelude::*;
use model::LiftPlan;
use render::LiftRenderPlugin;

fn main() -> Result<()> {
    let plan = LiftPlan::demo_two_leg();
    let analysis = analyze(&plan, AnalysisCriteria::default())?;

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "LiftPlanner --two-leg bridle vertical slice".to_owned(),
                resolution: (1280, 800).into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(LiftRenderPlugin::new(plan, analysis))
        .run();

    Ok(())
}
