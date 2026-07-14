//! Bevy rendering adapter for immutable engineering model and analysis data.

#![allow(
    clippy::cast_possible_truncation,
    clippy::too_many_arguments,
    clippy::too_many_lines
)]

use analysis::LiftAnalysis;
use bevy::prelude::*;
use model::LiftPlan;
use units::kilonewton;

/// Immutable scene snapshot consumed by the renderer.
#[derive(Resource, Debug, Clone)]
pub struct LiftSceneSnapshot {
    /// Authoritative engineering input.
    pub plan: LiftPlan,
    /// Authoritative engineering result.
    pub analysis: LiftAnalysis,
}

/// Plugin that renders a static analyzed lift pose.
pub struct LiftRenderPlugin {
    snapshot: LiftSceneSnapshot,
}

impl LiftRenderPlugin {
    /// Creates the rendering plugin from an analyzed snapshot.
    #[must_use]
    pub fn new(plan: LiftPlan, analysis: LiftAnalysis) -> Self {
        Self {
            snapshot: LiftSceneSnapshot { plan, analysis },
        }
    }
}

impl Plugin for LiftRenderPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(self.snapshot.clone())
            .add_systems(Startup, setup_scene);
    }
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    snapshot: Res<LiftSceneSnapshot>,
) {
    let dimensions = snapshot.plan.load.envelope.bounding_dimensions_m();
    let load_origin = to_render_point(snapshot.plan.load.reference_origin_m);
    let center_of_gravity = to_render_point(snapshot.plan.load.center_of_gravity_m);

    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(
            dimensions.x as f32,
            dimensions.y as f32,
            dimensions.z as f32,
        ))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgba(0.18, 0.32, 0.52, 0.68),
            alpha_mode: AlphaMode::Blend,
            ..default()
        })),
        Transform::from_translation(load_origin),
    ));

    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(20.0, 0.05, 20.0))),
        MeshMaterial3d(materials.add(Color::srgb(0.12, 0.13, 0.14))),
        Transform::from_xyz(0.0, -0.55, 0.0),
    ));

    let hook = to_render_point(snapshot.plan.hook.position_m);
    commands.spawn((
        Mesh3d(meshes.add(Sphere::new(0.16))),
        MeshMaterial3d(materials.add(Color::srgb(0.92, 0.72, 0.12))),
        Transform::from_translation(hook),
    ));

    commands.spawn((
        Mesh3d(meshes.add(Sphere::new(0.12))),
        MeshMaterial3d(materials.add(Color::srgb(0.95, 0.18, 0.14))),
        Transform::from_translation(center_of_gravity),
    ));

    for (point, result) in snapshot
        .plan
        .load
        .lift_points
        .iter()
        .zip(snapshot.analysis.statics.legs.iter())
    {
        let start = to_render_point(point.position_m);

        commands.spawn((
            Mesh3d(meshes.add(Sphere::new(0.12))),
            MeshMaterial3d(materials.add(Color::srgb(0.95, 0.18, 0.14))),
            Transform::from_translation(center_of_gravity),
        ));

        spawn_cylinder_between(
            &mut commands,
            &mut meshes,
            &mut materials,
            start,
            hook,
            0.035,
            Color::srgb(0.82, 0.82, 0.86),
        );

        info!(
            lift_point = %point.name,
            tension_kilonewtons = result.tension.get::<kilonewton>(),
            angle_degrees = result.angle_from_horizontal_rad.to_degrees(),
            "calculated sling leg"
        );
    }

    info!(
        load = %snapshot.plan.load.name,
        relative_force_residual = snapshot.analysis.statics.residuals.relative_force,
        relative_moment_residual = snapshot.analysis.statics.residuals.relative_moment,
        warnings = snapshot.analysis.warnings.len(),
        "lift analysis complete"
    );

    commands.spawn((
        PointLight {
            intensity: 3_000_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 8.0, 6.0),
    ));

    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(9.0, 7.0, 12.0).looking_at(Vec3::new(0.0, 1.5, 0.0), Vec3::Y),
    ));
}

fn to_render_point(point: nalgebra::Point3<f64>) -> Vec3 {
    Vec3::new(point.x as f32, point.y as f32, point.z as f32)
}

fn spawn_cylinder_between(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    start: Vec3,
    end: Vec3,
    radius: f32,
    color: Color,
) {
    let delta = end - start;
    let length = delta.length();
    let midpoint = (start + end) * 0.5;
    let rotation = Quat::from_rotation_arc(Vec3::Y, delta.normalize());

    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(radius, length))),
        MeshMaterial3d(materials.add(color)),
        Transform {
            translation: midpoint,
            rotation,
            ..default()
        },
    ));
}
