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
    /// User-facing project name.
    pub project_name: String,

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
    pub fn new(project_name: String, plan: LiftPlan, analysis: LiftAnalysis) -> Self {
        Self {
            snapshot: LiftSceneSnapshot {
                project_name,
                plan,
                analysis,
            },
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
    let maximum_dimension = dimensions.x.max(dimensions.y).max(dimensions.z).max(1.0) as f32;

    let marker_radius = (maximum_dimension * 0.025).clamp(0.05, 0.25);

    let sling_radius = (maximum_dimension * 0.006).clamp(0.015, 0.08);

    let load_origin = to_render_point(snapshot.plan.load.reference_origin_m);

    let center_of_gravity = to_render_point(snapshot.plan.load.center_of_gravity_m);

    let hook = to_render_point(snapshot.plan.hook.position_m);

    spawn_load(
        &mut commands,
        &mut meshes,
        &mut materials,
        dimensions,
        load_origin,
    );

    spawn_ground(
        &mut commands,
        &mut meshes,
        &mut materials,
        dimensions,
        load_origin,
        marker_radius,
        maximum_dimension,
    );

    spawn_marker(
        &mut commands,
        &mut meshes,
        &mut materials,
        hook,
        marker_radius * 1.25,
        Color::srgb(0.02, 0.72, 0.12),
    );

    spawn_marker(
        &mut commands,
        &mut meshes,
        &mut materials,
        center_of_gravity,
        marker_radius,
        Color::srgb(0.95, 0.18, 0.14),
    );

    for (point, result) in snapshot
        .plan
        .load
        .lift_points
        .iter()
        .zip(snapshot.analysis.statics.legs.iter())
    {
        let lift_point = to_render_point(point.position_m);

        spawn_marker(
            &mut commands,
            &mut meshes,
            &mut materials,
            lift_point,
            marker_radius,
            Color::srgb(0.18, 0.85, 0.30),
        );

        spawn_cylinder_between(
            &mut commands,
            &mut meshes,
            &mut materials,
            lift_point,
            hook,
            sling_radius,
            Color::srgb(0.82, 0.82, 0.86),
        );

        info!(
            lift_point = %point.name,
            tension_kilonewtons = result.tension.get::<kilonewton>(),
            angle_degrees =
            result.angle_from_horizontal_rad.to_degrees(),
            sling_length_meters = result.length.get::<units::meter>(),
            "calculated sling leg"
        );
    }

    spawn_lighting_and_camera(&mut commands, load_origin, hook, maximum_dimension);

    info!(
        project = %snapshot.project_name,
        load = %snapshot.plan.load.name,
        status = ?snapshot.analysis.status,
        load_weight_kilonewtons =
            snapshot
                .analysis
                .statics
                .load_weight
                .get::<kilonewton>(),
            relative_force_residual = snapshot
                .analysis
                .statics
                .residuals
                .relative_force,
            relatie_moment_residual = snapshot
                .analysis
                .statics
                .residuals
                .relative_moment,
            warnings = snapshot.analysis.warnings.len(),
            "lift analysis complete"
    );
}

fn spawn_load(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    dimensions: nalgebra::Vector3<f64>,
    position: Vec3,
) {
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
        Transform::from_translation(position),
    ));
}

fn spawn_ground(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    dimensions: nalgebra::Vector3<f64>,
    load_origin: Vec3,
    marker_radius: f32,
    maximum_dimension: f32,
) {
    let ground_size = (maximum_dimension * 4.0).max(20.0);

    let ground_y = load_origin.y - dimensions.y as f32 / 2.0 - marker_radius;

    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(ground_size, 0.05, ground_size))),
        MeshMaterial3d(materials.add(Color::srgb(0.12, 0.13, 0.14))),
        Transform::from_xyz(load_origin.x, ground_y, load_origin.z),
    ));
}

fn spawn_marker(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    position: Vec3,
    radius: f32,
    color: Color,
) {
    commands.spawn((
        Mesh3d(meshes.add(Sphere::new(radius))),
        MeshMaterial3d(materials.add(color)),
        Transform::from_translation(position),
    ));
}

fn spawn_lighting_and_camera(
    commands: &mut Commands,
    load_origin: Vec3,
    hook: Vec3,
    maximum_dimension: f32,
) {
    let load_to_hook_span = (hook - load_origin).length();

    let scene_span = load_to_hook_span.max(maximum_dimension);

    let focus = (load_origin + hook) * 0.5;

    let camera_offset = Vec3::new(scene_span * 1.35, scene_span * 0.90, scene_span * 1.55);

    commands.spawn((
        PointLight {
            intensity: 3_000_000.0,

            shadow_maps_enabled: true,

            range: scene_span * 8.0,

            ..default()
        },
        Transform::from_translation(focus + Vec3::new(scene_span, scene_span * 1.5, scene_span)),
    ));

    commands.spawn((
        Camera3d::default(),
        Transform::from_translation(focus + camera_offset).looking_at(focus, Vec3::Y),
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
