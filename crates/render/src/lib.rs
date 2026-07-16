//! Bevy rendering adapter for immutable engineering model and analysis data.

#![allow(
    clippy::cast_possible_truncation,
    clippy::too_many_arguments,
    clippy::too_many_lines
)]

use analysis::{AnalysisStatus, AnalysisWarning, LiftAnalysis};
use bevy::{
    input::mouse::{AccumulatedMouseMotion, MouseWheel},
    prelude::*,
    text::{FontSize, TextColor, TextFont},
};
use model::LiftPlan;
use units::{kilograms, kilonewton, meter};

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
            .insert_resource(ClearColor(Color::srgb(0.028, 0.032, 0.036)))
            .add_systems(Startup, setup_scene)
            .add_systems(Update, orbit_camera);
    }
}

#[derive(Component)]
struct OrbitCamera {
    focus: Vec3,
    radius: f32,
    minimum_radius: f32,
    maximum_radius: f32,
    yaw: f32,
    pitch: f32,
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    snapshot: Res<LiftSceneSnapshot>,
) {
    commands.insert_resource(GlobalAmbientLight {
        color: Color::srgb(0.78, 0.86, 0.92),
        brightness: 220.0,
        ..default()
    });

    let dimensions = snapshot.plan.load.envelope.bounding_dimensions_m();
    let maximum_dimension = dimensions.x.max(dimensions.y).max(dimensions.z).max(1.0) as f32;

    let marker_radius = (maximum_dimension * 0.025).clamp(0.06, 0.25);
    let sling_radius = (maximum_dimension * 0.006).clamp(0.015, 0.08);

    let load_origin = to_render_point(snapshot.plan.load.reference_origin_m);
    let center_of_gravity = to_render_point(snapshot.plan.load.center_of_gravity_m);
    let hook = to_render_point(snapshot.plan.hook.position_m);
    let scene_span = (hook - load_origin)
        .length()
        .max(maximum_dimension)
        .max(8.0);
    let ground_y = load_origin.y - dimensions.y as f32 / 2.0 - marker_radius;

    spawn_ground(
        &mut commands,
        &mut meshes,
        &mut materials,
        load_origin,
        ground_y,
        scene_span,
    );
    spawn_mobile_crane(
        &mut commands,
        &mut meshes,
        &mut materials,
        load_origin,
        hook,
        ground_y,
        scene_span,
    );
    spawn_bull_rigging_frame(
        &mut commands,
        &mut meshes,
        &mut materials,
        &snapshot.plan,
        dimensions,
        load_origin,
        hook,
        ground_y,
        scene_span,
    );
    spawn_lift_path(
        &mut commands,
        &mut meshes,
        &mut materials,
        dimensions,
        load_origin,
        hook,
        scene_span,
    );
    spawn_load(
        &mut commands,
        &mut meshes,
        &mut materials,
        dimensions,
        load_origin,
    );

    spawn_marker(
        &mut commands,
        &mut meshes,
        &mut materials,
        hook,
        marker_radius * 1.45,
        Color::srgb(0.16, 0.90, 0.35),
    );

    spawn_marker(
        &mut commands,
        &mut meshes,
        &mut materials,
        center_of_gravity,
        marker_radius * 1.15,
        Color::srgb(1.0, 0.30, 0.22),
    );

    for (point, result) in snapshot
        .plan
        .load
        .lift_points
        .iter()
        .zip(snapshot.analysis.statics.legs.iter())
    {
        let lift_point = to_render_point(point.position_m);
        let leg_color = sling_color(result.angle_from_horizontal_rad.to_degrees());

        spawn_marker(
            &mut commands,
            &mut meshes,
            &mut materials,
            lift_point,
            marker_radius,
            Color::srgb(0.16, 0.80, 0.36),
        );

        spawn_cylinder_between(
            &mut commands,
            &mut meshes,
            &mut materials,
            lift_point,
            hook,
            sling_radius,
            leg_color,
        );

        info!(
            lift_point = %point.name,
            tension_kilonewtons = result.tension.get::<kilonewton>(),
            angle_degrees =
            result.angle_from_horizontal_rad.to_degrees(),
            sling_length_meters = result.length.get::<meter>(),
            "calculated sling leg"
        );
    }

    spawn_lighting_and_camera(&mut commands, load_origin, hook, scene_span);
    spawn_planner_ui(&mut commands, &snapshot);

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
        relative_moment_residual = snapshot
            .analysis
            .statics
            .residuals
            .relative_moment,
        warnings = snapshot.analysis.warnings.len(),
        "lift analysis complete"
    );
}

fn spawn_ground(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    load_origin: Vec3,
    ground_y: f32,
    scene_span: f32,
) {
    let ground_size = (scene_span * 4.0).max(28.0);
    let grid_step = ground_size / 16.0;
    let grid_half = ground_size / 2.0;

    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(ground_size, 0.05, ground_size),
        Vec3::new(load_origin.x, ground_y, load_origin.z),
        Color::srgb(0.085, 0.095, 0.100),
        false,
    );

    for index in 0..=16 {
        let offset = -grid_half + index as f32 * grid_step;
        let line_color = if index == 8 {
            Color::srgb(0.22, 0.28, 0.30)
        } else {
            Color::srgb(0.13, 0.16, 0.17)
        };

        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(ground_size, 0.012, 0.024),
            Vec3::new(load_origin.x, ground_y + 0.04, load_origin.z + offset),
            line_color,
            false,
        );
        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(0.024, 0.012, ground_size),
            Vec3::new(load_origin.x + offset, ground_y + 0.04, load_origin.z),
            line_color,
            false,
        );
    }

    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(scene_span * 2.10, 0.035, scene_span * 0.34),
        Vec3::new(
            load_origin.x + scene_span * 0.35,
            ground_y + 0.07,
            load_origin.z - scene_span * 0.33,
        ),
        Color::srgba(0.95, 0.58, 0.18, 0.22),
        true,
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
            base_color: Color::srgba(0.15, 0.31, 0.44, 0.78),
            alpha_mode: AlphaMode::Blend,
            perceptual_roughness: 0.74,
            metallic: 0.10,
            ..default()
        })),
        Transform::from_translation(position),
    ));

    let outline_y = dimensions.y as f32 / 2.0 + 0.04;
    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(dimensions.x as f32, 0.04, dimensions.z as f32),
        position + Vec3::Y * outline_y,
        Color::srgb(0.36, 0.70, 0.88),
        false,
    );
}

fn spawn_mobile_crane(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    load_origin: Vec3,
    hook: Vec3,
    ground_y: f32,
    scene_span: f32,
) {
    let crane_origin = Vec3::new(
        load_origin.x - scene_span * 0.92,
        ground_y + 0.14,
        load_origin.z + scene_span * 0.52,
    );
    let mat_color = Color::srgb(0.33, 0.27, 0.17);
    let track_color = Color::srgb(0.055, 0.065, 0.070);
    let body_color = Color::srgb(0.92, 0.66, 0.16);
    let boom_color = Color::srgb(0.96, 0.74, 0.20);

    for side in [-1.0, 1.0] {
        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(scene_span * 0.66, 0.08, scene_span * 0.16),
            crane_origin + Vec3::new(0.0, -0.09, side * scene_span * 0.20),
            mat_color,
            false,
        );
        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(scene_span * 0.56, 0.18, scene_span * 0.10),
            crane_origin + Vec3::new(0.0, 0.05, side * scene_span * 0.20),
            track_color,
            false,
        );
    }

    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(scene_span * 0.34, 0.22, scene_span * 0.30),
        crane_origin + Vec3::new(0.02, 0.26, 0.0),
        body_color,
        false,
    );
    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(scene_span * 0.20, 0.20, scene_span * 0.34),
        crane_origin + Vec3::new(-scene_span * 0.26, 0.28, 0.0),
        Color::srgb(0.08, 0.09, 0.09),
        false,
    );

    let boom_heel = crane_origin + Vec3::new(scene_span * 0.11, 0.46, 0.0);
    let boom_tip = hook + Vec3::new(0.0, scene_span * 0.10, 0.0);

    spawn_cylinder_between(
        commands,
        meshes,
        materials,
        boom_heel,
        boom_tip,
        (scene_span * 0.018).clamp(0.06, 0.18),
        boom_color,
    );
    spawn_cylinder_between(
        commands,
        meshes,
        materials,
        boom_tip,
        hook,
        (scene_span * 0.004).clamp(0.012, 0.040),
        Color::srgb(0.78, 0.82, 0.84),
    );
}

fn spawn_bull_rigging_frame(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    plan: &LiftPlan,
    dimensions: nalgebra::Vector3<f64>,
    load_origin: Vec3,
    hook: Vec3,
    ground_y: f32,
    scene_span: f32,
) {
    let gantry_z = load_origin.z - scene_span * 0.72;
    let top_y = hook.y + scene_span * 0.10;
    let half_width = (dimensions.x as f32 * 0.5 + scene_span * 0.14).max(2.5);
    let leg_height = top_y - ground_y;
    let steel = Color::srgb(0.33, 0.42, 0.46);
    let chain = Color::srgb(0.88, 0.54, 0.16);

    for side in [-1.0, 1.0] {
        let x = load_origin.x + side * half_width;
        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(0.18, leg_height, 0.18),
            Vec3::new(x, ground_y + leg_height / 2.0, gantry_z),
            steel,
            false,
        );
        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(scene_span * 0.24, 0.07, scene_span * 0.22),
            Vec3::new(x, ground_y + 0.04, gantry_z),
            Color::srgb(0.29, 0.24, 0.15),
            false,
        );
    }

    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(half_width * 2.15, 0.20, 0.24),
        Vec3::new(load_origin.x, top_y, gantry_z),
        steel,
        false,
    );

    for point in &plan.load.lift_points {
        let lift_point = to_render_point(point.position_m);
        let clamp = Vec3::new(lift_point.x, top_y - 0.18, gantry_z);

        spawn_box(
            commands,
            meshes,
            materials,
            Vec3::new(0.34, 0.18, 0.28),
            clamp,
            Color::srgb(0.10, 0.12, 0.13),
            false,
        );
        spawn_cylinder_between(
            commands,
            meshes,
            materials,
            clamp,
            lift_point,
            (scene_span * 0.004).clamp(0.012, 0.040),
            chain,
        );
    }
}

fn spawn_lift_path(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    dimensions: nalgebra::Vector3<f64>,
    load_origin: Vec3,
    hook: Vec3,
    scene_span: f32,
) {
    let clearance_y = hook.y + scene_span * 0.24;
    let path_points = [
        hook,
        Vec3::new(hook.x, clearance_y, hook.z),
        Vec3::new(
            load_origin.x + scene_span * 0.34,
            clearance_y,
            load_origin.z - scene_span * 0.34,
        ),
        Vec3::new(
            load_origin.x + scene_span * 0.78,
            hook.y + scene_span * 0.08,
            load_origin.z - scene_span * 0.34,
        ),
    ];

    for pair in path_points.windows(2) {
        spawn_cylinder_between(
            commands,
            meshes,
            materials,
            pair[0],
            pair[1],
            (scene_span * 0.006).clamp(0.025, 0.075),
            Color::srgb(0.16, 0.78, 0.92),
        );
    }

    for (index, point) in path_points.iter().enumerate() {
        let color = if index == 0 {
            Color::srgb(0.15, 0.90, 0.35)
        } else if index == path_points.len() - 1 {
            Color::srgb(1.0, 0.57, 0.17)
        } else {
            Color::srgb(0.20, 0.68, 0.95)
        };

        spawn_marker(
            commands,
            meshes,
            materials,
            *point,
            (scene_span * 0.018).clamp(0.08, 0.18),
            color,
        );
    }

    let setdown_offset = path_points[path_points.len() - 1] - hook;
    let setdown_load = load_origin + setdown_offset;
    spawn_box(
        commands,
        meshes,
        materials,
        Vec3::new(
            dimensions.x as f32,
            dimensions.y as f32,
            dimensions.z as f32,
        ),
        setdown_load,
        Color::srgba(0.18, 0.48, 0.54, 0.24),
        true,
    );
}

fn spawn_lighting_and_camera(
    commands: &mut Commands,
    load_origin: Vec3,
    hook: Vec3,
    scene_span: f32,
) {
    let focus = (load_origin + hook) * 0.5;

    commands.spawn((
        DirectionalLight {
            illuminance: 16_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(-0.7, 1.0, 0.35).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    commands.spawn((
        PointLight {
            intensity: 2_600_000.0,
            shadow_maps_enabled: true,
            range: scene_span * 9.0,
            ..default()
        },
        Transform::from_translation(focus + Vec3::new(scene_span, scene_span * 1.6, scene_span)),
    ));

    let yaw = -0.76;
    let pitch = -0.44;
    let radius = scene_span * 2.45;
    let rotation = Quat::from_euler(EulerRot::YXZ, yaw, pitch, 0.0);
    let mut transform = Transform::from_translation(focus + rotation * Vec3::new(0.0, 0.0, radius));
    transform.look_at(focus, Vec3::Y);

    commands.spawn((
        Camera3d::default(),
        transform,
        OrbitCamera {
            focus,
            radius,
            minimum_radius: scene_span * 0.70,
            maximum_radius: scene_span * 4.80,
            yaw,
            pitch,
        },
    ));
}

fn orbit_camera(
    mut camera_query: Query<(&mut Transform, &mut OrbitCamera), With<Camera3d>>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mut mouse_wheel_reader: MessageReader<MouseWheel>,
) {
    let Ok((mut transform, mut controller)) = camera_query.single_mut() else {
        return;
    };

    if mouse_buttons.pressed(MouseButton::Right) || mouse_buttons.pressed(MouseButton::Middle) {
        let delta = mouse_motion.delta;
        controller.yaw -= delta.x * 0.004;
        controller.pitch = (controller.pitch - delta.y * 0.003).clamp(-1.22, 0.82);
    }

    let scroll_delta = mouse_wheel_reader.read().map(|wheel| wheel.y).sum::<f32>();

    if scroll_delta.abs() > f32::EPSILON {
        controller.radius *= 1.0 - scroll_delta * 0.08;
        controller.radius = controller
            .radius
            .clamp(controller.minimum_radius, controller.maximum_radius);
    }

    let rotation = Quat::from_euler(EulerRot::YXZ, controller.yaw, controller.pitch, 0.0);
    transform.translation = controller.focus + rotation * Vec3::new(0.0, 0.0, controller.radius);
    transform.look_at(controller.focus, Vec3::Y);
}

fn spawn_planner_ui(commands: &mut Commands, snapshot: &LiftSceneSnapshot) {
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            width: percent(100),
            height: percent(100),
            padding: UiRect::all(px(14)),
            flex_direction: FlexDirection::Column,
            row_gap: px(10),
            ..default()
        })
        .with_children(|root| {
            spawn_top_bar(root, snapshot);

            root.spawn(Node {
                flex_grow: 1.0,
                width: percent(100),
                flex_direction: FlexDirection::Row,
                flex_wrap: FlexWrap::Wrap,
                column_gap: px(12),
                row_gap: px(10),
                justify_content: JustifyContent::SpaceBetween,
                align_items: AlignItems::Stretch,
                ..default()
            })
            .with_children(|body| {
                spawn_left_panel(body, snapshot);
                body.spawn(Node {
                    flex_grow: 1.0,
                    min_width: px(40),
                    ..default()
                });
                spawn_right_panel(body, snapshot);
            });

            spawn_bottom_timeline(root, snapshot);
        });
}

fn spawn_top_bar(parent: &mut ChildSpawnerCommands, snapshot: &LiftSceneSnapshot) {
    parent
        .spawn((
            Node {
                width: percent(100),
                min_height: px(64),
                padding: UiRect::axes(px(16), px(10)),
                border: UiRect::all(px(1)),
                border_radius: BorderRadius::all(px(8)),
                flex_direction: FlexDirection::Row,
                column_gap: px(18),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::SpaceBetween,
                ..default()
            },
            BackgroundColor(panel_color()),
            BorderColor::all(panel_border_color()),
        ))
        .with_children(|bar| {
            bar.spawn(Node {
                flex_direction: FlexDirection::Column,
                row_gap: px(2),
                ..default()
            })
            .with_children(|title| {
                spawn_text(title, "2BLOCK LIFT PLAN", 11.0, muted_text_color());
                spawn_text(title, &snapshot.project_name, 22.0, primary_text_color());
            });

            bar.spawn(Node {
                flex_direction: FlexDirection::Row,
                column_gap: px(8),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::Center,
                flex_wrap: FlexWrap::Wrap,
                ..default()
            })
            .with_children(|tabs| {
                for tab in ["3D Plan", "Rigging", "Crane", "Path", "Ground", "Reports"] {
                    spawn_tab(tabs, tab, tab == "3D Plan");
                }
            });

            spawn_status_pill(bar, snapshot.analysis.status);
        });
}

fn spawn_left_panel(parent: &mut ChildSpawnerCommands, snapshot: &LiftSceneSnapshot) {
    parent.spawn(panel_node()).with_children(|panel| {
        spawn_panel_heading(panel, "Equipment Stack");
        spawn_label_value(panel, "Load", &snapshot.plan.load.name);
        spawn_label_value(
            panel,
            "Mass",
            &format!("{:.0} kg", snapshot.plan.load.mass.get::<kilograms>()),
        );
        spawn_label_value(
            panel,
            "Weight",
            &format!(
                "{:.1} kN",
                snapshot.analysis.statics.load_weight.get::<kilonewton>()
            ),
        );

        panel
            .spawn(Node {
                flex_direction: FlexDirection::Row,
                flex_wrap: FlexWrap::Wrap,
                column_gap: px(6),
                row_gap: px(6),
                margin: UiRect::top(px(8)),
                ..default()
            })
            .with_children(|chips| {
                for item in [
                    "Crawler",
                    "Hydraulic",
                    "RT/AT",
                    "Tower",
                    "Gantry",
                    "Chainfall",
                    "Beam clamp",
                    "Synthetic sling",
                    "Wire rope",
                    "Chain",
                    "Shackle",
                    "Spreader",
                    "Hook block",
                    "Mats",
                    "Soil",
                ] {
                    spawn_chip(chips, item);
                }
            });

        spawn_panel_heading(panel, "Active Rigging");
        let maximum_tension_kn = snapshot
            .analysis
            .statics
            .legs
            .iter()
            .map(|leg| leg.tension.get::<kilonewton>())
            .fold(1.0_f64, f64::max);

        for (point, leg) in snapshot
            .plan
            .load
            .lift_points
            .iter()
            .zip(&snapshot.analysis.statics.legs)
        {
            let tension_kn = leg.tension.get::<kilonewton>();
            let angle_deg = leg.angle_from_horizontal_rad.to_degrees();
            spawn_sling_row(
                panel,
                &point.name,
                tension_kn,
                maximum_tension_kn,
                angle_deg,
                leg.length.get::<meter>(),
            );
        }
    });
}

fn spawn_right_panel(parent: &mut ChildSpawnerCommands, snapshot: &LiftSceneSnapshot) {
    parent.spawn(panel_node()).with_children(|panel| {
        spawn_panel_heading(panel, "Failure Watch");
        spawn_watch_row(
            panel,
            "Equilibrium",
            &format!(
                "force {:.1e}, moment {:.1e}",
                snapshot.analysis.statics.residuals.relative_force,
                snapshot.analysis.statics.residuals.relative_moment
            ),
            Color::srgb(0.20, 0.86, 0.42),
        );

        let sling_status = sling_status_text(&snapshot.analysis);
        spawn_watch_row(
            panel,
            "Sling angle",
            &sling_status,
            status_color(snapshot.analysis.status),
        );
        spawn_watch_row(
            panel,
            "Hardware WLL",
            "catalog not assigned",
            Color::srgb(0.95, 0.67, 0.23),
        );
        spawn_watch_row(
            panel,
            "Crane chart",
            "configuration pending",
            Color::srgb(0.95, 0.67, 0.23),
        );
        spawn_watch_row(
            panel,
            "Line pull",
            "reeving pending",
            Color::srgb(0.95, 0.67, 0.23),
        );
        spawn_watch_row(
            panel,
            "Mats/ground",
            "bearing model pending",
            Color::srgb(0.95, 0.67, 0.23),
        );
        spawn_watch_row(
            panel,
            "Path clearance",
            "concept path shown",
            Color::srgb(0.35, 0.72, 0.95),
        );

        spawn_panel_heading(panel, "Crane Setup");
        spawn_label_value(panel, "Mode", "single hook concept");
        spawn_label_value(
            panel,
            "Hook X/Y/Z",
            &format_point(snapshot.plan.hook.position_m),
        );
        spawn_label_value(panel, "Load chart", "interpolation roadmap");
        spawn_label_value(panel, "Ground type", "unassigned");
    });
}

fn spawn_bottom_timeline(parent: &mut ChildSpawnerCommands, snapshot: &LiftSceneSnapshot) {
    parent
        .spawn((
            Node {
                width: percent(100),
                min_height: px(96),
                padding: UiRect::axes(px(14), px(10)),
                border: UiRect::all(px(1)),
                border_radius: BorderRadius::all(px(8)),
                flex_direction: FlexDirection::Row,
                flex_wrap: FlexWrap::Wrap,
                align_items: AlignItems::Stretch,
                justify_content: JustifyContent::SpaceBetween,
                column_gap: px(10),
                row_gap: px(8),
                ..default()
            },
            BackgroundColor(panel_color()),
            BorderColor::all(panel_border_color()),
        ))
        .with_children(|timeline| {
            for (phase, detail, color) in [
                (
                    "1 Pick",
                    "static pose solved",
                    Color::srgb(0.20, 0.86, 0.42),
                ),
                (
                    "2 Hoist",
                    "clearance envelope",
                    Color::srgb(0.35, 0.72, 0.95),
                ),
                ("3 Travel", "route corridor", Color::srgb(0.35, 0.72, 0.95)),
                ("4 Set", "ghost load target", Color::srgb(1.0, 0.57, 0.17)),
            ] {
                spawn_path_phase(timeline, phase, detail, color);
            }

            timeline
                .spawn(Node {
                    min_width: px(170),
                    flex_grow: 1.0,
                    padding: UiRect::all(px(10)),
                    flex_direction: FlexDirection::Column,
                    justify_content: JustifyContent::Center,
                    row_gap: px(4),
                    ..default()
                })
                .with_children(|summary| {
                    spawn_text(summary, "Governing Static Result", 11.0, muted_text_color());
                    spawn_text(
                        summary,
                        &format!(
                            "{:.1} kN max leg tension",
                            snapshot
                                .analysis
                                .statics
                                .legs
                                .iter()
                                .map(|leg| leg.tension.get::<kilonewton>())
                                .fold(0.0_f64, f64::max)
                        ),
                        18.0,
                        primary_text_color(),
                    );
                });
        });
}

fn spawn_panel_heading(parent: &mut ChildSpawnerCommands, label: &str) {
    parent
        .spawn(Node {
            margin: UiRect::top(px(8)),
            padding: UiRect::bottom(px(4)),
            ..default()
        })
        .with_children(|row| {
            spawn_text(row, label, 12.0, Color::srgb(0.63, 0.74, 0.80));
        });
}

fn spawn_label_value(parent: &mut ChildSpawnerCommands, label: &str, value: &str) {
    parent
        .spawn(Node {
            width: percent(100),
            min_height: px(25),
            flex_direction: FlexDirection::Row,
            align_items: AlignItems::Center,
            justify_content: JustifyContent::SpaceBetween,
            column_gap: px(8),
            ..default()
        })
        .with_children(|row| {
            spawn_text(row, label, 11.0, muted_text_color());
            spawn_text(row, value, 12.0, primary_text_color());
        });
}

fn spawn_sling_row(
    parent: &mut ChildSpawnerCommands,
    name: &str,
    tension_kn: f64,
    maximum_tension_kn: f64,
    angle_deg: f64,
    length_m: f64,
) {
    let row_color = sling_color(angle_deg);
    let share = (tension_kn / maximum_tension_kn.max(1.0) * 100.0).clamp(8.0, 100.0) as f32;

    parent
        .spawn(Node {
            width: percent(100),
            padding: UiRect::axes(px(9), px(7)),
            flex_direction: FlexDirection::Column,
            row_gap: px(6),
            ..default()
        })
        .with_children(|row| {
            row.spawn(Node {
                width: percent(100),
                flex_direction: FlexDirection::Row,
                justify_content: JustifyContent::SpaceBetween,
                column_gap: px(8),
                ..default()
            })
            .with_children(|header| {
                spawn_text(header, name, 12.0, primary_text_color());
                spawn_text(
                    header,
                    &format!("{tension_kn:.1} kN"),
                    12.0,
                    primary_text_color(),
                );
            });
            spawn_text(
                row,
                &format!("{angle_deg:.1} deg / {length_m:.2} m / WLL pending"),
                10.0,
                muted_text_color(),
            );
            spawn_bar(row, share, row_color);
        });
}

fn spawn_watch_row(parent: &mut ChildSpawnerCommands, label: &str, value: &str, indicator: Color) {
    parent
        .spawn(Node {
            width: percent(100),
            min_height: px(34),
            flex_direction: FlexDirection::Row,
            align_items: AlignItems::Center,
            justify_content: JustifyContent::SpaceBetween,
            column_gap: px(10),
            ..default()
        })
        .with_children(|row| {
            row.spawn((
                Node {
                    width: px(8),
                    height: px(8),
                    border_radius: BorderRadius::all(px(8)),
                    ..default()
                },
                BackgroundColor(indicator),
            ));
            row.spawn(Node {
                flex_grow: 1.0,
                flex_direction: FlexDirection::Column,
                row_gap: px(1),
                ..default()
            })
            .with_children(|text| {
                spawn_text(text, label, 12.0, primary_text_color());
                spawn_text(text, value, 10.0, muted_text_color());
            });
        });
}

fn spawn_path_phase(parent: &mut ChildSpawnerCommands, phase: &str, detail: &str, color: Color) {
    parent
        .spawn(Node {
            min_width: px(136),
            flex_grow: 1.0,
            padding: UiRect::all(px(10)),
            flex_direction: FlexDirection::Column,
            justify_content: JustifyContent::Center,
            row_gap: px(6),
            ..default()
        })
        .with_children(|phase_node| {
            phase_node.spawn((
                Node {
                    width: percent(100),
                    height: px(4),
                    border_radius: BorderRadius::all(px(4)),
                    ..default()
                },
                BackgroundColor(color),
            ));
            spawn_text(phase_node, phase, 15.0, primary_text_color());
            spawn_text(phase_node, detail, 10.0, muted_text_color());
        });
}

fn spawn_status_pill(parent: &mut ChildSpawnerCommands, status: AnalysisStatus) {
    let (label, color) = match status {
        AnalysisStatus::Pass => ("SOLVED", Color::srgb(0.20, 0.86, 0.42)),
        AnalysisStatus::Warning => ("WARNINGS", Color::srgb(1.0, 0.57, 0.17)),
    };

    parent
        .spawn((
            Node {
                min_width: px(104),
                padding: UiRect::axes(px(12), px(8)),
                border: UiRect::all(px(1)),
                border_radius: BorderRadius::all(px(8)),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::Center,
                ..default()
            },
            BackgroundColor(Color::srgba(0.02, 0.05, 0.05, 0.78)),
            BorderColor::all(color),
        ))
        .with_children(|pill| {
            spawn_text(pill, label, 13.0, color);
        });
}

fn spawn_tab(parent: &mut ChildSpawnerCommands, label: &str, active: bool) {
    let background = if active {
        Color::srgba(0.16, 0.42, 0.50, 0.90)
    } else {
        Color::srgba(0.10, 0.13, 0.15, 0.72)
    };
    let color = if active {
        Color::srgb(0.88, 0.97, 1.0)
    } else {
        muted_text_color()
    };

    parent
        .spawn((
            Node {
                padding: UiRect::axes(px(10), px(7)),
                border_radius: BorderRadius::all(px(7)),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::Center,
                ..default()
            },
            BackgroundColor(background),
        ))
        .with_children(|tab| {
            spawn_text(tab, label, 12.0, color);
        });
}

fn spawn_chip(parent: &mut ChildSpawnerCommands, label: &str) {
    parent
        .spawn((
            Node {
                padding: UiRect::axes(px(8), px(5)),
                border: UiRect::all(px(1)),
                border_radius: BorderRadius::all(px(7)),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::Center,
                ..default()
            },
            BackgroundColor(Color::srgba(0.09, 0.12, 0.13, 0.86)),
            BorderColor::all(Color::srgba(0.35, 0.49, 0.52, 0.45)),
        ))
        .with_children(|chip| {
            spawn_text(chip, label, 10.0, primary_text_color());
        });
}

fn spawn_bar(parent: &mut ChildSpawnerCommands, percent_full: f32, color: Color) {
    parent
        .spawn((
            Node {
                width: percent(100),
                height: px(5),
                border_radius: BorderRadius::all(px(4)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.03, 0.04, 0.045, 0.90)),
        ))
        .with_children(|bar| {
            bar.spawn((
                Node {
                    width: percent(percent_full),
                    height: percent(100),
                    border_radius: BorderRadius::all(px(4)),
                    ..default()
                },
                BackgroundColor(color),
            ));
        });
}

fn spawn_text(parent: &mut ChildSpawnerCommands, text: &str, size: f32, color: Color) {
    parent.spawn((
        Text::new(text.to_owned()),
        TextFont::from_font_size(FontSize::Px(size)),
        TextColor(color),
    ));
}

fn panel_node() -> (Node, BackgroundColor, BorderColor) {
    (
        Node {
            width: Val::Vw(23.0),
            min_width: px(164),
            max_width: px(330),
            padding: UiRect::all(px(12)),
            border: UiRect::all(px(1)),
            border_radius: BorderRadius::all(px(8)),
            flex_direction: FlexDirection::Column,
            row_gap: px(6),
            overflow: Overflow::clip(),
            ..default()
        },
        BackgroundColor(panel_color()),
        BorderColor::all(panel_border_color()),
    )
}

fn spawn_box(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    size: Vec3,
    position: Vec3,
    color: Color,
    transparent: bool,
) {
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(size.x, size.y, size.z))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: color,
            alpha_mode: if transparent {
                AlphaMode::Blend
            } else {
                AlphaMode::Opaque
            },
            perceptual_roughness: 0.78,
            ..default()
        })),
        Transform::from_translation(position),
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
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: color,
            perceptual_roughness: 0.42,
            ..default()
        })),
        Transform::from_translation(position),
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

    if length <= f32::EPSILON {
        return;
    }

    let midpoint = (start + end) * 0.5;
    let rotation = Quat::from_rotation_arc(Vec3::Y, delta.normalize());

    commands.spawn((
        Mesh3d(meshes.add(Cylinder::new(radius, length))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: color,
            perceptual_roughness: 0.56,
            ..default()
        })),
        Transform {
            translation: midpoint,
            rotation,
            ..default()
        },
    ));
}

fn sling_color(angle_deg: f64) -> Color {
    if angle_deg < 45.0 {
        Color::srgb(1.0, 0.25, 0.18)
    } else if angle_deg < 60.0 {
        Color::srgb(1.0, 0.57, 0.17)
    } else {
        Color::srgb(0.78, 0.84, 0.86)
    }
}

fn status_color(status: AnalysisStatus) -> Color {
    match status {
        AnalysisStatus::Pass => Color::srgb(0.20, 0.86, 0.42),
        AnalysisStatus::Warning => Color::srgb(1.0, 0.57, 0.17),
    }
}

fn sling_status_text(analysis: &LiftAnalysis) -> String {
    let angle_warnings = analysis
        .warnings
        .iter()
        .map(|warning| match warning {
            AnalysisWarning::SlingAngleBelowMinimum {
                leg_index,
                actual_deg,
                minimum_deg,
            } => format!(
                "leg {} {:.1} < {:.1} deg",
                leg_index + 1,
                actual_deg,
                minimum_deg
            ),
        })
        .collect::<Vec<_>>();

    if angle_warnings.is_empty() {
        "all legs above minimum".to_owned()
    } else {
        angle_warnings.join(", ")
    }
}

fn format_point(point: nalgebra::Point3<f64>) -> String {
    format!("{:.2}, {:.2}, {:.2} m", point.x, point.y, point.z)
}

fn panel_color() -> Color {
    Color::srgba(0.045, 0.060, 0.066, 0.88)
}

fn panel_border_color() -> Color {
    Color::srgba(0.30, 0.44, 0.48, 0.35)
}

fn primary_text_color() -> Color {
    Color::srgb(0.92, 0.96, 0.96)
}

fn muted_text_color() -> Color {
    Color::srgb(0.56, 0.66, 0.68)
}
