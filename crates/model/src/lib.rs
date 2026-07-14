//! Serialize domain model for lift-planning inputs

use nalgebra::Point3;
use serde::{Deserialize, Serialize};
use units::{Mass, kilograms};
use uuid::Uuid;

/// Stable identifier for an engineering entity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct EntityId(Uuid);

impl EntityId {
    /// Creates a new random entity identifier.
    #[must_use]
    pub fn new() -> Self {
        Self(Uuid::new_v4())
    }
}

impl Default for EntityId {
    fn default() -> Self {
        Self::new()
    }
}

/// A lifting attachment point expressed in engineering-world coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LiftPoint {
    /// Stable identifier.
    pub id: EntityId,
    /// Human-readable name.
    pub name: String,
    /// Position in engineering-world meters for this analysis pose.
    pub position_m: Point3<f64>,
}

impl LiftPoint {
    /// Creates a lift point.
    #[must_use]
    pub fn new(name: impl Into<String>, position_m: Point3<f64>) -> Self {
        Self {
            id: EntityId::new(),
            name: name.into(),
            position_m,
        }
    }
}

/// Simple geometry envelope used by render and clearance adapters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum LoadEnvelope {
    /// Axis-aligned box dimensions in meters before applying load orientation.
    Box {
        /// Full X, Y, and Z dimensions.
        dimensions_m: nalgebra::Vector3<f64>,
    },
}

impl LoadEnvelope {
    /// Returns full bounding dimensions in meters.
    #[must_use]
    pub fn bounding_dimensions_m(&self) -> nalgebra::Vector3<f64> {
        match self {
            Self::Box { dimensions_m } => *dimensions_m,
        }
    }
}

/// A rigid lifted object.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidLoad {
    /// Stable identifier.
    pub id: EntityId,
    /// Human-readable name.
    pub name: String,
    /// Load mass.
    pub mass: Mass,
    /// Reference origin used to position the load geometry.
    pub reference_origin_m: Point3<f64>,
    /// Center of gravity in engineering-world meters.
    pub center_of_gravity_m: Point3<f64>,
    /// Coarse geometry envelope. Detailed meshes remain adapter-owned assets.
    pub envelope: LoadEnvelope,
    /// Available lifting attachment points.
    pub lift_points: Vec<LiftPoint>,
}

/// A common crane-hook or master-link position.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Hook {
    /// Stable identifier.
    pub id: EntityId,
    /// Hook position in engineering-world meters for this analysis pose.
    pub position_m: Point3<f64>,
}

/// Complete input for one static analysis pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LiftPlan {
    /// Schema version for persisted-data migrations.
    pub schema_version: u32,
    /// Lifted rigid body.
    pub load: RigidLoad,
    /// Common hook position in the same engineering-world frame.
    pub hook: Hook,
}

impl LiftPlan {
    /// Creates the deterministic demonstration plan used by tests and the app.
    #[must_use]
    pub fn demo_two_leg() -> Self {
        Self {
            schema_version: 1,
            load: RigidLoad {
                id: EntityId::new(),
                name: "10,000 kg demonstration load".to_owned(),
                mass: Mass::new::<kilograms>(10_000.0),
                reference_origin_m: Point3::new(0.0, 0.0, 0.0),
                center_of_gravity_m: Point3::new(0.0, 0.0, 0.0),
                envelope: LoadEnvelope::Box {
                    dimensions_m: nalgebra::Vector3::new(5.0, 1.0, 2.0),
                },
                lift_points: vec![
                    LiftPoint::new("Left lug", Point3::new(-2.0, 0.5, 0.0)),
                    LiftPoint::new("Right lug", Point3::new(2.0, 0.5, 0.0)),
                ],
            },
            hook: Hook {
                id: EntityId::new(),
                position_m: Point3::new(0.0, 4.5, 0.0),
            },
        }
    }
}
