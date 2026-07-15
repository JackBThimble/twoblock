//! Human editable, versioned lift-project files and model conversion.

use std::{
    fs, io,
    path::{Path, PathBuf},
};

use model::{EntityId, Hook, LiftPlan, LiftPoint, LoadEnvelope, RigidLoad};
use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};
use thiserror::Error;
use units::{Mass, kilograms};

/// Project-file schema version supported by this build.
pub const CURRENT_SCHEMA_VERSION: u32 = 1;

/// Human-editable persisted lift project.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LiftProject {
    /// Project-file schema version.
    pub schema_version: u32,

    /// User-facing project name.
    pub project_name: String,

    /// Lifted load.
    pub load: ProjectLoad,

    /// Common upper hook or master-link position.
    pub hook: ProjectHook,

    /// User-configurable analysis settings.
    #[serde(default)]
    pub analysis: ProjectAnalysisSettings,
}

/// Persisted load inputs with explicit units in the field names.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectLoad {
    /// User-facing load name.
    pub name: String,
    /// Load mass in kilograms.
    pub mass_kg: f64,
    /// Center of the coarse load envelope in world coordinates, in meters.
    pub reference_origin_m: [f64; 3],
    /// Center of gravity in world coordinates, in meters.
    pub center_of_gravity_m: [f64; 3],
    /// Full X, Y, and Z load-envelope dimensions, in meters.
    pub dimensions_m: [f64; 3],
    /// Lifting attachment points.
    pub lift_points: Vec<ProjectLiftPoint>,
}

/// Persisted lifting-point input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectLiftPoint {
    /// User-facing lifting-point name.
    pub name: String,
    /// World position in meters.
    pub position_m: [f64; 3],
}

/// Persisted common-hook input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectHook {
    /// World position in meters.
    pub position_m: [f64; 3],
}

/// Analysis settings stored with the project.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ProjectAnalysisSettings {
    /// Required minimum sling angle measured upward from horizontal.
    pub minimum_sling_angle_deg: f64,
}

impl Default for ProjectAnalysisSettings {
    fn default() -> Self {
        Self {
            minimum_sling_angle_deg: 60.0,
        }
    }
}

/// Project-file or project-input failure.
#[derive(Debug, Error)]
pub enum ProjectError {
    /// File could not be read.
    #[error("failed to read {path:?}")]
    Read {
        /// File path.
        path: PathBuf,

        /// Underlying I/O error.
        #[source]
        source: io::Error,
    },

    /// File could not be written.
    #[error("failed to write {path:?}")]
    Write {
        /// File path.
        path: PathBuf,

        /// Underlying I/O error.
        #[source]
        source: io::Error,
    },

    /// JSON could not be decoded.
    #[error("invalid project JSON")]
    Decode(#[source] serde_json::Error),

    /// JSON could not be encoded.
    #[error("failed to encode project JSON")]
    Encode(#[source] serde_json::Error),

    /// Project schema is unsupported.
    #[error("unsupported schema version {actual}; this build supports {supported}")]
    UnsupportedSchemaVersion {
        /// Version found in the file.
        actual: u32,

        /// Version supported by this build.
        supported: u32,
    },

    /// A required name is blank.
    #[error("{field} cannot be blank")]
    BlankName {
        /// Invalid field.
        field: &'static str,
    },

    /// Mass is not finite and positive.
    #[error("load.mass_kg must be finite and greater than zero; received {actual}")]
    InvalidMass {
        /// Submitted mass.
        actual: f64,
    },

    /// A coordinate or vector contains a non-finite value.
    #[error("{field} must contain only finite values")]
    NonFiniteVector {
        /// Invalid field.
        field: String,
    },

    /// A load dimension is not finite and positive.
    #[error("load.dimensions_m[{axis}] must be greater than zero; received {actual}")]
    InvalidDimension {
        /// Zero-based dimension index.
        axis: usize,

        /// Submitted dimension.
        actual: f64,
    },

    /// The current vertical slice supports exactly two lift points.
    #[error("the current solver requires exactly two lift points; received {actual}")]
    UnsupportedLiftPointCount {
        /// Submitted lifting-point count.
        actual: usize,
    },

    /// The common hook must be above every lifting point.
    #[error(
        "hook elevation {hook_y} m must be above lift point \
          {point_name} at {point_y} m"
    )]
    HookNotAboveLiftPoint {
        /// Lifting-point name.
        point_name: String,

        /// Hook elevation.
        hook_y: f64,

        /// Lifting-point elevation.
        point_y: f64,
    },

    /// The two lifting points occupy the same location.
    #[error("lift points cannot occupy the same position")]
    DuplicateLiftPoints,

    /// Minimum sling angle is outside its permitted range.
    #[error(
        "analysis.minimum_sling_angle_deg must be greater than 0 \
         and at most 90; received {actual}"
    )]
    InvalidMinimumSlingAngle {
        /// Submitted angle.
        actual: f64,
    },
}

impl LiftProject {
    /// Returns a valid starter project for a two-leg lift.
    #[must_use]
    pub fn two_leg_template() -> Self {
        Self {
            schema_version: CURRENT_SCHEMA_VERSION,
            project_name: "100,000 lb equipment module".to_owned(),

            load: ProjectLoad {
                name: "Equipment module".to_owned(),
                mass_kg: 45_359.237,
                reference_origin_m: [0.0, 1.2, 0.0],
                center_of_gravity_m: [0.5, 1.1, 0.0],
                dimensions_m: [7.5, 2.4, 2.8],
                lift_points: vec![
                    ProjectLiftPoint {
                        name: "West lift lug".to_owned(),
                        position_m: [7.5, 2.4, 2.8],
                    },
                    ProjectLiftPoint {
                        name: "East lift lug".to_owned(),
                        position_m: [2.5, 2.2, 0.0],
                    },
                ],
            },

            hook: ProjectHook {
                position_m: [0.5, 8.0, 0.0],
            },
            analysis: ProjectAnalysisSettings::default(),
        }
    }

    /// Reads and validates a project file.
    ///
    /// # Errors
    ///
    /// Returns [`ProjectError`] for I/O, JSON, schema, or validation failures.
    pub fn read(path: impl AsRef<Path>) -> Result<Self, ProjectError> {
        let path = path.as_ref();

        let source = fs::read_to_string(path).map_err(|source| ProjectError::Read {
            path: path.to_owned(),
            source,
        })?;

        let project: Self = serde_json::from_str(&source).map_err(ProjectError::Decode)?;

        project.validate()?;

        Ok(project)
    }

    /// Writes a validated, pretty-printed project file
    ///
    /// # Errors
    ///
    /// Returns [`ProjectError`] for validation, encoding, or I/O failures.
    pub fn write_pretty(&self, path: impl AsRef<Path>) -> Result<(), ProjectError> {
        self.validate()?;

        let path = path.as_ref();

        let encoded = serde_json::to_string_pretty(self).map_err(ProjectError::Encode)?;

        fs::write(path, format!("{encoded}\n")).map_err(|source| ProjectError::Write {
            path: path.to_owned(),
            source,
        })
    }

    /// Validates persisted project inputs.
    ///
    /// # Errors
    ///
    /// Returns [`ProjectError`] when an input is invalid or unsupported.
    pub fn validate(&self) -> Result<(), ProjectError> {
        self.validate_schema()?;
        self.validate_names()?;
        self.validate_mass()?;
        self.validate_coordinates()?;
        self.validate_dimensions()?;
        self.validate_lift_points()?;
        self.validate_analysis_settings()?;

        Ok(())
    }

    /// Converts the project into the authoritative engineering model.
    ///
    /// # Errors
    ///
    /// Returns [`ProjectError`] when project validation fails.
    pub fn to_lift_plan(&self) -> Result<LiftPlan, ProjectError> {
        self.validate()?;

        let lift_points = self
            .load
            .lift_points
            .iter()
            .map(|input| LiftPoint::new(input.name.clone(), point3(input.position_m)))
            .collect();

        Ok(LiftPlan {
            schema_version: self.schema_version,

            load: RigidLoad {
                id: EntityId::new(),

                name: self.load.name.clone(),

                mass: Mass::new::<kilograms>(self.load.mass_kg),

                reference_origin_m: point3(self.load.reference_origin_m),

                center_of_gravity_m: point3(self.load.center_of_gravity_m),

                envelope: LoadEnvelope::Box {
                    dimensions_m: vector3(self.load.dimensions_m),
                },

                lift_points,
            },

            hook: Hook {
                id: EntityId::new(),
                position_m: point3(self.hook.position_m),
            },
        })
    }

    fn validate_schema(&self) -> Result<(), ProjectError> {
        if self.schema_version != CURRENT_SCHEMA_VERSION {
            return Err(ProjectError::UnsupportedSchemaVersion {
                actual: self.schema_version,
                supported: CURRENT_SCHEMA_VERSION,
            });
        }

        Ok(())
    }

    fn validate_names(&self) -> Result<(), ProjectError> {
        validate_name("project_name", &self.project_name)?;
        validate_name("load.name", &self.load.name)?;

        for point in &self.load.lift_points {
            validate_name("load.lift_points[].name", &point.name)?;
        }

        Ok(())
    }

    fn validate_mass(&self) -> Result<(), ProjectError> {
        if !self.load.mass_kg.is_finite() || self.load.mass_kg <= 0.0 {
            return Err(ProjectError::InvalidMass {
                actual: self.load.mass_kg,
            });
        }

        Ok(())
    }

    fn validate_coordinates(&self) -> Result<(), ProjectError> {
        validate_vector("load.reference_origin_m", self.load.reference_origin_m)?;

        validate_vector("load.center_of_gravity_m", self.load.center_of_gravity_m)?;

        validate_vector("load.dimensions_m", self.load.dimensions_m)?;

        for (index, point) in self.load.lift_points.iter().enumerate() {
            validate_vector(
                &format!("load.lift_points[{index}].position_m"),
                point.position_m,
            )?;
        }

        Ok(())
    }

    fn validate_dimensions(&self) -> Result<(), ProjectError> {
        for (axis, actual) in self.load.dimensions_m.iter().copied().enumerate() {
            if actual <= 0.0 {
                return Err(ProjectError::InvalidDimension { axis, actual });
            }
        }
        Ok(())
    }

    fn validate_lift_points(&self) -> Result<(), ProjectError> {
        if self.load.lift_points.len() != 2 {
            return Err(ProjectError::UnsupportedLiftPointCount {
                actual: self.load.lift_points.len(),
            });
        }

        let first = self.load.lift_points[0].position_m;
        let second = self.load.lift_points[1].position_m;

        if points_are_equal(first, second) {
            return Err(ProjectError::DuplicateLiftPoints);
        }

        for point in &self.load.lift_points {
            if self.hook.position_m[1] <= point.position_m[1] {
                return Err(ProjectError::HookNotAboveLiftPoint {
                    point_name: point.name.clone(),
                    hook_y: self.hook.position_m[1],
                    point_y: point.position_m[1],
                });
            }
        }
        Ok(())
    }

    fn validate_analysis_settings(&self) -> Result<(), ProjectError> {
        let minimum_angle = self.analysis.minimum_sling_angle_deg;

        if !minimum_angle.is_finite() || minimum_angle <= 0.0 || minimum_angle > 90.0 {
            return Err(ProjectError::InvalidMinimumSlingAngle {
                actual: minimum_angle,
            });
        }
        Ok(())
    }
}

fn validate_name(field: &'static str, value: &str) -> Result<(), ProjectError> {
    if value.trim().is_empty() {
        return Err(ProjectError::BlankName { field });
    }

    Ok(())
}

fn validate_vector(field: &str, values: [f64; 3]) -> Result<(), ProjectError> {
    if values.into_iter().any(|value| !value.is_finite()) {
        return Err(ProjectError::NonFiniteVector {
            field: field.to_owned(),
        });
    }

    Ok(())
}

fn points_are_equal(first: [f64; 3], second: [f64; 3]) -> bool {
    const EPSILON: f64 = 1.0e-9;

    first
        .into_iter()
        .zip(second)
        .all(|(left, right)| (left - right).abs() <= EPSILON)
}

fn point3(values: [f64; 3]) -> Point3<f64> {
    Point3::new(values[0], values[1], values[2])
}

fn vector3(values: [f64; 3]) -> Vector3<f64> {
    Vector3::new(values[0], values[1], values[2])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn template_converts_to_authoritative_model() {
        let project = LiftProject::two_leg_template();

        let plan = project.to_lift_plan().unwrap();

        assert_eq!(plan.load.lift_points.len(), 2);
        assert_eq!(plan.load.name, "Equipment module");
    }

    #[test]
    fn rejects_non_positive_mass() {
        let mut project = LiftProject::two_leg_template();

        project.load.mass_kg = 0.0;

        assert!(matches!(
            project.validate(),
            Err(ProjectError::InvalidMass { .. })
        ));
    }

    #[test]
    fn rejects_hook_below_lift_point() {
        let mut project = LiftProject::two_leg_template();

        project.hook.position_m[1] = project.load.lift_points[0].position_m[1];

        assert!(matches!(
            project.validate(),
            Err(ProjectError::HookNotAboveLiftPoint { .. })
        ));
    }

    #[test]
    fn rejects_duplicate_lift_points() {
        let mut project = LiftProject::two_leg_template();

        project.load.lift_points[1].position_m = project.load.lift_points[0].position_m;

        assert!(matches!(
            project.validate(),
            Err(ProjectError::DuplicateLiftPoints)
        ));
    }

    #[test]
    fn project_round_trips_through_json() {
        let original = LiftProject::two_leg_template();

        let json = serde_json::to_string_pretty(&original).unwrap();

        let decoded: LiftProject = serde_json::from_str(&json).unwrap();

        assert_eq!(decoded, original);
    }
}
