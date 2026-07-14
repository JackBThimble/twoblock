//! Typed engineering quantities and SI conversion helpers.

use serde::{Deserialize, Serialize};
pub use uom::si::{
    angle::{degree, radian},
    f64::{Angle, Area, Force, Length, Mass, Pressure, Torque},
    force::{kilonewton, newton, pound_force},
    length::{foot, meter, millimeter},
    mass::{kilogram as kilograms, pound},
    pressure::{kilopascal, megapascal, pascal},
    torque::{kilonewton_meter, newton_meter, pound_force_foot},
};

/// Standard gravity in meters per second squared.
pub const STANDARD_GRAVITY_MPS2: f64 = 9.806_65;

/// A three-dimensional force vector with typed components
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ForceVector3 {
    /// X component.
    pub x: Force,
    /// Y component.
    pub y: Force,
    /// Z component.
    pub z: Force,
}

impl ForceVector3 {
    /// Creates a force vector from SI newton values.
    #[must_use]
    pub fn from_newtons(x: f64, y: f64, z: f64) -> Self {
        Self {
            x: Force::new::<newton>(x),
            y: Force::new::<newton>(y),
            z: Force::new::<newton>(z),
        }
    }

    /// Returns the Euclidean norm.
    #[must_use]
    pub fn norm(self) -> Force {
        let x = self.x.get::<newton>();
        let y = self.y.get::<newton>();
        let z = self.z.get::<newton>();
        Force::new::<newton>((x * x + y * y + z * z).sqrt())
    }
}

/// A three-dimensional moment vector with typed components.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MomentVector3 {
    /// Moment about X.
    pub x: Torque,
    /// Moment about Y.
    pub y: Torque,
    /// Moment about Z.
    pub z: Torque,
}

impl MomentVector3 {
    /// Creates a moment vector from SI newton-meter values.
    #[must_use]
    pub fn from_newton_meters(x: f64, y: f64, z: f64) -> Self {
        Self {
            x: Torque::new::<newton_meter>(x),
            y: Torque::new::<newton_meter>(y),
            z: Torque::new::<newton_meter>(z),
        }
    }

    /// Returns the Euclidean norm.
    #[must_use]
    pub fn norm(self) -> Torque {
        let x = self.x.get::<newton_meter>();
        let y = self.y.get::<newton_meter>();
        let z = self.z.get::<newton_meter>();
        Torque::new::<newton_meter>((x * x + y * y + z * z).sqrt())
    }
}

/// Converts mass to weight using standard gravity.
#[must_use]
pub fn weight_from_mass(mass: Mass) -> Force {
    Force::new::<newton>(mass.get::<kilograms>() * STANDARD_GRAVITY_MPS2)
}

/// Converts a length to its SI scalar representation.
#[must_use]
pub fn meters(length: Length) -> f64 {
    length.get::<meter>()
}
