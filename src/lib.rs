//! Rigid-body assembly constraints for CAD and kinematics.

#![forbid(unsafe_code)]

use std::{error::Error, fmt};

mod concentric;
#[cfg(test)]
extern crate self as assur;
#[cfg(test)]
#[path = "../tests/fixtures/concentric.rs"]
mod fixture;

mod geometry;
mod joint;
mod model;
mod shoulder;
mod solve;
mod spin;

pub use model::{
    Assembly, AxisReference, Body, BodyId, ConcentricMate, FrameReference, Mate, MateId,
    MixedAssembly, Placements, PlaneReference, PointReference, Pose, PoseError, Reference,
    ReferenceId, ReferenceKind, RevoluteMate, SignedPointPlaneDistanceMate, SliderMate, Tolerances,
    ValidationError,
};
pub use solve::{
    FloatingComponentFreedom, FreedomReport, InconclusiveReason, MateReport, RevoluteChainBound,
    RevoluteChainDrive, RevoluteChainError, RevoluteChainJoint, RevoluteChainLimits,
    RevoluteChainReport, RevoluteChainRequest, RevoluteChainSession, RevoluteChainStop,
    RevoluteChainTravel, ShaftSpinError, ShaftSpinRejection, ShaftSpinReport, ShaftSpinSession,
    ShaftSpinSpec, SliderCrankCoordinate, SliderCrankDrive, SliderCrankError, SliderCrankRejection,
    SliderCrankReport, SliderCrankSession, SliderCrankSpec, SolveOptions, SolveOutcome,
    SolveReport, evaluate_revolute_chain, solve, solve_mixed,
};

#[cfg(feature = "python")]
mod python;

/// Why a point coincidence could not be solved.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoincidentPointsError {
    /// An input coordinate was NaN or infinite.
    NonFinitePoint,
    /// The difference between two finite coordinates overflowed.
    NonFiniteTranslation,
}

impl fmt::Display for CoincidentPointsError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let message = match self {
            Self::NonFinitePoint => "point coordinates must be finite",
            Self::NonFiniteTranslation => "the required translation is out of range",
        };
        formatter.write_str(message)
    }
}

impl Error for CoincidentPointsError {}

/// Return the translation that moves `moving` to `fixed` with its rotation held.
///
/// Both points use the same coordinate system and units. Apply the result to
/// the moving body's placement in that coordinate system.
///
/// # Errors
///
/// Returns an error if an input coordinate is non-finite or the translation
/// overflows.
///
/// ```
/// let translation = assur::coincident_point_translation([5.0, 0.0, 2.0], [1.0, 3.0, 2.0])?;
/// assert_eq!(translation, [4.0, -3.0, 0.0]);
/// # Ok::<(), assur::CoincidentPointsError>(())
/// ```
pub fn coincident_point_translation(
    fixed: [f64; 3],
    moving: [f64; 3],
) -> Result<[f64; 3], CoincidentPointsError> {
    if !fixed.into_iter().chain(moving).all(f64::is_finite) {
        return Err(CoincidentPointsError::NonFinitePoint);
    }

    let translation = std::array::from_fn(|axis| fixed[axis] - moving[axis]);
    if !translation.into_iter().all(f64::is_finite) {
        return Err(CoincidentPointsError::NonFiniteTranslation);
    }
    Ok(translation)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_nonfinite_coordinates_and_overflow() {
        assert_eq!(
            coincident_point_translation([0.0; 3], [f64::NAN; 3]),
            Err(CoincidentPointsError::NonFinitePoint)
        );
        assert_eq!(
            coincident_point_translation([f64::MAX; 3], [-f64::MAX; 3]),
            Err(CoincidentPointsError::NonFiniteTranslation)
        );
    }
}
