use pyo3::{create_exception, exceptions::PyValueError, prelude::*};

use crate::{
    Assembly, AxisReference, Body, BodyId, ConcentricMate, FreedomReport, InconclusiveReason, Mate,
    MateId, MateReport, MixedAssembly, Placements, PlaneReference, PointReference, Pose, PoseError,
    Reference, ReferenceId, SignedPointPlaneDistanceMate, SolveOptions, SolveReport, Tolerances,
    ValidationError as AssemblyValidationError,
};

create_exception!(
    assur,
    ValidationError,
    PyValueError,
    "Invalid assembly records."
);

/// Return the translation that moves `moving` to `fixed` with its rotation held.
///
/// Both points use the same coordinate system and units.
#[pyfunction]
fn coincident_point_translation(fixed: [f64; 3], moving: [f64; 3]) -> PyResult<(f64, f64, f64)> {
    let [x, y, z] = crate::coincident_point_translation(fixed, moving)
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
    Ok((x, y, z))
}

#[pymethods]
impl Pose {
    #[new]
    fn new(translation: [f64; 3], rotation: [f64; 4]) -> Self {
        Self {
            translation,
            rotation,
        }
    }

    #[getter]
    fn translation(&self) -> (f64, f64, f64) {
        self.translation.into()
    }

    #[getter]
    fn rotation(&self) -> (f64, f64, f64, f64) {
        self.rotation.into()
    }
}

#[pymethods]
impl Body {
    #[new]
    fn new(id: BodyId, pose: &Pose, grounded: bool) -> Self {
        Self {
            id,
            pose: *pose,
            grounded,
        }
    }
}

#[pymethods]
impl AxisReference {
    #[new]
    fn new(id: ReferenceId, body: BodyId, origin: [f64; 3], direction: [f64; 3]) -> Self {
        Self {
            id,
            body,
            origin,
            direction,
        }
    }

    #[getter]
    fn id(&self) -> ReferenceId {
        self.id
    }

    #[getter]
    fn body(&self) -> BodyId {
        self.body
    }

    #[getter]
    fn origin(&self) -> (f64, f64, f64) {
        self.origin.into()
    }

    #[getter]
    fn direction(&self) -> (f64, f64, f64) {
        self.direction.into()
    }
}

#[pymethods]
impl PointReference {
    #[new]
    fn new(id: ReferenceId, body: BodyId, point: [f64; 3]) -> Self {
        Self { id, body, point }
    }

    #[getter]
    fn id(&self) -> ReferenceId {
        self.id
    }

    #[getter]
    fn body(&self) -> BodyId {
        self.body
    }

    #[getter]
    fn point(&self) -> (f64, f64, f64) {
        self.point.into()
    }
}

#[pymethods]
impl PlaneReference {
    #[new]
    fn new(id: ReferenceId, body: BodyId, origin: [f64; 3], normal: [f64; 3]) -> Self {
        Self {
            id,
            body,
            origin,
            normal,
        }
    }

    #[getter]
    fn id(&self) -> ReferenceId {
        self.id
    }

    #[getter]
    fn body(&self) -> BodyId {
        self.body
    }

    #[getter]
    fn origin(&self) -> (f64, f64, f64) {
        self.origin.into()
    }

    #[getter]
    fn normal(&self) -> (f64, f64, f64) {
        self.normal.into()
    }
}

#[pymethods]
impl ConcentricMate {
    #[new]
    fn new(id: MateId, reference_a: ReferenceId, reference_b: ReferenceId) -> Self {
        Self {
            id,
            reference_a,
            reference_b,
        }
    }
}

#[pymethods]
impl SignedPointPlaneDistanceMate {
    #[new]
    fn new(id: MateId, plane: ReferenceId, point: ReferenceId, distance: f64) -> Self {
        Self {
            id,
            plane,
            point,
            distance,
        }
    }
}

#[pymethods]
impl Tolerances {
    #[new]
    fn new(linear: f64, angular: f64) -> Self {
        Self { linear, angular }
    }
}

#[pymethods]
impl Assembly {
    #[new]
    fn new(
        bodies: Vec<Py<Body>>,
        references: Vec<Py<AxisReference>>,
        mates: Vec<Py<ConcentricMate>>,
        tolerances: &Tolerances,
    ) -> Self {
        Self {
            bodies: bodies.into_iter().map(|body| *body.get()).collect(),
            references: references
                .into_iter()
                .map(|reference| *reference.get())
                .collect(),
            mates: mates.into_iter().map(|mate| *mate.get()).collect(),
            tolerances: *tolerances,
        }
    }
}

#[pymethods]
impl MixedAssembly {
    #[new]
    fn new(
        bodies: Vec<Py<Body>>,
        references: Vec<Reference>,
        mates: Vec<Mate>,
        tolerances: &Tolerances,
    ) -> Self {
        Self {
            bodies: bodies.into_iter().map(|body| *body.get()).collect(),
            references,
            mates,
            tolerances: *tolerances,
        }
    }
}

#[pyclass(name = "SolveOutcome", eq, frozen, module = "assur")]
#[derive(Clone, Copy, PartialEq)]
enum PySolveOutcome {
    Satisfied,
    Inconclusive,
}

#[pyclass(name = "SolveReport", frozen, get_all, module = "assur")]
struct PySolveReport {
    outcome: PySolveOutcome,
    reason: Option<InconclusiveReason>,
    placements: Placements,
    mates: Vec<MateReport>,
    freedom: Option<FreedomReport>,
}

fn validation_error(py: Python<'_>, error: AssemblyValidationError) -> PyResult<PyErr> {
    use AssemblyValidationError::*;
    let (kind, body, reference, mate, pose_error) = match error {
        InvalidLinearTolerance => ("invalid_linear_tolerance", None, None, None, None),
        InvalidAngularTolerance => ("invalid_angular_tolerance", None, None, None, None),
        DuplicateBody { body } => ("duplicate_body", Some(body), None, None, None),
        InvalidPose { body, error } => ("invalid_pose", Some(body), None, None, Some(error)),
        DuplicateReference { reference } => {
            ("duplicate_reference", None, Some(reference), None, None)
        }
        MissingBody { reference, body } => {
            ("missing_body", Some(body), Some(reference), None, None)
        }
        NonFiniteAxisOrigin { reference } => {
            ("nonfinite_axis_origin", None, Some(reference), None, None)
        }
        NonFiniteAxisDirection { reference } => (
            "nonfinite_axis_direction",
            None,
            Some(reference),
            None,
            None,
        ),
        ZeroAxisDirection { reference } => {
            ("zero_axis_direction", None, Some(reference), None, None)
        }
        NonFinitePoint { reference } => ("nonfinite_point", None, Some(reference), None, None),
        NonFinitePlaneOrigin { reference } => {
            ("nonfinite_plane_origin", None, Some(reference), None, None)
        }
        NonFinitePlaneNormal { reference } => {
            ("nonfinite_plane_normal", None, Some(reference), None, None)
        }
        ZeroPlaneNormal { reference } => ("zero_plane_normal", None, Some(reference), None, None),
        NonFiniteDistance { mate } => ("nonfinite_distance", None, None, Some(mate), None),
        WrongReferenceKind {
            mate, reference, ..
        } => (
            "wrong_reference_kind",
            None,
            Some(reference),
            Some(mate),
            None,
        ),
        DuplicateMate { mate } => ("duplicate_mate", None, None, Some(mate), None),
        MissingReference { mate, reference } => {
            ("missing_reference", None, Some(reference), Some(mate), None)
        }
    };
    let exception = ValidationError::new_err(error.to_string());
    let instance = exception.value(py);
    instance.setattr("kind", kind)?;
    instance.setattr("body", body)?;
    instance.setattr("reference", reference)?;
    instance.setattr("mate", mate)?;
    instance.setattr("pose_error", pose_error)?;
    Ok(exception)
}

/// Solve same-sense concentric mates from their authored poses.
///
/// The trial budget includes rejected updates. A zero budget measures the
/// authored poses and returns them directly. Invalid assemblies raise
/// `ValidationError`. An inconclusive solve returns its last accepted poses.
#[pyfunction]
#[pyo3(signature = (assembly, *, max_iterations=None))]
fn solve(
    py: Python<'_>,
    assembly: &Assembly,
    max_iterations: Option<usize>,
) -> PyResult<PySolveReport> {
    let options = max_iterations.map_or_else(SolveOptions::default, |max_iterations| {
        SolveOptions { max_iterations }
    });
    solve_report(py, py.detach(|| crate::solve(assembly, options)))
}

/// Solve concentric and signed point-to-plane mates from their authored poses.
///
/// The trial budget includes rejected updates. A zero budget measures the
/// authored poses and returns them directly. Invalid assemblies raise
/// `ValidationError`. A point-to-plane report gives signed linear error
/// in assembly units and has no angular deviation.
#[pyfunction]
#[pyo3(signature = (assembly, *, max_iterations=None))]
fn solve_mixed(
    py: Python<'_>,
    assembly: &MixedAssembly,
    max_iterations: Option<usize>,
) -> PyResult<PySolveReport> {
    let options = max_iterations.map_or_else(SolveOptions::default, |max_iterations| {
        SolveOptions { max_iterations }
    });
    solve_report(py, py.detach(|| crate::solve_mixed(assembly, options)))
}

fn solve_report(
    py: Python<'_>,
    report: Result<SolveReport, AssemblyValidationError>,
) -> PyResult<PySolveReport> {
    let report = match report {
        Ok(report) => report,
        Err(error) => return Err(validation_error(py, error)?),
    };
    let (outcome, reason) = match report.outcome {
        crate::SolveOutcome::Satisfied => (PySolveOutcome::Satisfied, None),
        crate::SolveOutcome::Inconclusive(reason) => (PySolveOutcome::Inconclusive, Some(reason)),
    };
    Ok(PySolveReport {
        outcome,
        reason,
        placements: report.placements,
        mates: report.mates,
        freedom: report.freedom,
    })
}

/// Rigid-body assembly constraints for CAD and kinematics.
#[pymodule]
fn assur(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_function(wrap_pyfunction!(coincident_point_translation, module)?)?;
    module.add_function(wrap_pyfunction!(solve, module)?)?;
    module.add_function(wrap_pyfunction!(solve_mixed, module)?)?;
    module.add_class::<Pose>()?;
    module.add_class::<Body>()?;
    module.add_class::<AxisReference>()?;
    module.add_class::<PlaneReference>()?;
    module.add_class::<PointReference>()?;
    module.add_class::<ConcentricMate>()?;
    module.add_class::<SignedPointPlaneDistanceMate>()?;
    module.add_class::<Tolerances>()?;
    module.add_class::<Assembly>()?;
    module.add_class::<MixedAssembly>()?;
    module.add_class::<PySolveOutcome>()?;
    module.add_class::<InconclusiveReason>()?;
    module.add_class::<PySolveReport>()?;
    module.add_class::<MateReport>()?;
    module.add_class::<FreedomReport>()?;
    module.add_class::<PoseError>()?;
    module.add("ValidationError", module.py().get_type::<ValidationError>())
}
