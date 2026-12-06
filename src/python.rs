use pyo3::{
    create_exception,
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
};

use crate::{
    Assembly, AxisReference, Body, BodyId, ConcentricMate, FloatingComponentFreedom,
    FrameReference, FreedomReport, InconclusiveReason, Mate, MateId, MateReport, MixedAssembly,
    Placements, PlaneReference, PointReference, Pose, PoseError, Reference, ReferenceId,
    RevoluteMate, ShaftSpinError as SpinError, ShaftSpinRejection, ShaftSpinReport,
    ShaftSpinSession, ShaftSpinSpec, SignedPointPlaneDistanceMate, SliderCrankCoordinate,
    SliderCrankDrive, SliderCrankError as LinkageError, SliderCrankRejection, SliderCrankReport,
    SliderCrankSession, SliderCrankSpec, SliderMate, SolveOptions, SolveReport, Tolerances,
    ValidationError as AssemblyValidationError,
};

create_exception!(
    assur,
    ValidationError,
    PyValueError,
    "Invalid assembly records."
);
create_exception!(
    assur,
    ShaftSpinError,
    PyValueError,
    "Invalid shaft spin input."
);
create_exception!(
    assur,
    ShaftSpinRejected,
    PyRuntimeError,
    "A shaft drive request left the accepted state intact."
);
create_exception!(
    assur,
    SliderCrankError,
    PyValueError,
    "Invalid slider-crank input."
);
create_exception!(
    assur,
    SliderCrankRejected,
    PyRuntimeError,
    "A slider-crank drive request left the accepted state intact."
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
impl FrameReference {
    #[new]
    fn new(id: ReferenceId, body: BodyId, origin: [f64; 3], rotation: [f64; 4]) -> Self {
        Self {
            id,
            body,
            origin,
            rotation,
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
    fn rotation(&self) -> (f64, f64, f64, f64) {
        self.rotation.into()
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
impl RevoluteMate {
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
impl SliderMate {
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

#[pymethods]
impl ShaftSpinSpec {
    #[new]
    fn new(
        concentric_mate: MateId,
        shoulder_mate: MateId,
        bore_direction: [f64; 3],
        shaft_direction: [f64; 3],
    ) -> Self {
        Self {
            concentric_mate,
            shoulder_mate,
            bore_direction,
            shaft_direction,
        }
    }

    #[getter]
    fn concentric_mate(&self) -> MateId {
        self.concentric_mate
    }

    #[getter]
    fn shoulder_mate(&self) -> MateId {
        self.shoulder_mate
    }

    #[getter]
    fn bore_direction(&self) -> (f64, f64, f64) {
        self.bore_direction.into()
    }

    #[getter]
    fn shaft_direction(&self) -> (f64, f64, f64) {
        self.shaft_direction.into()
    }
}

/// Drive a seated shaft about the bore of its grounded housing.
#[pyclass(name = "ShaftSpinSession", module = "assur")]
struct PyShaftSpinSession {
    session: ShaftSpinSession,
}

#[pymethods]
impl PyShaftSpinSession {
    #[new]
    fn new(py: Python<'_>, assembly: &MixedAssembly, spec: &ShaftSpinSpec) -> PyResult<Self> {
        match py.detach(|| ShaftSpinSession::new(assembly, *spec)) {
            Ok(session) => Ok(Self { session }),
            Err(error) => Err(spin_error(py, error)?),
        }
    }

    /// Return a snapshot of the last accepted state.
    fn report(&self) -> ShaftSpinReport {
        self.session.report().clone()
    }

    /// Drive to a principal angle in radians along the nearest arc.
    #[pyo3(signature = (angle, *, max_iterations=None))]
    fn drive_to(
        &mut self,
        py: Python<'_>,
        angle: f64,
        max_iterations: Option<usize>,
    ) -> PyResult<ShaftSpinReport> {
        match py.detach(|| {
            self.session
                .drive_to(angle, solve_options(max_iterations))
                .cloned()
        }) {
            Ok(report) => Ok(report),
            Err(error) => Err(spin_error(py, error)?),
        }
    }

    /// Clear the drive at the accepted placements.
    fn release(&mut self) -> ShaftSpinReport {
        self.session.release().clone()
    }
}

#[pymethods]
impl SliderCrankSpec {
    #[new]
    fn new(
        crank_mate: MateId,
        slider_mate: MateId,
        ground_direction: [f64; 3],
        crank_direction: [f64; 3],
    ) -> Self {
        Self {
            crank_mate,
            slider_mate,
            ground_direction,
            crank_direction,
        }
    }

    #[getter]
    fn crank_mate(&self) -> MateId {
        self.crank_mate
    }

    #[getter]
    fn slider_mate(&self) -> MateId {
        self.slider_mate
    }

    #[getter]
    fn ground_direction(&self) -> (f64, f64, f64) {
        self.ground_direction.into()
    }

    #[getter]
    fn crank_direction(&self) -> (f64, f64, f64) {
        self.crank_direction.into()
    }
}

/// Drive an inline planar linkage with a grounded crank and slider.
#[pyclass(name = "SliderCrankSession", module = "assur")]
struct PySliderCrankSession {
    session: SliderCrankSession,
}

#[pymethods]
impl PySliderCrankSession {
    #[new]
    fn new(py: Python<'_>, assembly: &MixedAssembly, spec: &SliderCrankSpec) -> PyResult<Self> {
        match py.detach(|| SliderCrankSession::new(assembly, *spec)) {
            Ok(session) => Ok(Self { session }),
            Err(error) => Err(slider_crank_error(py, error)?),
        }
    }

    /// Return a snapshot of the last accepted state.
    fn report(&self) -> SliderCrankReport {
        self.session.report().clone()
    }

    /// Drive to a principal crank angle in radians along the nearest arc.
    #[pyo3(signature = (angle, *, max_iterations=None))]
    fn drive_crank_to(
        &mut self,
        py: Python<'_>,
        angle: f64,
        max_iterations: Option<usize>,
    ) -> PyResult<SliderCrankReport> {
        match py.detach(|| {
            self.session
                .drive_crank_to(angle, solve_options(max_iterations))
                .cloned()
        }) {
            Ok(report) => Ok(report),
            Err(error) => Err(slider_crank_error(py, error)?),
        }
    }

    /// Drive to a position in caller length units on the current regular interval.
    #[pyo3(signature = (position, *, max_iterations=None))]
    fn drive_slider_to(
        &mut self,
        py: Python<'_>,
        position: f64,
        max_iterations: Option<usize>,
    ) -> PyResult<SliderCrankReport> {
        match py.detach(|| {
            self.session
                .drive_slider_to(position, solve_options(max_iterations))
                .cloned()
        }) {
            Ok(report) => Ok(report),
            Err(error) => Err(slider_crank_error(py, error)?),
        }
    }

    /// Clear the drive at the accepted placements.
    fn release(&mut self) -> SliderCrankReport {
        self.session.release().clone()
    }
}

#[pyclass(name = "SolveOutcome", eq, frozen, module = "assur")]
#[derive(Clone, Copy, PartialEq)]
enum PySolveOutcome {
    Satisfied,
    Inconclusive,
    Conflict,
}

#[pyclass(name = "SolveReport", frozen, get_all, module = "assur")]
struct PySolveReport {
    outcome: PySolveOutcome,
    reason: Option<InconclusiveReason>,
    conflict_mates: Option<(MateId, MateId)>,
    redundant_mates: std::collections::BTreeMap<MateId, MateId>,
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
        NonFiniteFrameOrigin { reference } => {
            ("nonfinite_frame_origin", None, Some(reference), None, None)
        }
        InvalidFrameRotation { reference, error } => (
            "invalid_frame_rotation",
            None,
            Some(reference),
            None,
            Some(error),
        ),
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

fn spin_error(py: Python<'_>, error: SpinError) -> PyResult<PyErr> {
    use SpinError::*;
    let exception = match error {
        InvalidAssembly(error) => return validation_error(py, error),
        Rejected(reason) => {
            let exception = ShaftSpinRejected::new_err(error.to_string());
            exception.value(py).setattr("reason", reason)?;
            return Ok(exception);
        }
        _ => ShaftSpinError::new_err(error.to_string()),
    };
    let instance = exception.value(py);
    for name in [
        "mate",
        "body",
        "reference",
        "bodies",
        "bore",
        "plane",
        "count",
        "rank",
    ] {
        instance.setattr(name, py.None())?;
    }
    let kind = match error {
        MissingMate { mate } => {
            instance.setattr("mate", mate)?;
            "missing_mate"
        }
        ExpectedConcentricMate { mate } => {
            instance.setattr("mate", mate)?;
            "expected_concentric_mate"
        }
        ExpectedShoulderMate { mate } => {
            instance.setattr("mate", mate)?;
            "expected_shoulder_mate"
        }
        UnsupportedBodyCount { count } => {
            instance.setattr("count", count)?;
            "unsupported_body_count"
        }
        UnsupportedMateCount { count } => {
            instance.setattr("count", count)?;
            "unsupported_mate_count"
        }
        InvalidGrounding { bodies: [a, b] } => {
            instance.setattr("bodies", (a, b))?;
            "invalid_grounding"
        }
        InvalidMateTopology {
            mate,
            bodies: [a, b],
        } => {
            instance.setattr("mate", mate)?;
            instance.setattr("bodies", (a, b))?;
            "invalid_mate_topology"
        }
        NonparallelShoulder { bore, plane } => {
            instance.setattr("bore", bore)?;
            instance.setattr("plane", plane)?;
            "nonparallel_shoulder"
        }
        InvalidRegistration { body, reference } => {
            instance.setattr("body", body)?;
            instance.setattr("reference", reference)?;
            "invalid_registration"
        }
        UnsatisfiedStart { mate } => {
            instance.setattr("mate", mate)?;
            "unsatisfied_start"
        }
        IrregularStart { rank } => {
            instance.setattr("rank", rank)?;
            "irregular_start"
        }
        InvalidTarget => "invalid_target",
        InvalidAssembly(_) | Rejected(_) => return Ok(exception),
    };
    instance.setattr("kind", kind)?;
    Ok(exception)
}

fn slider_crank_error(py: Python<'_>, error: LinkageError) -> PyResult<PyErr> {
    use LinkageError::*;
    let exception = match error {
        InvalidAssembly(error) => return validation_error(py, error),
        Rejected(reason) => {
            let exception = SliderCrankRejected::new_err(error.to_string());
            exception.value(py).setattr("reason", reason)?;
            return Ok(exception);
        }
        _ => SliderCrankError::new_err(error.to_string()),
    };
    let instance = exception.value(py);
    for name in [
        "mate",
        "body",
        "reference",
        "bodies",
        "references",
        "count",
        "rank",
    ] {
        instance.setattr(name, py.None())?;
    }
    let kind = match error {
        MissingMate { mate } => {
            instance.setattr("mate", mate)?;
            "missing_mate"
        }
        ExpectedRevoluteMate { mate } => {
            instance.setattr("mate", mate)?;
            "expected_revolute_mate"
        }
        ExpectedSliderMate { mate } => {
            instance.setattr("mate", mate)?;
            "expected_slider_mate"
        }
        UnsupportedBodyCount { count } => {
            instance.setattr("count", count)?;
            "unsupported_body_count"
        }
        UnsupportedMateCount { count } => {
            instance.setattr("count", count)?;
            "unsupported_mate_count"
        }
        InvalidGrounding { count } => {
            instance.setattr("count", count)?;
            "invalid_grounding"
        }
        InvalidMateTopology {
            mate,
            bodies: [a, b],
        } => {
            instance.setattr("mate", mate)?;
            instance.setattr("bodies", (a, b))?;
            "invalid_mate_topology"
        }
        UnsupportedJointGeometry {
            mate,
            references: [a, b],
        } => {
            instance.setattr("mate", mate)?;
            instance.setattr("references", (a, b))?;
            "unsupported_joint_geometry"
        }
        InvalidRegistration { body, reference } => {
            instance.setattr("body", body)?;
            instance.setattr("reference", reference)?;
            "invalid_registration"
        }
        UnsatisfiedStart { mate } => {
            instance.setattr("mate", mate)?;
            "unsatisfied_start"
        }
        IrregularStart { rank } => {
            instance.setattr("rank", rank)?;
            "irregular_start"
        }
        UnresolvedStartBranch { mate } => {
            instance.setattr("mate", mate)?;
            "unresolved_start_branch"
        }
        InvalidTarget => "invalid_target",
        InvalidAssembly(_) | Rejected(_) => return Ok(exception),
    };
    instance.setattr("kind", kind)?;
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
    let options = solve_options(max_iterations);
    solve_report(py, py.detach(|| crate::solve(assembly, options)))
}

/// Solve concentric, signed point-to-plane, revolute and slider mates from authored poses.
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
    let options = solve_options(max_iterations);
    solve_report(py, py.detach(|| crate::solve_mixed(assembly, options)))
}

fn solve_options(max_iterations: Option<usize>) -> SolveOptions {
    max_iterations.map_or_else(SolveOptions::default, |max_iterations| SolveOptions {
        max_iterations,
    })
}

fn solve_report(
    py: Python<'_>,
    report: Result<SolveReport, AssemblyValidationError>,
) -> PyResult<PySolveReport> {
    let report = match report {
        Ok(report) => report,
        Err(error) => return Err(validation_error(py, error)?),
    };
    let (outcome, reason, conflict_mates) = match report.outcome {
        crate::SolveOutcome::Satisfied => (PySolveOutcome::Satisfied, None, None),
        crate::SolveOutcome::Conflict([first, second]) => {
            (PySolveOutcome::Conflict, None, Some((first, second)))
        }
        crate::SolveOutcome::Inconclusive(reason) => {
            (PySolveOutcome::Inconclusive, Some(reason), None)
        }
    };
    Ok(PySolveReport {
        outcome,
        reason,
        conflict_mates,
        redundant_mates: report.redundant_mates,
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
    module.add_class::<FrameReference>()?;
    module.add_class::<ConcentricMate>()?;
    module.add_class::<SignedPointPlaneDistanceMate>()?;
    module.add_class::<RevoluteMate>()?;
    module.add_class::<SliderMate>()?;
    module.add_class::<Tolerances>()?;
    module.add_class::<Assembly>()?;
    module.add_class::<MixedAssembly>()?;
    module.add_class::<PySolveOutcome>()?;
    module.add_class::<InconclusiveReason>()?;
    module.add_class::<PySolveReport>()?;
    module.add_class::<MateReport>()?;
    module.add_class::<FreedomReport>()?;
    module.add_class::<FloatingComponentFreedom>()?;
    module.add_class::<PoseError>()?;
    module.add_class::<ShaftSpinSpec>()?;
    module.add_class::<PyShaftSpinSession>()?;
    module.add_class::<ShaftSpinReport>()?;
    module.add_class::<ShaftSpinRejection>()?;
    module.add_class::<SliderCrankSpec>()?;
    module.add_class::<PySliderCrankSession>()?;
    module.add_class::<SliderCrankReport>()?;
    module.add_class::<SliderCrankDrive>()?;
    module.add_class::<SliderCrankCoordinate>()?;
    module.add_class::<SliderCrankRejection>()?;
    let py = module.py();
    module.add("ValidationError", py.get_type::<ValidationError>())?;
    module.add("ShaftSpinError", py.get_type::<ShaftSpinError>())?;
    module.add("ShaftSpinRejected", py.get_type::<ShaftSpinRejected>())?;
    module.add("SliderCrankError", py.get_type::<SliderCrankError>())?;
    module.add("SliderCrankRejected", py.get_type::<SliderCrankRejected>())
}
