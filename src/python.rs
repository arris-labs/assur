use pyo3::{exceptions::PyValueError, prelude::*};

/// Return the translation that moves `moving` to `fixed` with its rotation held.
///
/// Both points use the same coordinate system and units.
#[pyfunction]
fn coincident_point_translation(fixed: [f64; 3], moving: [f64; 3]) -> PyResult<(f64, f64, f64)> {
    let [x, y, z] = crate::coincident_point_translation(fixed, moving)
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
    Ok((x, y, z))
}

/// Rigid-body assembly constraints for CAD and kinematics.
#[pymodule]
fn assur(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_function(wrap_pyfunction!(coincident_point_translation, module)?)
}
