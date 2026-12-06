# Project rules

- Preserve the shipped point coincidence helper's argument order, shared frame,
  fixed orientation and error behavior. Rust returns typed errors for invalid
  coordinates and overflow. Python returns a three-float tuple or raises
  `ValueError` for those solver errors.
- Keep B-Rep geometry, persistent selections, documents and undo in consumers.
  Assur accepts caller IDs and body-local analytic geometry and returns placements,
  measurements, freedom and diagnostics keyed by caller IDs. Keep adapters and
  fixture generators for other family libraries development-only.
- As the assembly solver lands, verify proper rotations, fixed grounded
  placements, separate linear and angular residuals, deterministic ordering
  and diagnostics, and typed errors for malformed inputs. Distinguish an
  inconclusive solve from a demonstrated conflict. A rejected interactive step
  preserves the last accepted pose for retry.
- Keep the planned `assur-check` measurements independent of solver residuals,
  Jacobians and convergence flags. Include a corrupted candidate that the
  checker must reject. Use analytic fixtures for freedom and blame, and
  finite differences to verify analytic Jacobians.
- Keep Rust 1.85, Python 3.10+ abi3 and a Wasm-capable core. Forbid unsafe code
  in the core and panicking shortcuts on input paths. Check the Rust and
  installed-wheel entry points and add executed native/Wasm parity for the
  canonical assembly reports when those fixtures land.
