# Changelog

## Unreleased

## 0.2.0

The fixed-orientation point coincidence helper from 0.1.0 retains its
signature and behavior in Rust and Python. The Rust migration notes below
apply to callers using development snapshots of the assembly API.

- Added Rust assembly records for rigid poses, directed axis references and
  same-sense concentric mates, with typed input validation.
- Added Rust batch solving for concentric mates with geometric measurements,
  local freedom at satisfied poses and a typed inconclusive outcome.
- Added the independent Rust `assur-check` workspace crate for verifying
  candidate placements and measuring concentric mates by caller ID.
- Exposed the concentric batch solver in Python with typed assembly records,
  solve reports and validation errors.
- Added body-local point and directed plane references, signed point-to-plane
  distance mates and `MixedAssembly` in Rust and Python. Use `solve_mixed` to
  seat a shaft while retaining its spin freedom. The Rust `assur-check` crate
  independently measures mixed candidates with `check_mixed`.
- Added Rust `ValidationError` variants for malformed point and plane
  geometry, non-finite targets and wrong endpoint kinds. Update exhaustive
  matches to handle these variants.
- Added `ShaftSpinSession` in Rust and Python to drive a seated shaft to a
  signed angle and release it at the driven pose. Rejected steps report
  their reason and preserve the last accepted pose for retry.
- Added duplicate shoulder attribution and proven shoulder conflict pairs
  to Rust and Python mixed solve reports. Update exhaustive Rust
  `SolveOutcome` matches for `Conflict` and provide `redundant_mates` in
  Rust `SolveReport` struct literals.
- Added `FreedomReport.floating_components` in Rust and Python. Each entry
  lists the component's body IDs and reports common rigid and internal DoF.
  Supply `floating_components` in Rust `FreedomReport` struct literals.
- Added `FrameReference`, `RevoluteMate` and `SliderMate` to Rust and Python
  for mixed batch solves, with independent measurements in the Rust checker.
  The checker also recovers finite axis-mate measurements when intermediate
  rotation arithmetic overflows.
  Update exhaustive Rust matches for `Reference::Frame`,
  `ReferenceKind::Frame`, `Mate::Revolute`, `Mate::Slider`,
  `ValidationError::NonFiniteFrameOrigin` and `ValidationError::InvalidFrameRotation`.
  Python's `MixedAssembly` reference and mate unions include the new records.
- Added `SliderCrankSession` in Rust and Python to drive a grounded inline
  linkage by crank angle or slider position. Reports include both measured
  coordinates and the active drive's joint ID, target and signed error.
  Release restores one mechanism degree of freedom at the accepted pose.
  Drive rejections expose a typed reason and preserve the accepted report.
- Added `evaluate_revolute_chain` in Rust and Python to place a grounded
  serial chain from explicit joint angles and body-local registrations.
  Reevaluate refreshed local attachments at the caller's committed angles
  after a geometry edit. Reports include accepted coordinates, measured
  twists, hard-mate measurements and equality freedom.
- Added `RevoluteChainSession` in Rust and Python to drive one joint while
  holding the others at their accepted angles. An optional clamp policy
  applies numerical limits and reports the active bound and inward
  direction. Release restores hard-mate freedom at the accepted pose and
  retains its stop state. A rejected drive preserves the report. Python
  chain failures raise `RevoluteChainError` with the applicable caller IDs.

## 0.1.0

- Added `coincident_point_translation(fixed, moving)` to the Rust crate
  and Python package for fixed-orientation point coincidence.
