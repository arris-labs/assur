# Changelog

## Unreleased

- Added Rust assembly records for rigid poses, directed axis references and
  same-sense concentric mates, with typed input validation.
- Added Rust batch solving for concentric mates with geometric measurements,
  local freedom at satisfied poses and a typed inconclusive outcome.
- Added the independent Rust `assur-check` workspace crate for verifying
  candidate placements and measuring concentric mates by caller ID.
- Exposed the concentric batch solver in Python with typed assembly records,
  solve reports and validation errors.

## 0.1.0

- Added `coincident_point_translation(fixed, moving)` to the Rust crate
  and Python package for fixed-orientation point coincidence.
