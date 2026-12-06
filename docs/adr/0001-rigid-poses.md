# 0001. Rigid pose representation and canonical bytes

## Decision

A pose stores a translation in caller length units and a scalar-first
quaternion `[w, x, y, z]`, both in `f64`. It maps a local point to `R p + t`
and a direction to `R d`. The rotation must be finite and its squared norm
must differ from 1 by at most `1e-12`. Geometric computations use the
normalized quaternion to recover the proper rotation from rounded inputs.

Encode each valid pose as seven little-endian `f64` values in translation,
then quaternion order. Choose the quaternion sign so its first nonzero
component is positive. Encode signed zeros as positive zero. The same rule
handles `w = 0` for half-turns. Emit placement records in ascending body ID
order. A grounded pose retains its authored values in the placement result.

## Worked fixture

In the `axial_spin` candidate, shaft 20 has translation `(5, 0, 7)` and a
quarter turn about +Z. Its local point `(2, 0, 0)` rotates to `(0, 2, 0)` and
lands at `(5, 2, 7)`. The shaft's local +Z direction remains +Z. The
quaternions `(√½, 0, 0, √½)` and `(−√½, −0, 0, −√½)` encode to the same
bytes, including when a translation coordinate uses negative zero.
[Concentric fixture](../../tests/fixtures/concentric.json)

## Alternatives and consequences

A rotation matrix supplies a direct point transform and requires independent
orthogonality and determinant tests. Euler angles introduce chart
singularities and need an axis order. The quaternion representation uses
four scalars and a unit-norm check. Its double cover requires the sign rule
for canonical bytes. This encoding preserves numeric precision and makes
sign-equivalent encodings identical. The plan's native and Wasm replay will
verify the complete report encoding.

⚠ OPEN: The step 2 implementer will choose the tangent update frame and
composition order from the residual and finite-difference comparison.
