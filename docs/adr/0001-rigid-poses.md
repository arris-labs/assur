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

For a free pose, use a six-component increment `(u, ω)`, with scaled
translation first and rotation in radians second. Both vectors are in
world coordinates. With the fixed characteristic length `L` from
[ADR 0003](0003-concentric-scaling-and-rank.md), set
`t' = t + L u` and `q' = normalize(unit([1, ω/2]) ⊗ q)`. The quaternion
product applies the increment on the left. The rotation pivots about the
body origin `t`, and the world translation increment is independent of it.
At zero increment the derivative of a rotated vector `v` is `ω × v`.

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
sign-equivalent encodings identical. The native and Wasm replay exercises
the complete report encoding. [Replay source](../../crates/assur-check/examples/report-parity.rs)

A left rotation about the world origin would couple the angular increment
to the body's distance from that origin. The body-origin update keeps that
lever arm local to each reference. The normalized quaternion update is a
retraction with the same first derivative as the exponential rotation. A
finite angular increment turns through `2 atan(‖ω‖/2)`, so the increment
vector represents the tangent rotation in radians. The update uses fixed
arithmetic and square roots.
