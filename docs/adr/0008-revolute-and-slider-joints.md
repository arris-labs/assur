# 0008. Revolute and slider joints

The [slider-crank fixture](../../tests/fixtures/slider-crank.json) uses three
pins that keep their origins together while turning about +Z. Its ground
guide slides along +X and keeps the carriage aligned with the ground frame.
The maintainer approved the public joint records after the
[row and conditioning probe](../../src/solve/slider_crank_probe.rs).

## Revolute

Author `Mate::Revolute(RevoluteMate { id, reference_a, reference_b })` with
two `AxisReference` IDs. Their local origins mark points on the shared pin
that must coincide. Their directions must align in the same sense. Pose
rotations transform the normalized directions and full poses transform the
origins.

The solver uses the three components of world origin B minus origin A,
divided by the characteristic length, and the three components of the
unit-direction chord B minus A. The six rows have rank five for one free
endpoint at a satisfied pose. The joint leaves only spin about the pin.
Reports measure the Euclidean origin gap in assembly units and the
angle between the directed axes in radians. A separation along the pin
counts toward the origin gap.

Reusing a concentric mate would leave axial travel as well as spin.
Reusing its axis records gives the revolute the origin and axis it needs
without requiring an orientation around the pin.

## Slider

Author `Mate::Slider(SliderMate { id, reference_a, reference_b })` with
two `FrameReference { id, body, origin, rotation }` IDs. Each frame has a
body-local origin and a scalar-first unit quaternion. Frame +X denotes
travel, and +Z fixes twist. The world frame orientation composes the body
rotation with the local frame rotation. The joint allows unrestricted
translation along frame A's world +X, and aligns the endpoints' full
orientations.

The solver uses the cross product of scaled world origin separation with
frame A's world +X and the world direction chords B minus A for frame +X
and +Z. The nine rows have rank five for one free endpoint at a satisfied
pose. Reports measure the lateral gap from frame A's +X line in assembly
units and the full relative orientation angle in radians. A pair of
directed axes alone would leave rotation about the travel direction.
For a grounded slider coordinate, use the ground endpoint as zero and
its +X as positive travel.

## Shared validation and solve behavior

Frames share the reference ID namespace with axes, planes and points.
Revolutes and sliders share the mate ID namespace with the existing
mates. Validation checks the endpoint kinds and owning bodies, finite
frame origins, and finite unit quaternions using the same squared-norm
tolerance as body poses. Errors identify the offending reference or mate.
Frame origins contribute to the fixed authored length scale described in
[ADR 0003](0003-concentric-scaling-and-rank.md). Reports preserve the
authored endpoint order and sort measurements by mate ID. Acceptance
uses the inclusive linear and angular tolerances in their physical units.
The direct shoulder attribution rules still apply to signed point-to-plane
mates. [ADR 0006](0006-shoulder-mate-attribution.md)

In the fixture, mates 200–202 are revolutes and 203 is a slider. The
exact authored pose and the analytic poses at ±π/2 and π have hard
rank 17 on 18 free-body columns in both metres and millimetres. A small
displacement and tilt of the moving bodies at π/2 converges to a
satisfied pose on the analytic linkage through `solve_mixed`.
Central differences at scaled tangent step `1e-5` measured maximum
entry errors of `2.78e-11` for the revolute and `4.09e-11` for the slider
at tilted endpoints with nonzero local offsets in both unit systems.
`assur_check::check_mixed` measures both joints directly from transformed
geometry. [Row tests](../../src/solve/slider_crank_probe.rs) ·
[Checker tests](../../crates/assur-check/tests/slider_crank.rs)

Downstream exhaustive Rust matches on `Mate` need `Revolute` and
`Slider` arms. Matches on `Reference` and `ReferenceKind` need a
`Frame` arm. Matches on `ValidationError` need `NonFiniteFrameOrigin`
and `InvalidFrameRotation` arms. The homogeneous `Assembly` still
accepts axis records and concentric mates. Python exposes the new records
in its mixed assembly unions. [Python type stub](../../assur.pyi)
