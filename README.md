# Assur

Assur is a Rust library with Python bindings for rigid-body assembly constraints.
It is named after Leonid Assur, whose work on kinematic chains led to Assur groups.

Version 0.1.0 implements point coincidence for one grounded body and one
translating body with fixed orientation. It takes two points in a common
coordinate system and returns the translation to apply to the moving body.
Callers supply the points and apply the result to their own geometry.

## Rust

```sh
cargo add assur
```

```rust
let translation = assur::coincident_point_translation([5.0, 0.0, 2.0], [1.0, 3.0, 2.0]).unwrap();
assert_eq!(translation, [4.0, -3.0, 0.0]);
```

## Python

```sh
pip install assur
```

```python
from assur import coincident_point_translation

assert coincident_point_translation((5, 0, 2), (1, 3, 2)) == (4, -3, 0)
```

## Concentric batch solving (Unreleased)

Supply body-local directed axes and initial local-to-world poses using
scalar-first quaternions `[w, x, y, z]`. These examples start shaft 20
displaced and tilted 30° about +Y. Mate 100 aligns it with housing 10's bore
while leaving the shaft free to slide and spin. Read the resulting pose
by body ID. The workspace's Rust `assur-check` crate can independently
measure candidate placements.

### Rust

```rust
use assur::{
    Assembly, AxisReference, Body, ConcentricMate, Pose, SolveOptions, SolveOutcome,
    Tolerances, solve,
};

let z_axis = [0.0, 0.0, 1.0];
let (sin, cos) = (std::f64::consts::PI / 12.0).sin_cos();
let assembly = Assembly {
    bodies: vec![
        Body { id: 10, pose: Pose::IDENTITY, grounded: true },
        Body {
            id: 20,
            pose: Pose { translation: [3.0, -1.0, 4.0], rotation: [cos, 0.0, sin, 0.0] },
            grounded: false,
        },
    ],
    references: vec![
        AxisReference { id: 11, body: 10, origin: [5.0, 0.0, 2.0], direction: z_axis },
        AxisReference { id: 21, body: 20, origin: [0.0; 3], direction: z_axis },
    ],
    mates: vec![ConcentricMate { id: 100, reference_a: 11, reference_b: 21 }],
    tolerances: Tolerances { linear: 1e-8, angular: 1e-8 },
};
let report = solve(&assembly, SolveOptions::default()).unwrap();
assert_eq!(report.outcome, SolveOutcome::Satisfied);
let [x, y, _] = report.placements[&20].translation;
assert!((x - 5.0).hypot(y) <= assembly.tolerances.linear);
assert_eq!(report.freedom.unwrap().body_dof[&20], 2);
```

### Python

```python
from math import cos, hypot, pi, sin

from assur import (
    Assembly, AxisReference, Body, ConcentricMate, Pose, SolveOutcome, Tolerances, solve,
)

z_axis = (0, 0, 1)
half_tilt = pi / 12
assembly = Assembly(
    bodies=[
        Body(10, Pose((0, 0, 0), (1, 0, 0, 0)), grounded=True),
        Body(20, Pose((3, -1, 4), (cos(half_tilt), 0, sin(half_tilt), 0)), grounded=False),
    ],
    references=[
        AxisReference(11, 10, (5, 0, 2), z_axis),
        AxisReference(21, 20, (0, 0, 0), z_axis),
    ],
    mates=[ConcentricMate(100, 11, 21)],
    tolerances=Tolerances(linear=1e-8, angular=1e-8),
)
report = solve(assembly)
assert report.outcome == SolveOutcome.Satisfied
x, y, _ = report.placements[20].translation
assert hypot(x - 5, y) <= assembly.tolerances.linear
assert report.freedom is not None
assert report.freedom.body_dof[20] == 2
```

## Seating a shaft against a shoulder (Unreleased)

A mixed assembly adds the housing's body-local shoulder plane and the
shaft's body-local seat point. Mate 101 targets zero signed distance
from the plane, leaving only spin. Positive distances lie in the
direction of the plane normal. The mate report gives the signed error
from the target in assembly length units. Its angular deviation is absent.

### Rust

```rust
use assur::{
    AxisReference, Body, ConcentricMate, Mate, MixedAssembly, PlaneReference,
    PointReference, Pose, Reference, SignedPointPlaneDistanceMate, SolveOptions,
    SolveOutcome, Tolerances, solve_mixed,
};

let shoulder = [5.0, 0.0, 2.0];
let z_axis = [0.0, 0.0, 1.0];
let (sin, cos) = (std::f64::consts::PI / 12.0).sin_cos();
let assembly = MixedAssembly {
    bodies: vec![
        Body { id: 10, pose: Pose::IDENTITY, grounded: true },
        Body {
            id: 20,
            pose: Pose { translation: [3.0, -1.0, 4.0], rotation: [cos, 0.0, sin, 0.0] },
            grounded: false,
        },
    ],
    references: vec![
        Reference::Axis(AxisReference { id: 11, body: 10, origin: shoulder, direction: z_axis }),
        Reference::Plane(PlaneReference { id: 12, body: 10, origin: shoulder, normal: z_axis }),
        Reference::Axis(AxisReference { id: 21, body: 20, origin: [0.0; 3], direction: z_axis }),
        Reference::Point(PointReference { id: 22, body: 20, point: [0.0; 3] }),
    ],
    mates: vec![
        Mate::Concentric(ConcentricMate { id: 100, reference_a: 11, reference_b: 21 }),
        Mate::SignedPointPlaneDistance(SignedPointPlaneDistanceMate {
            id: 101, plane: 12, point: 22, distance: 0.0,
        }),
    ],
    tolerances: Tolerances { linear: 1e-8, angular: 1e-8 },
};
let report = solve_mixed(&assembly, SolveOptions::default()).unwrap();
assert_eq!(report.outcome, SolveOutcome::Satisfied);
let [x, y, z] = report.placements[&20].translation;
assert!((x - 5.0).hypot(y) <= assembly.tolerances.linear);
assert!((z - 2.0).abs() <= assembly.tolerances.linear);
assert_eq!(report.freedom.as_ref().unwrap().mechanism_dof, 1);
```

### Python

```python
from math import cos, hypot, pi, sin

from assur import (
    AxisReference, Body, ConcentricMate, MixedAssembly, PlaneReference,
    PointReference, Pose, SignedPointPlaneDistanceMate, SolveOutcome,
    Tolerances, solve_mixed,
)

shoulder = (5, 0, 2)
z_axis = (0, 0, 1)
half_tilt = pi / 12
assembly = MixedAssembly(
    bodies=[
        Body(10, Pose((0, 0, 0), (1, 0, 0, 0)), grounded=True),
        Body(20, Pose((3, -1, 4), (cos(half_tilt), 0, sin(half_tilt), 0)), grounded=False),
    ],
    references=[
        AxisReference(11, 10, shoulder, z_axis),
        PlaneReference(12, 10, shoulder, z_axis),
        AxisReference(21, 20, (0, 0, 0), z_axis),
        PointReference(22, 20, (0, 0, 0)),
    ],
    mates=[ConcentricMate(100, 11, 21), SignedPointPlaneDistanceMate(101, 12, 22, 0)],
    tolerances=Tolerances(linear=1e-8, angular=1e-8),
)
report = solve_mixed(assembly)
assert report.outcome == SolveOutcome.Satisfied
x, y, z = report.placements[20].translation
assert hypot(x - 5, y) <= assembly.tolerances.linear
assert abs(z - 2) <= assembly.tolerances.linear
assert report.freedom is not None
assert report.freedom.mechanism_dof == 1
```

[Rust assembly records](src/model.rs) · [Rust solve reports](src/solve.rs)

## Driving a seated shaft (Unreleased)

Start a `ShaftSpinSession` with the seated placements from `solve_mixed`.
The session takes one grounded bore body, one free shaft and the two hard
mates above. The body-local +X directions define zero spin. Targets are
radians in `[-π, π]` about the directed bore axis. The shaft follows the
nearest arc, so a half-turn tie needs an intermediate target.

The drive holds the target and consumes the remaining spin freedom.
Release restores that freedom at the driven placement. A rejected
request preserves the accepted report so the caller can retry.

### Rust

Pass the assembly and batch report from the seating example.

```rust
use assur::{
    MixedAssembly, ShaftSpinError, ShaftSpinSession, ShaftSpinSpec, SolveOptions, SolveReport,
};

fn turn_shaft(mut assembly: MixedAssembly, seated: &SolveReport) -> Result<(), ShaftSpinError> {
    for body in &mut assembly.bodies {
        body.pose = seated.placements[&body.id];
    }
    let spec = ShaftSpinSpec {
        concentric_mate: 100,
        shoulder_mate: 101,
        bore_direction: [1.0, 0.0, 0.0],
        shaft_direction: [1.0, 0.0, 0.0],
    };
    let mut session = ShaftSpinSession::new(&assembly, spec)?;
    let driven = session.drive_to(std::f64::consts::FRAC_PI_2, SolveOptions::default())?;
    assert_eq!(driven.freedom.mechanism_dof, 0);
    let shaft_pose = driven.placements[&20];
    let released = session.release();
    assert_eq!(released.placements[&20], shaft_pose);
    assert_eq!(released.freedom.mechanism_dof, 1);
    Ok(())
}
```

### Python

Continue from the Python seating example.

```python
from assur import ShaftSpinSession, ShaftSpinSpec

seated = MixedAssembly(
    bodies=[Body(body.id, report.placements[body.id], body.grounded) for body in assembly.bodies],
    references=assembly.references,
    mates=assembly.mates,
    tolerances=assembly.tolerances,
)
spec = ShaftSpinSpec(100, 101, (1, 0, 0), (1, 0, 0))
session = ShaftSpinSession(seated, spec)
driven = session.drive_to(pi / 2)
assert abs(driven.phase - pi / 2) <= seated.tolerances.angular
assert driven.freedom.mechanism_dof == 0
released = session.release()
assert released.placements[20].rotation == driven.placements[20].rotation
assert released.freedom.mechanism_dof == 1
```

Python raises `ValidationError` for malformed assembly records and
`ShaftSpinError` for invalid setup or targets. A valid drive request
can raise `ShaftSpinRejected` with a typed `reason`. Read the accepted
state with `session.report()`.

## Driving a slider-crank (Unreleased)

A grounded inline slider-crank connects the ground, crank, rod and
slider with three revolute mates and one slider mate. A revolute mate
joins two directed axis origins and allows spin about their shared
axis. A slider mate aligns two attachment frames and allows travel along
their +X axis. The grounded slider frame sets zero travel, and the two
body-local directions in `SliderCrankSpec` set zero crank angle.

This Python example starts fully extended with crank radius 1 and rod
length 2. Drive the crank in radians through dead centre, then release
it to restore one mechanism degree of freedom.

```python
from math import pi, sqrt

from assur import (
    AxisReference, Body, FrameReference, MixedAssembly, Pose, RevoluteMate,
    SliderCrankRejected, SliderCrankRejection, SliderCrankSession, SliderCrankSpec,
    SliderMate, Tolerances,
)

origin = (0, 0, 0)
identity = (1, 0, 0, 0)
z_axis = (0, 0, 1)
x_axis = (1, 0, 0)
linkage = MixedAssembly(
    bodies=[
        Body(10, Pose(origin, identity), grounded=True),
        Body(20, Pose(origin, identity), grounded=False),
        Body(30, Pose((1, 0, 0), identity), grounded=False),
        Body(40, Pose((3, 0, 0), identity), grounded=False),
    ],
    references=[
        AxisReference(11, 10, origin, z_axis),
        AxisReference(21, 20, origin, z_axis),
        AxisReference(22, 20, (1, 0, 0), z_axis),
        AxisReference(31, 30, origin, z_axis),
        AxisReference(32, 30, (2, 0, 0), z_axis),
        AxisReference(41, 40, origin, z_axis),
        FrameReference(12, 10, origin, identity),
        FrameReference(42, 40, origin, identity),
    ],
    mates=[
        RevoluteMate(200, 11, 21),
        RevoluteMate(201, 22, 31),
        RevoluteMate(202, 32, 41),
        SliderMate(203, 12, 42),
    ],
    tolerances=Tolerances(linear=1e-8, angular=1e-8),
)
session = SliderCrankSession(linkage, SliderCrankSpec(200, 203, x_axis, x_axis))
quarter = session.drive_crank_to(pi / 2)
assert abs(quarter.slider_position - sqrt(3)) <= linkage.tolerances.linear
folded = session.drive_crank_to(pi)
assert folded.freedom.mechanism_dof == 0
released = session.release()
assert released.freedom.mechanism_dof == 1
assert released.placements[40].translation == folded.placements[40].translation

# Either crank direction can reach this slider target from dead centre.
try:
    session.drive_slider_to(1.05)
except SliderCrankRejected as rejected:
    assert rejected.reason == SliderCrankRejection.BranchAmbiguity
else:
    raise AssertionError("Expected an ambiguous slider departure")

session.drive_crank_to(-3 * pi / 4)
driven = session.drive_slider_to(1.05)
assert abs(driven.slider_position - 1.05) <= linkage.tolerances.linear
```

In Rust, use `Mate::Revolute`, `Mate::Slider` and `Reference::Frame`
in a `MixedAssembly`. Both drive methods take `SolveOptions`.
The session preserves its last accepted report on a rejection, so a
crank target can select a branch before you retry a slider target in
assembly length units. [Slider-crank drive contract](docs/adr/0009-slider-crank-drive.md)

## Driving a grounded revolute chain (Unreleased)

A revolute chain starts at a grounded body and follows the mates from
their first endpoints to their second endpoints. Supply body-local
directions that define zero twist and an angle in radians for every
mate. Use `evaluate_revolute_chain` for direct placement or
`RevoluteChainSession` to drive one joint while holding the others at
their accepted values. Both entry points are available in Rust and Python.

```python
from math import pi

from assur import (
    AxisReference, Body, MixedAssembly, Pose, RevoluteMate,
    RevoluteChainBound, RevoluteChainJoint, RevoluteChainLimits,
    RevoluteChainRequest, RevoluteChainSession, Tolerances, evaluate_revolute_chain,
)

origin = (0, 0, 0)
identity = (1, 0, 0, 0)
x_axis = (1, 0, 0)
z_axis = (0, 0, 1)
bodies = [
    Body(10, Pose(origin, identity), grounded=True),
    Body(20, Pose(origin, identity), grounded=False),
]


def arm(pivot):
    return MixedAssembly(
        bodies=bodies,
        references=[
            AxisReference(2000, 10, pivot, z_axis),
            AxisReference(2001, 20, origin, z_axis),
        ],
        mates=[RevoluteMate(200, 2000, 2001)],
        tolerances=Tolerances(linear=1e-8, angular=1e-8),
    )


joints = {200: RevoluteChainJoint(x_axis, x_axis, RevoluteChainLimits(-pi / 2, pi / 2))}
session = RevoluteChainSession(arm(origin), joints, {200: 0.0})
driven = session.drive(RevoluteChainRequest(200, 2 * pi / 3, clamp=True))
assert driven.active_drive is not None and driven.active_drive.clamped
assert driven.stops[200].bound == RevoluteChainBound.Upper
assert driven.freedom.mechanism_dof == 0

released = session.release()
assert released.coordinates == {200: pi / 2}
assert released.freedom.mechanism_dof == 1
edited = evaluate_revolute_chain(arm((0.010, 0, 0)), joints, released.coordinates)
assert edited.placements[20].translation == (0.010, 0, 0)
assert edited.placements[20].rotation == released.placements[20].rotation
```

`session.accepted` provides the latest accepted report. A rejected drive
raises `RevoluteChainError` with its failure kind and applicable IDs and
preserves that report for retry. Set `clamp=True` to apply the nearest
endpoint when a bounded target is outside its interval. Release preserves
the accepted pose, coordinates and stops and restores hard-mate equality
freedom. After resolving a reference edit, pass the refreshed assembly and
committed coordinates to the evaluator.
[Revolute chain contract](docs/adr/0010-open-chain-revolute-drive.md)

## License

Licensed under either the [MIT License](LICENSE-MIT) or the
[Apache License, Version 2.0](LICENSE-APACHE), at your option.
