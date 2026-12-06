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
assert_eq!(report.freedom.unwrap().mechanism_dof, 1);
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

## License

Licensed under either the [MIT License](LICENSE-MIT) or the
[Apache License, Version 2.0](LICENSE-APACHE), at your option.
