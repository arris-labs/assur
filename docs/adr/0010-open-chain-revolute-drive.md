# 0010. Open-chain revolute drive

Accepted for the initial open-chain interaction. The Step 3 records and
angle semantics below have fixture evidence and await maintainer confirmation
before binding.
[Maintainer decision](../ideas/slider-crank-drive.md#arm-follow-up-decision)

## Contract

Support a directed serial chain of revolute mates rooted at one grounded
body. Isolated grounded bodies retain their supplied placements. The
caller supplies existing assembly records, body-local angular
registrations and explicit relative angles keyed by mate ID. The
right-handed angle is measured about the parent endpoint's directed joint
axis from the projected parent registration to the projected child
registration. Evaluate each child from its parent's placement, the
resolved local attachments and that joint coordinate.
[Revolute mate contract](0008-revolute-and-slider-joints.md)

A drive changes the selected coordinate and holds the other coordinates
at their accepted values. A rejected request preserves the accepted state.
Release clears the temporary targets, keeps the accepted placements and
coordinates, and reports hard-mate equality freedom. After a reference
edit, the caller can pass the committed coordinates to evaluate the new
local geometry and preserve the angles.

The caller supplies resolved numerical limits and can request clamping.
Assur applies that policy and reports the requested and applied angles,
whether the request was clamped, the active bound and the allowed inward
direction. Release retains the applicable stop report at the released pose.
A stop restricts the allowed direction separately from equality freedom.

The input and report use only caller IDs, placements, body-local geometry,
radians and numerical limits. The consumer resolves anchors, converts drag
motion to a target, evaluates authored expressions and owns document
updates and undo. The ArriX adapter and fixture exercise this boundary.
The Assur library requires no consumer CAD dependency.
[Charter boundary](../../SEED.md#3-the-assembly-boundary)

## Worked fixture

With bracket 10 grounded, hinge 200 connects the bracket to servo 20,
and revolute 201 connects the servo to horn 30. From `{200: 0, 201: π/6}`,
a hinge request of `π/4` must reproduce the captured preview and keep
the horn at `π/6`. With bounds `[-π/2, π/2]` at 200, a clamp request
of `2π/3` applies `π/2` and reports the upper bound and decreasing
travel. Release preserves the pose and restores two hard-mate equality
DoF. An inward probe at `π/4` leaves the consumer's committed
coordinates unchanged.

Changing the bracket width from 40 to 50 mm moves local reference 2000.
Evaluating the edit at the committed `{200: π/2, 201: π/6}` must move
bodies 20 and 30 by `0.010 m` along world +X and preserve their
orientations. The replay checks the hard mates independently and measures
both relative angles from the captured attachment bases.
[Consumer trace](../ROADMAP.md#arrix-arm-capture) ·
[Fixture](../../tests/fixtures/cycle-2-consumer-trace.json)

## Attachment composition and proposal

The [private probe](../../src/solve/revolute_chain.rs) uses +Z along
each directed axis and +X along the projected registration. It normalizes
the axis and registration, uses `Z × registration` for +Y and `Y × Z`
for +X. It reuses the shaft registration's minimum projected length of
0.5 after normalization. With local attachment rotations `R_a` and
`R_b`, the child's rotation is `R_parent R_a Rz(q) R_b⁻¹`. Its
translation is the parent's world pin origin minus the child's rotated
local pin origin. These are the rotation and translation of
`parent · F_a · Rz(q) · inverse(F_b)`.
[Registration precedent](0005-shaft-spin-drive.md)

The probe builds placements from grounded inputs, local attachments and
the preview request or released coordinates. It compares all six arm
placements to the captured preview, release and width edit, with
inclusive `1e-8 m` and `1e-8 rad` tolerances. The constructed chain
has world pin directions −X and +Y under a root translated by
`[3, -4, 5]` and rotated by +π/2 about Z. At joint angles +π/2 and
−π/2, the middle and tip origins are `[3, -3, 3]` and `[3, -7, 3]`.
Both joints have nonzero local origin offsets and the first registration
has a component along its axis.

The proposal uses these Rust entry points.

```rust
pub fn evaluate_revolute_chain(
    assembly: &MixedAssembly,
    joints: &BTreeMap<MateId, RevoluteChainJoint>,
    coordinates: &BTreeMap<MateId, f64>,
) -> Result<RevoluteChainReport, RevoluteChainError>;

impl RevoluteChainSession {
    pub fn new(
        assembly: &MixedAssembly,
        joints: &BTreeMap<MateId, RevoluteChainJoint>,
        coordinates: &BTreeMap<MateId, f64>,
    ) -> Result<Self, RevoluteChainError>;

    pub fn accepted(&self) -> &RevoluteChainReport;

    pub fn drive(
        &mut self,
        request: RevoluteChainRequest,
    ) -> Result<&RevoluteChainReport, RevoluteChainError>;

    pub fn release(&mut self) -> &RevoluteChainReport;
}
```

`RevoluteChainJoint` holds the parent and child registration directions
and optional numerical limits. Each joint has a registration pair and an
initial coordinate. Evaluation and initialization share the same path
and return an undriven report. They use the supplied grounded placements
and evaluate the free placements from the current attachments. The
session retains the resolved chain and its last accepted report.

The Step 3 records below carry the accepted coordinates used for
reevaluation after a geometry edit.

A drive evaluates a candidate from the accepted coordinates with only
the selected angle changed. Upon success the selected and held
coordinates are temporary equalities. On failure it returns the typed
error and preserves the accepted report. A successful evaluation can
retain hard-mate freedom alongside active equality freedom, permitting
release to clear the active drive and restore hard-mate freedom without
reevaluating the placements, coordinates or stops. A subsequent
geometry edit uses direct evaluation or initializes a new session with
the refreshed attachments and the caller's committed coordinates.

The matching Python proposal is
`evaluate_revolute_chain(assembly, joints, coordinates)` and
`RevoluteChainSession(assembly, joints, coordinates)`, with an
`accepted` report property and `drive(request)` and `release()`
methods. The joint and coordinate maps use integer mate IDs. A typed
exception carries the failure kind and applicable IDs.

## Direct evaluation evidence

The Rust evaluator uses the proposed signature. Its records carry both
registration directions for each joint and return placements, the supplied
coordinates, measured principal twists, sorted hard-mate measurements and
equality freedom.

The evaluator validates the mixed assembly and requires one incoming
edge per free body, at most one outgoing edge per body, and a single
directed path from a grounded root. Other grounded bodies are isolated.
The shared hard-joint measurement and rank use a characteristic length
from the connected attachment origins and the linear tolerance. Stale
free poses and isolated bodies contribute no joint rows. Non-finite
child placements and candidates outside the hard-mate tolerances
return typed errors with caller IDs.

The independent checker accepts the reduced and full arm previews and
the width edit at the committed coordinates. It measures the two twists
from the captured bases and confirms that a 0.1 mm shift of the free
bodies breaks only hinge 200. The direct evaluator reports hard rank 10
and two mechanism DoF throughout these samples, with one DoF on the servo
and two on the horn.
[Independent replay](../../crates/assur-check/tests/revolute_chain.rs)

## Step 3 angle semantics and records

For a bounded joint, supply a finite interval with
`−π < lower < upper < π`. Both endpoints are included. Direct evaluation
preserves each supplied coordinate and returns
`CoordinateOutOfBounds { mate, bound }` for a bounded value outside its
interval. Invalid intervals return `InvalidLimits { mate }`.

A bounded request compares the raw finite target to the endpoints in
interval coordinates. With clamping enabled, a target below the interval
applies the lower endpoint and a target above applies the upper endpoint.
Without clamping, either returns `TargetOutOfBounds { mate, bound }`.
An exact endpoint target applies unchanged and has `clamped == false`.
The signed travel is the applied value minus the prior accepted coordinate.
Wide intervals can therefore admit bounded travel of π radians or more.

An unbounded joint preserves any finite coordinate supplied to direct
evaluation. A drive target must be in `[-π, π]` and uses the signed
nearest arc from the last measured twist. The shaft chart rejects offsets
with magnitude at least `π − 1e-12` as `AmbiguousHalfTurn { mate }`.
The two seam endpoints represent the same phase, with zero nominal
travel between them. The original principal target is the applied
coordinate. Non-finite targets and nonprincipal unbounded targets return
`InvalidTarget { mate }`. An unknown mate returns
`UnknownDriveMate { mate }`.
[Shaft angle chart](0005-shaft-spin-drive.md)

Stop classification uses exact accepted coordinate equality with an endpoint.
The lower endpoint permits increasing travel and the upper permits decreasing
travel. A pose is accepted when the shortest circular difference between
its measured twist and the applied coordinate's principal phase is at most
the assembly's angular tolerance. The difference check also covers
measurement noise across the seam for bounds immediately inside it.
A larger error returns `UnsatisfiedTwist { mate }`.

| Rust record | Fields |
| --- | --- |
| `RevoluteChainJoint` | `parent_direction: [f64; 3]`, `child_direction: [f64; 3]`, `limits: Option<RevoluteChainLimits>` |
| `RevoluteChainLimits` | `lower: f64`, `upper: f64` |
| `RevoluteChainRequest` | `mate: MateId`, `target: f64`, `clamp: bool` |
| `RevoluteChainDrive` | `mate: MateId`, `requested: f64`, `applied: f64`, `clamped: bool`, `delta: f64` |
| `RevoluteChainStop` | `bound: RevoluteChainBound` (`Lower` or `Upper`), `inward: RevoluteChainTravel` (`Increasing` or `Decreasing`) |
| `RevoluteChainReport` | `placements: Placements`, `coordinates: BTreeMap<MateId, f64>`, `measured_twists: BTreeMap<MateId, f64>`, `mates: Vec<MateReport>`, `freedom: FreedomReport`, `active_drive: Option<RevoluteChainDrive>`, `stops: BTreeMap<MateId, RevoluteChainStop>` |

Direct evaluation returns hard-mate equality freedom and an empty
`active_drive`. The stop map lists every occupied endpoint in mate ID
order. Session drive and release use the same records in Step 4.

The offset two-pin fixture tests both endpoints at ±π/2 and their adjacent
representable values. Each interior value stays free of a stop, and
each exterior value is rejected without clamping and lands exactly at
the endpoint with clamping. Requests of ±2π/3 reproduce the arm's
clamping rule in both directions. The twist cases cover an exterior
measured twist at the inclusive angular tolerance, a rejected larger
deviation and a measured twist on the opposite side of the seam. The
unbounded cases exercise signed π/4 travel across the wrap in both
directions, a guarded half turn and an alternate valid target.
[Angle tests](../../src/solve/revolute_chain.rs)

## Rust session evidence

The Rust session resolves the static chain once and composes each trial
from the accepted coordinates with one replacement. Prescribing every
relative angle determines every free placement from the grounded root,
so the driven equality rank is six times the number of free bodies.
The session retains the candidate's hard-mate freedom for release at
the exact accepted pose. The checker replay compares all full-arm
samples to the frozen poses, including the width edit at released
coordinates. A lower-stop fixture also drives the other joint while
holding the hinge at its limit.
[Full-arm replay](../../crates/assur-check/tests/consumer_trace.rs) ·
[Lower-stop fixture](../../crates/assur-check/tests/revolute_chain.rs)

## ArriX adapter seams

At pinned ArriX revision `8b5b73876b773208427b58cf1b67f7233a5e84ef`,
`Evaluator::assembly` in `crates/arrix-doc/src/eval/assembly.rs`
builds the authored grounded poses and resolves joints through
`Evaluator::frames` before it calls `kinematics::solve`.
`frames` turns each resolved anchor into the top component's local
frame, applying the nested transform and any child flip, and records the
result in `Solvable::{parent_local, child_local}` with the evaluated
`value + offset`. A development adapter can take the two local origins,
Z axes and X registrations there, along with the grounded poses and
evaluated coordinates. Use the same seam after the width edit so the
adapter receives the refreshed local reference 2000 before placement.
The frozen capture recovered local frames from solved placements. Use
those captured placements as comparison data for the Step 7 adapter.

`OpenDocument::follow` in `crates/arrix-app/src/joint_drag_app.rs`
reads the pointer delta before calling `Values::trial`. At that seam
the raw coordinate is the drag's starting `Values::value + offset`
plus the reader's delta. Pass that target and the limits resolved into
the same coordinate space to Assur with clamping enabled for the
capture. ArriX applies the offset to convert a value to a coordinate.
The adapter therefore shifts value limits by that offset and subtracts
it from the accepted coordinate for command formatting. The captured
hinge and horn offsets are both zero. The hinge limits are
`[-π/2, π/2]`. The authored horn limits are `[-π, π]`, which reach
the seam of Step 3's proposed interval contract. The capture can hold
the horn at π/6 as unbounded while exercising hinge clamping.

`Values::trial` currently clamps before rounding to the display
increment and returns both text and its parsed SI value. Step 7 can use
that formatting path with the accepted hinge value and verify that the
upper stop round-trips exactly before passing the text and value to
`joint_drag::release`. ArriX creates the existing `SetParam` or
`EditJoint` command and submits it once. Assur release clears its
temporary equalities at the accepted pose. The inward preview starts
from the released session and leaves the document at the committed
stop. The width edit then evaluates refreshed attachments at the
document's committed angles.

## Alternatives and follow-up

Temporary angle rows in the mixed solver would support a future fixture
with coupled coordinates, at the cost of multi-row iteration and
relative-angle derivatives for two moving bodies. The rooted chain has
a unique placement at specified coordinates and can evaluate it
directly. Keeping evaluation in ArriX leaves the Assur-backed interaction
gate open.

- ⚠ OPEN: Before Step 5, the Assur maintainer confirms the Rust and Python
  records and coordinate exchange against the preview and edited-reference
  replay and the Step 3 record fixtures.
- ⚠ OPEN: Before Step 5, the Assur maintainer confirms bound tolerance,
  seam handling and out-of-range behavior against the Step 3 upper,
  lower and near-bound cases.
- ⚠ OPEN: The Assur maintainer checks the Cycle 2 drag and drive acceptance
  after an Assur-backed consumer capture.
