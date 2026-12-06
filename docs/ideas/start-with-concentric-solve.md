# Idea: start-with-concentric-solve

- Status: Accepted (A) → [verified concentric mate 100](../ROADMAP.md#concentric-mate-100-verification). Follow-on decisions remain open.
- Raised: 2026-12-06
- Prompt (verbatim from the human): "$idea where to start implementation"

## Problem

A CAD or Python caller can use the 0.1.0 helper to translate one point onto
another with rotation held fixed. To place a shaft in a bore, the caller needs
a solve that can rotate and translate the shaft, report the remaining axial
travel and spin, and provide a pose that can be checked independently.
[Current API](../../src/lib.rs) · [Cycle 1](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)

## Constraints it runs into

The caller supplies stable IDs and body-local analytic geometry. Assur returns
placements, freedom and diagnostics in those IDs. The independent
`assur-check` crate measures candidate geometry using shared input types and
tolerances. The charter specifies damped least squares with six-component
SE(3) updates, separate linear and angular residuals, deterministic reports
and support for Rust, installed Python wheels and Wasm.
[Assembly boundary](../../SEED.md#3-the-assembly-boundary) ·
[Solve contracts](../../SEED.md#5-solve-and-verification-contracts) ·
[Stack](../../SEED.md#7-stack-and-workspace)

Use the first Cycle 1 edit as the fixture. Ground housing 10 at the identity
with its bore through `(5, 0, 2)` along +Z. Start shaft 20 at `(3, -1, 4)`
with a 30° rotation about +Y and an axis through its local origin along +Z.
Mate 100 requests concentric axes in the same sense. A solved pose has
shaft origin x = 5 and y = 0 within linear tolerance and a shaft axis
aligned with +Z within angular tolerance. At a regular solution, the housing
has 0 DoF and the shaft and mechanism each have 2 DoF. The fixture leaves
axial position and spin free. [Charter fixture](../../SEED.md#cycle-1--seat-and-rotate-a-shaft)

## Options

### A — Build the concentric fixture and checker first

Define just enough assembly records to replay mate 100. Give the independent
checker a hand-constructed aligned pose at `(5, 0, 4)` and variants with a
unit lateral shift or a 180° rotation about +X. It should accept the aligned
pose and reject both variants against mate 100. Capture both measured
deviations in a per-mate trace. Then solve the displaced and tilted case,
check the candidate and verify rank 4 from the regular equality Jacobian.
Replay the same case through the Rust API and the installed Python wheel.

About four or five plan steps. This establishes the minimum public contract
for body, reference and mate IDs, placements, directed axes, tolerances,
typed errors and solve reports. The first solved case can exercise the same
checker that already proved it catches positional and orientation errors.
Shoulder seating, driving, redundancy and conflict attribution follow in
later plans.

### B — Start with free-orientation point coincidence

Start with two bodies and a point-to-point mate that leaves three rotational
freedoms. Use it to establish the pose update, caller IDs and initial
Rust/Python boundary. Add directed axes, independent alignment measurements
and the concentric residuals in the next plan.

About three or four initial plan steps, followed by another plan for mate
100. This gives a simpler first case for pose updates but postpones mixed
linear and angular acceptance and the first useful shaft pose. The
free-orientation point case already has a place in Cycle 1 acceptance.

### Do nothing

Keep the fixed-orientation point helper as the only entry point. This costs
zero plan steps and leaves callers responsible for shaft alignment and
verification.

## Recommendation

Choose **A**. Its first executable artifact can be the mate 100 fixture with
independently checked good and bad placements. That gives the solver a test
that observes the caller's goal before the solver exists. Consider **B** if
an off-solution check shows that the pose update needs a smaller case to
isolate a sign or frame error.

## Decision for the human

1. **Start with the shaft?** Approve option A as the first implementation
   slice, beginning with the mate 100 fixture and independent checker and
   ending with the Rust and installed-wheel replay?

*Later*

- [ADR 0006](../adr/0006-shoulder-mate-attribution.md) settles duplicate
  and conflicting shoulder mate attribution.
- ⚠ OPEN: General conflict and redundancy policy. The maintainer can
  settle it with a fixture involving different mate measurements.
- The [slider-crank drive contract](../adr/0009-slider-crank-drive.md)
  settles dead-centre behavior for the grounded inline linkage.
- ⚠ OPEN: General drag and drive branch policy. The maintainer can settle
  it when a [consumer trace](../ROADMAP.md#consumer-integration) exercises drag,
  travel limits or branch hints.

## Decision

1. **Start with the shaft?** "yes"
