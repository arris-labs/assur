# Plan: shoulder-mate-attribution

- Milestone: [Cycle 1](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
- Origin: Direct attribution proposal approved for implementation in chat.

## Goal

Through `solve_mixed`, report duplicate mate 102 against mate 101 and
certify the incompatible pair [101, 103] in the separate conflict edit.

## Design deltas

[ADR 0006](../adr/0006-shoulder-mate-attribution.md) defines the same-reference
guarantee and conservative conflict cutoff. Rust exposes
`SolveOutcome::Conflict([MateId; 2])` and `SolveReport::redundant_mates`.
Python exposes the conflict outcome, `conflict_mates` and `redundant_mates`.
Rust exhaustive matches and report struct literals require updates.

## Steps

- [x] Step 1 **[3]** — Define the ADR and implement the Rust certificate and
  redundancy report. Verify cutoff, zero budget, validation and ordering with
  the Rust 1.85 workspace tests.
- [x] Step 2 **[2]** — Expose and document the Python report, including typed
  stubs and installed-wheel regression coverage on CPython 3.10.
- [ ] Step 3 **[2]** — Run the shared fixture and independent checker in both
  units. Verify native/Wasm parity and the shared gate.

## Acceptance

The duplicate edit seats shaft 20 at (5, 0, 2) m with housing 10 grounded,
rank 5, one shaft and mechanism DoF, and redundancy {102: 101}. In the
conflict edit the certified pair is [101, 103]. Removing either mate
restores checker-accepted alignment and gives z = 2 or 3 m, respectively.
The millimetre replay scales the positions and linear tolerance by 1000.
The linear tolerance is 1e-8 m and the angular tolerance is 1e-8 rad.
Reordering inputs preserves canonical reports in both unit systems.

## Docs and open work

Record evidence in the roadmap and update the data model and current-state
summary. General rank-based redundancy and multi-mate search remain open
for the maintainer to revisit with a fixture that requires either capability.
