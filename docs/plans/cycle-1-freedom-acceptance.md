# Plan: cycle-1-freedom-acceptance

- Started: 2026-12-06
- Milestone: [Cycle 1 acceptance](../ROADMAP.md#cycle-acceptance)
- Origin: [Approved option A and floating component reports](../ideas/cycle-1-freedom-acceptance.md)

## Goal

Verify free-orientation point coincidence through the existing batch API.
Report each floating component's common rigid and internal freedom separately.

## Non-goals

A dedicated point-to-point mate, changes to the helper, numerical anchoring
during iteration, and Cycle 2 mechanism work.

## Design deltas

Add ordered `floating_components` to `FreedomReport` in Rust and Python.
Key by lowest body ID. Values contain sorted member IDs, common rigid DoF
and internal DoF. Use the hard-mate graph, including isolated bodies.
For internal rank omit the lowest-ID member's tangent block as a gauge
choice for measurement only. Retain the full Jacobian's existing cutoff
and the existing aggregate and per-body report definitions. Rust struct
literals need the new field. Python gains a read-only property and value
type. Record the choice in an ADR.

## Steps

- [x] Step 1 **[3]** — Implement and document floating component classification and freedom in Rust. Exercise disconnected pairs, isolated bodies, self mates, shared ground, ordering and tolerance-edge gauge behavior with `cargo test --locked --workspace`.
- [ ] Step 2 **[2]** — Expose the report in Python and verify the installed wheel reads ordered component records. Run `tools/check-python.sh`.
- [ ] Step 3 **[2]** — Replay point coincidence and disconnected components through Rust, installed Python, and native/Wasm. Use shared point fixture inputs and independent geometry checks. Run `tools/check-report-parity.sh` and `tools/check-python.sh`.

## Acceptance

- Bodies 10, 20, 30 and 40, with mates 100 and 120, give rank 8 and
  mechanism DoF 10. The floating pair 30 and 40 reports six common rigid
  DoF and two internal DoF. The checker accepts both pairs and reversal
  preserves the report.
- Bodies 10 and 20, with three zero signed distances 110–112, fix the
  moving point at world `(5, 0, 2)` m. Both unit systems give rank 3 and
  shaft and mechanism DoF 3. The checker accepts the solve and three
  rotations about the fixed point, and rejects an axial corruption by ID.
  Use `1e-8 m` or `1e-5 mm` linear tolerance and `1e-8 rad` angular
  tolerance, with the public helper regressions alongside.
- The shared gate, Rust 1.85 workspace tests, installed wheels on Python
  3.10 and 3.13, and canonical native/Wasm replay pass.

## Docs to update on completion

Roadmap, AGENTS.md, data model, glossary, changelog and ADR index.
