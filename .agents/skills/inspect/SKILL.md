---
name: inspect
description: Reproduce an Assur assembly solve, report or failing replay and reduce it to a fixture.
argument-hint: <fixture, edit sequence or failing check>
---

# /inspect

Reproduce the reported result at the public entry point and identify the
first divergence. Capture the caller IDs, frames, initial placements,
mate inputs and tolerances relevant to the failure. For solver and
interaction regressions, record outcomes, measured residuals, active
bounds and the last accepted pose where applicable. Use the trace or
independent checker when available. For the shipped helper, capture the
two points and the output or typed error.

Reduce the assembly or edit sequence while preserving the divergence.
Compare against the contract, an analytic solution or the independent
checker. For consumer input, preserve the adapter revision and reduce the
core replay to caller-owned geometry. Report the first wrong result, the
expected result and the exact replay command.

`$ARGUMENTS`
