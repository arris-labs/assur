# Idea: shaft-spin-contract

- Status: Accepted and implemented. See the [drive contract](../adr/0005-shaft-spin-drive.md)
  and [shaft spin verification](../ROADMAP.md#shaft-spin-drive-verification).
- Raised: 2026-12-06
- Prompt (verbatim from the human): "$plan next thing"

## Problem

The batch solver can seat shaft 20 against grounded housing 10 with
mates 100 and 101 satisfied. A caller still needs to set the shaft's
angular position, tell when that position consumes its last freedom,
and release it at the driven pose. Two aligned axes leave angular zero
unspecified. At a half turn, a wrapped target alone also leaves the
direction of travel unspecified. [Cycle 1](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)

## Constraints it runs into

The [charter](../../SEED.md#5-solve-and-verification-contracts) requires a
drive to begin from the last accepted placements, preserve hard mates,
and permit retry from that pose on rejection. Define zero with
body-local radial directions so the coordinate is independent of the
world frame. Assur owns the drive and its reports. The caller owns its
geometry selections and document state. The independent checker can
already verify the hard mates. An independently transformed shaft
marker provides the spin check for the worked fixture.

Use the seated identity pose at `(5, 0, 2)`, with local +X registered on
each side. At π/2 about the +Z bore, the shaft marker `(2, 0, 0)` reaches
`(5, 2, 2)`. The regular equality rank goes from 5 to 6 while driven and
returns to 5 on release at the same pose.

## Options

### A — Shaft session with a principal angle

Identify the two hard mates and register radial directions on their
bodies. Start a session from seated placements. Each target in
`[-π, π]` chooses the nearest angular lift from the measured accepted
pose. For example, 7π/8 to −7π/8 turns forward by π/4. An ambiguous
half turn is rejected so the caller can explicitly choose the path
with intermediate targets. A failed trial preserves the active target
and accepted pose. The session reports the principal angle and the
caller can track full turns from successive accepted steps. Releasing
clears the active target and leaves the pose available for a later drive.

### B — Shaft session with an unwrapped angle

Use the same registration and session, while storing an unwrapped
coordinate alongside the pose. From 7π/8, a target of 9π/8 turns forward
by π/4. A turn count is available directly to callers. This needs
initialization for the winding, a representation and precision rule for
large values, and explicit handling of a target that spans multiple
turns. Expect one or two additional steps for those contracts and their
replay coverage.

### Do nothing

Continue using the batch solver. A caller can rotate a known seated
shaft and check the hard mates itself. The public API lacks a drive
report, rank while driven and a retry or release contract. The Cycle 1
edit stays open.

## Recommendation

Choose A for the first drive. It exercises wrap, ambiguity, retry and
release using the remaining freedom of the existing fixture. A consumer
that needs an absolute turn count would make B worth revisiting. Record
the chosen registration, least-change rule for this one coordinate,
and step outcomes in an ADR before publishing the session types.

## Decision for the human

1. **Approve option A for Cycle 1?** Use a shaft-specific session
   over the two hard mates, with explicit radial registration, a principal
   angle, nearest-arc continuation, typed half-turn rejection and release
   at the accepted pose.

*Later*

- The [slider-crank drive contract](../adr/0009-slider-crank-drive.md)
  settles continuation and dead-centre behavior for the grounded inline
  linkage. General interaction remains open pending the
  [consumer trace](../ROADMAP.md#consumer-integration). The
  [starting-slice idea](start-with-concentric-solve.md#decision-for-the-human)
  retains the separate redundancy and conflict decision.

## Decision

The maintainer approved option A on 2026-12-06. See [ADR 0005](../adr/0005-shaft-spin-drive.md).
