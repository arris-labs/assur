# Project Seed Document: Assur

## 1. Project overview

Assur is a pure Rust library with Python bindings for rigid-body assembly constraints. A caller supplies parts, their initial placements and the geometric relationships that should hold between them. Assur solves for placements, reports the motion each part still admits and identifies the mates involved when an assembly cannot fit together.

A CAD editor needs this after inserting a part, editing a mate or dragging a mechanism. A mechanism designer or a Python test can ask the same questions with a few axes and points. Both should be able to tell that a shaft is seated and can still spin, measure its angle, and explain which mate would lock it. Each of those claims needs an assertion an agent can run without opening a viewport.

## 2. Name and starting point

The name honours Leonid Assur, whose work on kinematic chains led to Assur groups. The existing Rust crate and Python package are both named `assur`. Version 0.1.0 solves one special case. With orientation held fixed and both points already expressed in the same coordinates, `coincident_point_translation(fixed, moving)` returns `fixed − moving`. The README example returns `[4, -3, 0]`. Rust distinguishes non-finite inputs from overflow of the translation. Python returns a three-float tuple and maps those solver errors to `ValueError`. Preserve the entry points, argument order, coordinate convention and error behaviour as the assembly API grows. [README](README.md) · [Rust implementation](src/lib.rs) · [Python binding](src/python.rs) · [Type stub](assur.pyi)

## 3. The assembly boundary

A consumer resolves a selected bore and shaft to body-local geometry, supplies their IDs and asks for a concentric mate. That removes four freedoms. Seating the shaft against a shoulder removes axial travel. If a rebuilt part changes the bore, the consumer resolves the selection again and submits updated local geometry under its reference ID. If the selection is lost, repair belongs with the consumer.

| Input or result | Owner and meaning |
|---|---|
| Body | The caller supplies a stable ID, an initial local-to-world rigid transform and a grounded flag. A grounded transform stays fixed throughout the solve. |
| Reference | The caller supplies a reference ID, body ID and local point, axis, plane or frame. Directed references carry orientation. Analytic tangency needs the primitive kind and its dimensions, including radius where applicable. |
| Mate or joint | The caller supplies an ID, references, kind, orientation sense and applicable dimensions or travel limits. Assur defines the permitted reference combinations and their equations. |
| Solve report | Assur returns placements keyed by body ID, mate measurements and status, remaining freedom and diagnostics in the caller's body, reference and mate IDs. The consumer decides whether to apply a result. |

The consumer owns part files, assembly documents, selection, undo, persistence of topology references and extraction of geometry from faces. It can use Estema to resolve a reference and Arris to obtain local geometry or check interference. Assur never receives a B-Rep. Laman owns 2D sketches. All four libraries ship independently, with adapters in consumers. Family libraries may produce development fixtures. General surface contact, collision detection, forces and dynamics sit outside the kinematic solve. [Family brief](../core-libs.md)

## 4. Prior art and scope

Use SolveSpace's 3D constraints and Siemens D-Cubed 3D DCM as comparison points for mate semantics, motion and diagnostics. Laman supplies the closest local precedent for rank-based freedom, interactive solving and independently checking a numerical answer. Scaffolding should record sourced comparisons against concrete cases such as reversing a mate axis or driving up to a singular pose. Keep implementation and fixtures independently authored. [Laman seed](../laman/SEED.md)

The intended geometric vocabulary includes coincident, concentric, distance, angle, parallel, perpendicular and analytic tangent mates. The joint vocabulary includes fixed, revolute, slider, cylindrical, planar and ball joints. Each addition needs a fixture showing the motions it permits, including orientation sense and limits where relevant. Gear, rack and cam couplers need a consumer example before their semantics enter the API.

## 5. Solve and verification contracts

**Placements.** A local point maps to world coordinates as `R p + t`. Directions use only `R`. Lengths use one consistent caller unit per assembly and angles use radians. Solve in f64 with damped least squares and six-component tangent updates on SE(3). A free body's rotation must remain a proper rotation after every accepted update. Keep linear and angular residuals separately observable. Specify their scaling before using them together for convergence or rank.

**Freedom.** At a regular, satisfied pose, report the local mechanism DoF as the number of free-body velocity components minus the rank of the scaled active equality Jacobian. Per-body DoF is the dimension of that body's projection of the mechanism nullspace. Two bodies moving together can each have one DoF while their mechanism also has only one. Report the six common rigid motions of each floating connected component separately from its internal mobility. A numerical anchor used to pick a pose must preserve those freedoms in the report. At a singularity, distinguish instantaneous nullity from finite motion. At a travel stop report the active bound and the allowed direction of travel.

**Outcomes.** Reject malformed input with a typed error, including the responsible IDs where supplied. Examples include missing bodies, duplicate mate IDs, zero axes and non-finite dimensions. A well-formed assembly gets a solve report. Distinguish a satisfied assembly with remaining freedom, a consistent redundant mate, a demonstrated conflict and an inconclusive numerical solve. Report the last finite candidate and its measured violations if convergence fails. An iteration budget alone cannot establish a conflict.

**Interaction.** A drag supplies a temporary target. A drive prescribes a joint coordinate. Start each step from the last accepted placements, preserve hard mates and select a nearby solution continuous with the accepted branch. Expose a limit, singularity or unreachable target to the caller. A rejected step leaves the session at the last accepted pose so a smaller step can be retried.

**Independent check.** Give the checker the authored assembly and candidate placements. It transforms references and measures every mate directly in geometric units, verifies proper rotations and grounded placements, and reports violations by ID. It may share public input types and tolerance definitions. Keep its measurement code independent of the solver's residuals, Jacobian and convergence flags. Check rank and blame separately against fixtures with known answers.

## 6. Roadmap and acceptance

### Cycle 1 — seat and rotate a shaft

Build one path through Rust, Python, the numerical solver, diagnostics and the checker. Ground housing 10 at the identity. Its bore passes through world point `(5, 0, 2)` along +Z and its shoulder plane passes through that point with normal +Z. Shaft 20 has a local axis through its origin along +Z and a local seat point at the origin. Start it displaced and tilted. Use directed, same-sense alignment in this fixture.

| Edit | Assertions at a regular solution |
|---|---|
| Add concentric mate 100 | Axes align, the shaft origin has world x = 5 and y = 0, and the shaft can slide and spin. Housing DoF 0, shaft and mechanism DoF 2. |
| Add mate 101 setting the seat point's signed distance from the shoulder to 0 | Origin is (5, 0, 2) within linear tolerance. Only spin remains, DoF 1. Adding a driven spin angle consumes that last DoF. |
| Drive the registered shaft +X direction from 0 to π/2 about the bore | The shaft's local point (2, 0, 0) finishes at world (5, 2, 2). Check both hard mates at each accepted step. Releasing the drive restores DoF 1. |
| Duplicate mate 101 as 102 | The fit is satisfied with DoF 1. In canonical ID order 102 is redundant with 101. Permuting input order gives the same report. |
| From the seated case, add mate 103 requiring the same signed distance to equal 1 | Report the conflicting pair [101, 103]. Removing either restores feasibility. Mate 100 is compatible with both alternatives. |

Close the cycle when the independent checker accepts the successful poses and rejects a deliberately shifted seat and a flipped axis with the correct mate IDs. Run the public helper regression alongside a free-orientation point coincidence case, which leaves three rotational freedoms. Check analytic Jacobians against finite differences off the solution. Exercise disconnected components, non-finite input and a deliberately exhausted iteration budget. Run the fixture through Rust and an installed Python wheel. Compare canonical placement and report digests on native and wasm32, including shuffled input and diagnostic ordering.

### Cycle 2 — drive a closed mechanism

Use a planar slider-crank embedded in 3D, with three parallel revolute joints and a slider on the ground's +X axis. Set crank radius 1, rod length 2 and crank pivot at the origin. Start on the branch with the slider at x = 3. For crank angle θ, the slider coordinate on this branch is cos(θ) + √(4 − sin²(θ)). Sweep forward and back across π. Assert one undriven mechanism DoF at regular samples, x = √3 at π/2 and x = 1 at π. Compare all accepted steps to the formula and checker. Include a separate slider-driven trial approaching dead centre, where the slider coordinate alone cannot distinguish the two outgoing crank directions. Record the branch decision or ambiguity and test retry from the last accepted pose.

Use a real multi-part consumer trace as the integration gate when one exists. Replay a drag, drive to a travel limit, release, edit a reference and solve again through a consumer-owned adapter. Record IDs, residuals, limits, branch continuity and solve cost. Until a trace exists, the analytic linkage supplies the mechanism gate and consumer integration stays open.

### Later cycles

Extend mate and joint coverage from consumer fixtures. Use independent closed-form cases for each analytic tangency pair. Introduce rigid-cluster decomposition when a recorded edit shows a locality benefit, comparing decomposed and full solves for placements, freedom and blame. Rank subsequent work on couplers and larger assemblies by measured failures and cost.

## 7. Stack and workspace

Keep the root `assur` facade, Rust 2024, Rust 1.85 baseline and MIT OR Apache-2.0. Preserve optional PyO3, maturin, Python 3.10+ abi3 packaging and typed stubs. The core must run on wasm32 without Python or threads. Add `assur-check` as a separate crate. Arrange shared model types so the checker can be invoked independently and the crate graph stays acyclic. Keep corpus generators, external oracles and consumer adapters development-only. [Cargo manifest](Cargo.toml) · [Python packaging](pyproject.toml)

Require bit-identical results across supported targets for identical inputs. Specify ID ordering, linear algebra traversal, rank and pivot tie breaks, reproducible transcendental functions and a canonical rotation encoding for reports. Gate this with executed native and wasm fixtures. Require typed outcomes without panics on any input. Property tests should cover rigid changes of world frame, reference order permutations and malformed assemblies.

## 8. Heritage

Adapt Laman's solver/checker separation, constructed fixtures and numerical diagnostics. Use Arris's practice of shrinking a failure into a permanent regression and Estema's practice of exercising a consumer boundary with small caller-owned records. Keep production dependencies independent in both directions. Revisit shared numerics only when two implemented solvers demonstrate a concrete benefit. [Arris seed](../arris/SEED.md) · [Laman seed](../laman/SEED.md) · [Estema seed](../estema/SEED.md)

## 9. Decisions at kickoff

Record the following decisions in ADRs against worked examples before freezing the corresponding public types.

| Question | Evidence the decision must explain |
|---|---|
| Pose representation and update convention | Transform a local point on a translated and rotated shaft. Show how equivalent rotations yield identical report bytes. |
| Scaling, tolerances and rank | Solve the same assembly in metres and millimetres. Specify linear and angular acceptance bands, the characteristic length, rank threshold and behaviour near rank loss. |
| Redundancy and conflict attribution | Distinguish dependent rows within one joint from a wholly redundant mate. Specify the guarantee and search budget for conflict sets and the outcome when that budget expires. |
| Least-change metric and branch policy | Drive through an angle wrap and approach dead centre from both sides. Specify what a step accepts, what it reports and which pose is kept for retry. |

## 10. Directives for the scaffolding session

1. Read the manifests and current source. Run the Rust tests and doctest and exercise the README example and error cases through the installed wheel. Record the 0.1.0 baseline before changing workspace layout.
2. Adapt the family documentation lifecycle. Create a short current-state section in `AGENTS.md` with a `CLAUDE.md` counterpart, the docs index, backlog, glossary, provenance record and `docs/{adr,ideas,plans}/`. Adapt the idea, plan, work, retire-plan and close-cycle workflows, hooks and gate to Assur. Keep this seed as the charter and record subsequent decisions in ADRs. [Laman docs lifecycle](../laman/docs/README.md)
3. Write `docs/ARCHITECTURE.md` for ownership, crate dependencies, session state and checker independence. Write `docs/DATA-MODEL.md` for IDs, frames, equations, units, rank and typed outcomes. Trace housing 10 and shaft 20 through both documents. Record sourced prior art in `docs/COMPARISON.md`.
4. Write `docs/ROADMAP.md` from §6. Pin fixture inputs, tolerances, expected IDs, DoF and CI commands. Give the first plan one end-to-end concentric solve with an independent measurement. Keep the remaining shaft edits as cycle exit criteria and later cycles tied to evidence.
5. Build the fixture reader, checker and diffable per-mate trace before broadening the catalogue. Gate formatting, lints, Rust and Python tests, finite-difference checks and native/wasm digest parity. Forbid unsafe code in the core and panicking shortcuts on input paths. Close each plan with replayable evidence and reduce each reproduced failure to a fixture.
