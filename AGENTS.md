# Assur

Assur is a Rust library with Python bindings for rigid-body assembly constraints.
Read [SEED.md](SEED.md) for the charter, ownership boundary, solve contracts,
cycle acceptance and open kickoff decisions. Start at the [docs index](docs/README.md)
for the current design and work.

## Working in this repo

- Follow the [project rules](.agents/rules/project.md) for assembly behavior and
  verification, the [docs lifecycle](.agents/rules/docs-lifecycle.md) for design
  and planning, and the [Git rules](.agents/rules/git.md) for checks and commits.
- Use `/idea` → `/plan` → `/work` → `/retire` for planned work and
  `/close-cycle` when the roadmap acceptance is ready. Ordinary scoped edits
  can proceed directly when requested.
- Grade plan steps **[1]**, **[2]** or **[3]**. The grade selects the execution
  tier unless overridden, as in **[1, tier 3]**. The [tier mappings](.agents/tiers.md)
  apply when an explicit `/work <slug>` conducts the plan.
- Use `/inspect`, `/map` and `/refactor` for investigation, `/next`,
  `/handoff` and `/retro` for session continuity, and `/contribute`,
  `/review-pr` and `/release` for contribution and release work. The
  [skills](.agents/skills/) are shared with Claude Code through symlinks.

## Current state

Rust and Python expose `coincident_point_translation(fixed, moving)` and
batch solving for concentric, signed point-to-plane distance, revolute and
slider mates. `ShaftSpinSession` drives a seated shaft,
`SliderCrankSession` drives a grounded inline linkage by crank angle or
slider position, and `RevoluteChainSession` drives a grounded serial chain
with optional travel limits. `evaluate_revolute_chain` evaluates resolved
attachments at caller-supplied angles. The `assur-check` crate independently
measures candidate placements. Freedom reports distinguish common rigid
motions from internal DoF for each floating component. Cycle 1 is closed.
Cycle 2 has passed its analytic replay and the Assur-backed ArriX replay.
Cycle closure awaits review of the viewport replay against the charter.
[Roadmap](docs/ROADMAP.md)
