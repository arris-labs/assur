# Architecture

## Implemented

The root `assur` crate owns the point coincidence computation, typed errors
and doctest. The optional PyO3 module calls that same function and maps its
typed errors to `ValueError`. Maturin builds the Python wheel with the inline
type stub. [Rust](../src/lib.rs) · [Python](../src/python.rs) · [Packaging](../pyproject.toml)

## Planned assembly boundary

A consumer resolves the bore and shoulder on housing 10 and the axis and
seat point on shaft 20, then supplies their IDs, body-local geometry and
initial placements. Assur solves the supplied assembly and reports
placements and per-mate outcomes. The consumer owns geometry extraction,
selection repair, persistence and whether to apply the placements.

An interactive session will keep its last accepted placements as the start
for the next drag or drive. A rejected step preserves that state for retry.
An independent `assur-check` crate will measure an authored assembly
against candidate placements. The shared input types must allow an
acyclic crate graph and independent measurement code.
[Charter boundary](../SEED.md#3-the-assembly-boundary) ·
[Solve contracts](../SEED.md#5-solve-and-verification-contracts)
