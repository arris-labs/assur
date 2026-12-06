# 0007. Floating component freedom

Use the authored hard mates as edges between bodies. Include isolated
bodies, and include grounded bodies when walking the graph. A component
floats exactly when all its bodies are free. Report it under its lowest
body ID, with members in ascending ID order. A self-mate leaves its
body's connectivity unchanged.

Each floating component has six common rigid motions. To measure
internal freedom, use the component's Jacobian columns with the
lowest-ID body's block omitted. This fixes a frame for the rank
calculation without changing any placement or iteration. Use the
existing assembly-wide Jacobian scale, pivot rule and rank cutoff from
[ADR 0003](0003-concentric-scaling-and-rank.md). Internal DoF is the
number of retained columns minus their rank. An isolated free body has
zero internal freedom.

At an exact regular solution, fixing one body removes the six common
motions from the component nullspace. At a tolerance-limited solution,
small residuals can perturb numerical rank in the original coordinates.
Keep the existing full-matrix mechanism and per-body numbers and
measure the component's internal freedom in the fixed frame. Near the
numerical cutoff, the aggregate and component counts can differ from
their exact-geometry relationship.

In the [disconnected fixture](../../tests/fixtures/disconnected.json),
mate 100 joins grounded body 10 and shaft 20, and mate 120 joins
floating bodies 30 and 40. The assembly has 18 free-body columns and
rank 8, giving mechanism DoF 10. The floating pair reports six common
rigid motions and two internal freedoms. Reversing the records leaves
the report identical. [Rust checks](../../crates/assur-check/tests/disconnected.rs)
