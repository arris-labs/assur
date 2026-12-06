# Glossary

The point coincidence helper is implemented. The assembly terms record the
[charter's planned contracts](SEED.md#5-solve-and-verification-contracts).

| Term | Meaning |
| --- | --- |
| Placement | A rigid local-to-world transform. A point maps to `R p + t` and a direction maps to `R p`. |
| Grounded body | A body whose placement stays fixed during a solve. |
| Reference | Caller-identified, body-local analytic geometry used by a mate. |
| Mate | A caller-identified geometric relationship between references. |
| Degrees of freedom (DoF) | The dimension of admissible motion. At a regular pose, local mechanism DoF comes from the rank of the scaled active equality Jacobian. Per-body DoF comes from projecting the mechanism nullspace onto that body. |
| Drive | A prescription for a joint coordinate. |
| Drag | A temporary target used to choose a nearby pose while satisfying the hard mates. |
| Independent checker | Geometric measurements of a candidate pose against the authored assembly, with violations keyed by caller IDs. |
