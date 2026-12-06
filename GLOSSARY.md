# Glossary

The data model describes the point coincidence helper, assembly batch
solving, and the seated shaft and slider-crank drive sessions. The charter
describes general drag and drive behavior.
[Data model](docs/DATA-MODEL.md) · [Solve contracts](SEED.md#5-solve-and-verification-contracts)

| Term | Meaning |
| --- | --- |
| Placement | A rigid local-to-world transform. A point maps to `R p + t` and a direction maps to `R d`. |
| Grounded body | A body whose placement stays fixed during a solve. |
| Reference | Caller-identified, body-local analytic geometry used by a mate. |
| Mate | A caller-identified geometric relationship between references. |
| Signed point-to-plane distance | The projection of the vector from the plane origin to the point onto the plane's unit normal. The mate reports that distance minus its target. |
| Degrees of freedom (DoF) | The dimension of admissible motion. At a regular pose, local mechanism DoF comes from the rank of the scaled active equality Jacobian. Per-body DoF comes from projecting the mechanism nullspace onto that body. |
| Floating component | A connected set of mated bodies with no grounded body. An isolated free body also forms a floating component. |
| Internal DoF | The instantaneous mobility within a floating component after factoring out the six rigid motions shared by all members. |
| Drive | A temporary target for a motion coordinate. A shaft or crank angle adds one angular equality. A slider position adds one linear equality. |
| Dead centre | A slider-crank pose at which slider position has zero first-order change along the crank's allowed motion. |
| Spin phase | The right-handed principal angle between the registered bore and shaft directions projected onto the plane normal to the grounded bore. |
| Release | Clear the active drive target, preserve the accepted placements and measure freedom with the authored hard mates. |
| Drag | A temporary target used to choose a nearby pose while satisfying the hard mates. |
| Independent checker | Geometric measurements of a candidate pose against the authored assembly, with violations keyed by caller IDs. |
