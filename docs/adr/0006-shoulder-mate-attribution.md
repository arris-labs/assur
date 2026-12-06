# 0006. Shoulder mate attribution

Cycle 1 needs a caller to distinguish a duplicate shoulder edit from an
incompatible one. Mates 101, 102 and 103 use plane 12 and point 22. Targets
0 and 0 leave the shaft seated with one spin DoF. Targets 0 and 1 m have
disjoint acceptance bands at the fixture's linear tolerance of 1e-8 m.
Either target alone is compatible with concentric mate 100.

Group validated signed point-to-plane mates by the ordered plane and point
IDs. On satisfied reports, map each equal-target duplicate to the smallest
mate ID with that target. Signed zeros compare equal. Keep all measurements
and compute freedom from the existing equality Jacobian.

Before iterating, compare the distance between targets to twice a
conservatively widened linear tolerance. Include outward rounding for the
inclusive deviation comparison and a subnormal margin for the power-of-two
overflow recovery in ADR 0004. A rounded gap must strictly exceed the
representable bound. An unrepresentable bound or a gap too close to certify
falls through to the ordinary solve. Report the lexicographically first
certified pair, the authored placements and their measurements, and no
freedom. Validation precedes attribution. A zero solve budget still allows
a direct certificate.

This uses group extrema to locate the first participating mate and one
scan to pick its partner. A subset search would need a separate proof of
infeasibility and a deterministic search budget. Direct attribution needs
no subset solves. General rank-based redundancy and conflicts involving
different measurements require further evidence and a separate decision.
