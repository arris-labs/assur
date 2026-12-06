# 0004. Signed point-to-plane distance

## Decision

A signed point-to-plane mate takes a directed plane as endpoint A and a
point as endpoint B. Both are body-local records. Use the plane's unit
normal, with positive distance on the side it points toward. The target
is a finite signed length in caller units. Reversing the normal reverses
the measured distance. Reversing the target as well preserves the set of
solutions and reverses the signed error.

Extend the fixed characteristic length `L` from
[ADR 0003](0003-concentric-scaling-and-rank.md) with the norms of the local
plane origins and points and the magnitudes of the signed targets. Let
`p_a` and `p_b` be the world plane origin and world point, `n` the world
plane unit normal and `v_a` and `v_b` the rotated local offsets divided
by `L`. With body translations `t_a` and `t_b`, form the separation as

```text
s = (p_b − p_a)/L = (t_b − t_a)/L + (v_b − v_a)
r = n · s − distance/L
```

Subtract translations before scaling when the difference is finite, and
subtract scaled translations when the unscaled difference overflows.
Combining the relative translations and the rotated offsets preserves
small offsets at a large common world translation.

Using the body-origin update from [ADR 0001](0001-rigid-poses.md), the
variation is

```text
δs = u_b − u_a + ω_b × v_b − ω_a × v_a
δn = ω_a × n
δr = n · δs + δn · s
```

The scalar triple product gives each endpoint block with translation
columns first and rotation columns second.

```text
J_a = [−n, n × s − v_a × n]
J_b = [ n, v_b × n]
```

Assemble one row for each shoulder mate and six for each concentric mate,
all in ascending mate ID order. Keep the column order by free body ID and
omit grounded columns. Endpoints on the same body give a rigidly
invariant distance. Evaluate that case in the common local frame and use
an exact zero Jacobian row to prevent roundoff from adding rank.

Compute the signed linear deviation in caller units and leave the angular
deviation absent. Normalize the transformed plane normal for this
measurement to account for roundoff from rotation. A shoulder satisfies
the pose when the absolute linear deviation is at or below the linear
tolerance. Measuring in caller units keeps rounding from the optimization
scale out of the tolerance comparison.
The independent checker projects the relative rotated geometry onto the
transformed plane normal in caller units and subtracts the target. Endpoints
on one body are measured in their common local frame. If an intermediate
calculation overflows, each implementation retries with lengths scaled by a
power of two and converts the signed error back to caller units. For an
out-of-range error, the solver reports an absent deviation and can still
use a finite scaled row and residual. It retains the last accepted finite
placements. An out-of-range checker measurement returns an error naming
the mate.
[Independent checker contract](0002-independent-checker.md)

## Worked fixture

The housing shoulder plane runs through `(5, 0, 2)` with normal +Z.
An aligned shaft with its seat point at z = 3 has signed deviation +1
at target 0, while z = 1 gives −1. Target −1 seats the shaft at z = 1
and leaves its spin freedom. The mixed solve has rank 5 in metres and
millimetres. The isolated shoulder has rank 1 with one grounded body
and rank 0 with both endpoints on one free body. At a shared world z
of `2^53`, a one-unit local offset along +Z gives a deviation of +1 at
a zero target.
[Shared fixture](../../tests/fixtures/shoulder.json) ·
[Solve and checker tests](../../crates/assur-check/tests/shoulder.rs)

The derivative test rotates both endpoints, gives each a nonzero local
offset, and evaluates a displaced point with a tangential component of
separation. The `δn · s` term captures the change in distance when the
plane rotates. Central differences at tangent step `1e-5` give a maximum
absolute error of about `1.40e-11` in both metres and millimetres across
all six columns of each endpoint block. The acceptance bound is
`1e-9`. [Shoulder kernel tests](../../src/shoulder.rs)
