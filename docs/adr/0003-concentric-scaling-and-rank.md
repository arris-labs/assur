# 0003. Concentric residuals, scaling and rank

## Decision

Fix a characteristic length `L` from the authored assembly. Take the
largest of the linear tolerance, the norms of the local axis origins and
the distances of the initial body translations from the lowest-ID body's
initial translation. Bound it above by the largest finite `f64`.
The positive linear tolerance supplies a scale for an assembly with zero
length geometry. A uniform change of length units scales `L` and all
length inputs by the same factor within floating-point range.

Let `p_a` and `p_b` be the world axis origins and `d_a` and `d_b` be
the world unit directions. The scaled origin separation is
`s = (p_b − p_a)/L`. Form it by combining the relative translations and
the rotated local origins in scaled coordinates. The equality residual
has six dimensionless entries

```text
r_linear  = s × d_a
r_angular = d_b − d_a
```

In the world-frame update from [ADR 0001](0001-rigid-poses.md), write
`v_i = R_i o_i/L` for the scaled, rotated local origin of endpoint `i`.
The derivatives with respect to the two endpoint increments are

```text
δs         = u_b − u_a + ω_b × v_b − ω_a × v_a
δd_i       = ω_i × d_i
δr_linear  = δs × d_a + s × δd_a
δr_angular = δd_b − δd_a
```

Assemble one column block per free body for rank. When both endpoints name
one free body, add their contributions in its block. Measure linear deviation as
`L ‖r_linear‖` in caller units and angular deviation as
`2 atan2(‖r_angular‖, ‖d_b + d_a‖)` in radians. Use portable `libm`
for the angle. A mate satisfies the pose when both deviations fall at
or below their respective tolerances. The scaled equality residuals
drive the numerical iteration. The measurements determine convergence.

The batch solver minimizes the sum of squared residual entries in ascending
mate ID order. Its columns follow ascending free-body IDs. Each trial solves
`(J Jᵀ + λ I) y = −r` by Cholesky factorization, then applies the tangent
increment `Jᵀ y`. This is the damped least-squares solution with penalty
`λ ‖δ‖²` on the scaled tangent. Begin with `λ = 1e-3`. Accept a trial
when it satisfies every mate or reduces the squared residual norm.
Divide damping by ten on acceptance, down to `1e-12`, and multiply it by
ten on rejection, up to `1e12`. Rejected trials consume the caller's
iteration budget and preserve the last accepted placements. The default
budget is 64 trials. Check the initial placements before applying a trial,
including with a zero budget.

An unconverged report distinguishes an exhausted budget from a stalled
iteration. Return the last accepted placements with separate geometric
deviations per mate. An out-of-range deviation is absent. The
scaled residual can remain usable when the deviation in caller units
overflows.

For rank, normalize the scaled Jacobian by its largest absolute entry
and apply Gaussian elimination with complete pivoting. Choose the
largest absolute pivot in the remaining submatrix and break exact ties
by the first row and then column in the current order. Stop when the
largest remaining pivot is at or below `1e-10`. A zero matrix has rank
zero. Near rank loss, a pivot crossing the cutoff changes the reported
instantaneous nullity. Finite motion at such a pose requires separate
analysis.

Report freedom at satisfied poses. If the full Jacobian has rank `r`
and removing one free body's columns leaves rank `r_other`, its local
freedom is `6 − (r − r_other)`. The rank difference counts equality
constraints on that body's velocities after allowing the other bodies
to move. Both rank calculations use the full Jacobian's scale for the
cutoff. Clamp the body's result to its six tangent dimensions near the
cutoff.

## Worked fixture

The authored housing origin gives `L = √29 m` in the metre fixture and
`L = 1,000 √29 mm` after converting all lengths. Use inclusive linear
bounds of `1e-8 m` and `1e-5 mm` and an angular bound of `1e-8 rad`
in both variants. The initial deviations are `√5 m` and `π/6 rad`.
The aligned placement has four unit-magnitude pivots. Shaft translation
along +Z and rotation about +Z span its two remaining freedoms.

With central differences at tangent step `1e-5`, the maximum absolute
entry error was about `2.82e-11` at the displaced and tilted authored
pose and `2.91e-11` after also rotating the housing and giving the shaft
axis a local offset. Both unit variants passed the `1e-9` comparison
bound for all columns at both endpoints. A nearly dependent test
retained a pivot of approximately `1e-9` and dropped one of
approximately `1e-11`. [Concentric fixture](../../tests/fixtures/concentric.json)
· [Kernel tests](../../src/concentric.rs)

## Alternatives and consequences

Raw lengths would change the residual weighting and rank when a caller
converts units. The fixed length gives translation increments and
linear residual entries the same scale while leaving acceptance in
physical units. The directed chord has a smooth derivative through
alignment. A cross product alone would also vanish for opposite axes.
At an exactly flipped pose the chord has norm 2 and its angular
least-squares gradient is zero. A solve can stall at that pose, where
the measured deviation is π and the numerical outcome is inconclusive.
