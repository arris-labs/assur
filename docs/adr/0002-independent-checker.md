# 0002. Independent assembly checker

## Decision

`assur-check` depends on `assur` for public records and their validation.
The caller supplies the authored assembly and a placement map whose keys
match exactly the assembly's body IDs. The checker validates each pose,
identifies any grounded bodies that moved and measures mates in ascending
mate ID order. A grounded pose accepts the two quaternion signs and either
sign of zero for otherwise equal coordinates.

For concentric mates, independently transform both axis origins and unit
directions to world coordinates. Measure the distance from the second
origin to the first axis line, `‖(p_b − p_a) × d_a‖`, and the angle
`atan2(‖d_a × d_b‖, d_a · d_b)`. Compare each measurement with its own
inclusive tolerance in caller length units or radians. Inspecting the
second origin against the first axis gives the linear deviation a fixed
meaning even when the directions differ. Compute the separation from
relative translations plus relative rotated origins to retain small offsets
far from the world origin. When that arithmetic overflows, try forming the
individual world origins first. The portable `libm` implementation provides
`atan2` across targets. Report a typed error with the mate ID when a
measurement lies outside floating-point range.

## Worked fixture

In the concentric fixture, mount reference 11 on housing 10 and
reference 21 on shaft 20. Both mate 100 measurements vanish at the aligned
case. An axial shift and a quarter turn about +Z preserve both measurements.
The displaced candidate has a lateral deviation of 1 m and zero angular
deviation. The flipped candidate has zero lateral deviation and an angular
deviation of π radians. Both violations name mate 100, references 11 and 21,
and bodies 10 and 20. [Concentric fixture](../../tests/fixtures/concentric.json)

At a common world x coordinate of `2^53`, a one-unit local lateral offset
still yields a deviation of 1 in the checker. The checker can also measure
coincident world origins when independently subtracting body translations
or local offsets would overflow. [Checker regressions](../../crates/assur-check/tests/concentric.rs)

## Alternatives and consequences

Reusing solver residuals or convergence status would reproduce their
assumptions in verification, including any error that caused a corrupted
pose to be accepted. A separate crate shares the public validation and
measurements' tolerance inputs and has its own world transforms and
geometric calculations. The dependency points from the checker to the
facade, so the solver runs without the checker. Fixture deserialization is
a development dependency and the replay schema can evolve with the tests.
