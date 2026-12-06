use assur::{
    AxisReference, Body, ConcentricMate, FloatingComponentFreedom, Pose, SolveOptions,
    SolveOutcome, solve,
};

#[path = "../../../tests/fixtures/disconnected.rs"]
mod support;

#[allow(dead_code)]
#[path = "../../../tests/fixtures/concentric.rs"]
mod concentric;

use support::disconnected_fixture;

#[test]
fn separates_common_rigid_motion_from_internal_freedom() {
    for scale in [1.0, 1000.0] {
        let mut assembly = disconnected_fixture(scale);
        let report = solve(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(report.outcome, SolveOutcome::Satisfied);
        let freedom = report.freedom.as_ref().unwrap();
        assert_eq!((freedom.rank, freedom.mechanism_dof), (8, 10));
        assert_eq!(
            freedom.body_dof,
            [(10, 0), (20, 2), (30, 6), (40, 6)].into()
        );
        assert_eq!(
            freedom.floating_components,
            [(
                30,
                FloatingComponentFreedom {
                    bodies: vec![30, 40],
                    rigid_dof: 6,
                    internal_dof: 2
                }
            )]
            .into()
        );
        assert!(
            assur_check::check(&assembly, &report.placements)
                .unwrap()
                .is_satisfied()
        );

        assembly.bodies.reverse();
        assembly.references.reverse();
        assembly.mates.reverse();
        assert_eq!(solve(&assembly, SolveOptions::default()).unwrap(), report);
    }
}

#[test]
fn includes_isolated_and_self_mated_bodies_and_walks_through_ground() {
    let mut assembly = disconnected_fixture(1.0);
    // Attach body 40 to the grounded bore. Body 30 reaches ground through 40.
    assembly.mates.push(ConcentricMate {
        id: 130,
        reference_a: 11,
        reference_b: 41,
    });
    assembly.bodies.extend([50, 60].map(|id| Body {
        id,
        pose: Pose::IDENTITY,
        grounded: false,
    }));
    assembly.references.push(AxisReference {
        id: 51,
        body: 50,
        origin: [0.0; 3],
        direction: [0.0, 0.0, 1.0],
    });
    assembly.mates.push(ConcentricMate {
        id: 140,
        reference_a: 51,
        reference_b: 51,
    });
    let report = solve(&assembly, SolveOptions::default()).unwrap();
    assert_eq!(report.outcome, SolveOutcome::Satisfied);
    assert_eq!(
        report.freedom.unwrap().floating_components,
        [50, 60]
            .map(|id| (
                id,
                FloatingComponentFreedom {
                    bodies: vec![id],
                    rigid_dof: 6,
                    internal_dof: 0,
                }
            ))
            .into()
    );
    assert!(
        assur_check::check(&assembly, &report.placements)
            .unwrap()
            .is_satisfied()
    );
}

#[test]
fn measures_internal_freedom_at_a_tolerance_limited_pose() {
    let mut assembly = disconnected_fixture(1.0);
    let aligned = solve(&assembly, SolveOptions::default()).unwrap();
    for body in &mut assembly.bodies {
        body.pose = aligned.placements[&body.id];
    }
    let shaft = assembly
        .bodies
        .iter_mut()
        .find(|body| body.id == 40)
        .unwrap();
    shaft.pose.translation[0] += 5e-9;
    let report = solve(&assembly, SolveOptions { max_iterations: 0 }).unwrap();
    assert_eq!(report.outcome, SolveOutcome::Satisfied);
    let component = &report.freedom.unwrap().floating_components[&30];
    assert_eq!((component.rigid_dof, component.internal_dof), (6, 2));
}
