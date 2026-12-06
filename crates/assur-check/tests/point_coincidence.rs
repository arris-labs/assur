use assur::{SolveOptions, SolveOutcome, solve_mixed};
use assur_check::check_mixed;

#[path = "../../../tests/fixtures/point_coincidence.rs"]
mod support;

#[allow(dead_code)]
#[path = "../../../tests/fixtures/concentric.rs"]
mod concentric;

use concentric::scale_pose_lengths;
use support::point_fixture;

#[test]
fn three_planes_fix_the_point_and_leave_all_rotations_free() {
    for scale in [1.0, 1000.0] {
        let (assembly, candidates) = point_fixture(scale);
        let report = solve_mixed(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(report.outcome, SolveOutcome::Satisfied);
        let freedom = report.freedom.as_ref().unwrap();
        assert_eq!((freedom.rank, freedom.mechanism_dof), (3, 3));
        assert_eq!(freedom.body_dof, [(10, 0), (20, 3)].into());
        assert!(freedom.floating_components.is_empty());
        assert!(
            check_mixed(&assembly, &report.placements)
                .unwrap()
                .is_satisfied()
        );

        for candidate in candidates {
            let mut placements = report.placements.clone();
            placements.insert(20, scale_pose_lengths(candidate.pose.into(), scale));
            let checked = check_mixed(&assembly, &placements).unwrap();
            assert!(checked.grounded_violations.is_empty(), "{}", candidate.name);
            let deviations: Vec<_> = checked
                .mates
                .iter()
                .filter(|mate| !mate.satisfied)
                .map(|mate| mate.mate)
                .collect();
            assert_eq!(deviations, candidate.violations, "{}", candidate.name);
        }
    }
}
