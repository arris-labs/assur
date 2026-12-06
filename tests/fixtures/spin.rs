use assur::{BodyId, MateId, MixedAssembly, Pose, ShaftSpinRejection, ShaftSpinSpec};
use serde::Deserialize;
use std::collections::BTreeMap;

#[allow(dead_code)]
#[path = "shoulder.rs"]
pub mod shoulder;

use shoulder::{scale_mixed_assembly_lengths, scale_pose_lengths, shoulder_fixture};

const FIXTURE: &str = include_str!("spin.json");

pub struct SpinFixture {
    pub batch_assembly: MixedAssembly,
    pub spec: ShaftSpinSpec,
    pub housing: BodyId,
    pub shaft: BodyId,
    pub seated_pose: Pose,
    pub flipped_rotation: [f64; 4],
    pub axial_corruption: f64,
    pub marker: [f64; 3],
    pub quarter_turn_marker: [f64; 3],
    pub marker_tolerance: f64,
    pub quarter_turn: Vec<SpinStep>,
    pub wrap: Vec<SpinStep>,
}

impl SpinFixture {
    pub fn seated_assembly(&self) -> MixedAssembly {
        let mut assembly = self.batch_assembly.clone();
        assembly
            .bodies
            .iter_mut()
            .find(|body| body.id == self.shaft)
            .expect("authored shaft body")
            .pose = self.seated_pose;
        assembly
    }
}

pub fn spin_fixture(scale: f64) -> SpinFixture {
    let fixture: Fixture = serde_json::from_str(FIXTURE).expect("valid spin fixture JSON");
    let (mut batch_assembly, candidates) = shoulder_fixture();
    scale_mixed_assembly_lengths(&mut batch_assembly, scale);
    let candidates: BTreeMap<_, _> = candidates
        .into_iter()
        .map(|candidate| (candidate.name, Pose::from(candidate.shaft_pose)))
        .collect();
    let seated_pose = candidates[&fixture.seated_candidate];
    let flipped_pose = candidates[&fixture.flipped_candidate];
    SpinFixture {
        batch_assembly,
        spec: ShaftSpinSpec {
            concentric_mate: fixture.registration.concentric_mate,
            shoulder_mate: fixture.registration.shoulder_mate,
            bore_direction: fixture.registration.bore_direction,
            shaft_direction: fixture.registration.shaft_direction,
        },
        housing: fixture.housing,
        shaft: fixture.shaft,
        seated_pose: scale_pose_lengths(seated_pose, scale),
        flipped_rotation: flipped_pose.rotation,
        axial_corruption: fixture.axial_corruption * scale,
        marker: fixture.marker.map(|value| value * scale),
        quarter_turn_marker: fixture.quarter_turn_marker.map(|value| value * scale),
        marker_tolerance: fixture.marker_tolerance * scale,
        quarter_turn: fixture.quarter_turn,
        wrap: fixture.wrap,
    }
}

#[derive(Deserialize)]
struct Fixture {
    housing: BodyId,
    shaft: BodyId,
    registration: Registration,
    seated_candidate: String,
    flipped_candidate: String,
    axial_corruption: f64,
    marker: [f64; 3],
    quarter_turn_marker: [f64; 3],
    marker_tolerance: f64,
    quarter_turn: Vec<SpinStep>,
    wrap: Vec<SpinStep>,
}

#[derive(Deserialize)]
struct Registration {
    concentric_mate: MateId,
    shoulder_mate: MateId,
    bore_direction: [f64; 3],
    shaft_direction: [f64; 3],
}

#[derive(Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum SpinStep {
    Drive {
        name: String,
        target: f64,
        max_iterations: Option<usize>,
        rejection: Option<Rejection>,
        expected_increment: Option<f64>,
    },
    Release {
        name: String,
    },
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Rejection {
    BranchAmbiguity,
    IterationLimit,
}

impl From<Rejection> for ShaftSpinRejection {
    fn from(rejection: Rejection) -> Self {
        match rejection {
            Rejection::BranchAmbiguity => Self::BranchAmbiguity,
            Rejection::IterationLimit => Self::IterationLimit,
        }
    }
}
