use assur::{Assembly, AxisReference, Body, ConcentricMate, Pose, Tolerances};
use serde::Deserialize;

const FIXTURE: &str = include_str!("concentric.json");

pub fn concentric_fixture() -> (Assembly, Vec<Candidate>) {
    let fixture: Fixture = serde_json::from_str(FIXTURE).expect("valid concentric fixture JSON");
    let AssemblyRecord {
        bodies,
        references,
        mates,
        tolerances,
    } = fixture.assembly;
    let assembly = Assembly {
        bodies: bodies
            .into_iter()
            .map(|body| Body {
                id: body.id,
                grounded: body.grounded,
                pose: body.pose.into(),
            })
            .collect(),
        references: references
            .into_iter()
            .map(|axis| AxisReference {
                id: axis.id,
                body: axis.body,
                origin: axis.origin,
                direction: axis.direction,
            })
            .collect(),
        mates: mates
            .into_iter()
            .map(|mate| ConcentricMate {
                id: mate.id,
                reference_a: mate.reference_a,
                reference_b: mate.reference_b,
            })
            .collect(),
        tolerances: Tolerances {
            linear: tolerances.linear,
            angular: tolerances.angular,
        },
    };
    (assembly, fixture.candidates)
}

pub fn scale_assembly_lengths(assembly: &mut Assembly, scale: f64) {
    for body in &mut assembly.bodies {
        body.pose = scale_pose_lengths(body.pose, scale);
    }
    for axis in &mut assembly.references {
        axis.origin = axis.origin.map(|value| value * scale);
    }
    assembly.tolerances.linear *= scale;
}

pub fn scale_pose_lengths(mut pose: Pose, scale: f64) -> Pose {
    pose.translation = pose.translation.map(|value| value * scale);
    pose
}

#[derive(Deserialize)]
struct Fixture {
    assembly: AssemblyRecord,
    candidates: Vec<Candidate>,
}

#[derive(Deserialize)]
struct AssemblyRecord {
    bodies: Vec<BodyRecord>,
    references: Vec<AxisReferenceRecord>,
    mates: Vec<MateRecord>,
    tolerances: TolerancesRecord,
}

#[derive(Deserialize)]
struct BodyRecord {
    id: u64,
    grounded: bool,
    pose: PoseRecord,
}

#[derive(Deserialize)]
struct AxisReferenceRecord {
    id: u64,
    body: u64,
    origin: [f64; 3],
    direction: [f64; 3],
}

#[derive(Deserialize)]
struct MateRecord {
    id: u64,
    reference_a: u64,
    reference_b: u64,
}

#[derive(Deserialize)]
struct TolerancesRecord {
    linear: f64,
    angular: f64,
}

#[derive(Deserialize)]
pub struct PoseRecord {
    translation: [f64; 3],
    rotation: [f64; 4],
}

impl From<PoseRecord> for Pose {
    fn from(pose: PoseRecord) -> Self {
        Self {
            translation: pose.translation,
            rotation: pose.rotation,
        }
    }
}

#[derive(Deserialize)]
pub struct Candidate {
    pub name: String,
    pub shaft_pose: PoseRecord,
    pub linear_deviation: f64,
    pub angular_deviation: f64,
    pub satisfied: bool,
}
