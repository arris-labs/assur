use assur::{
    Mate, MateId, MixedAssembly, PlaneReference, PointReference, Reference,
    SignedPointPlaneDistanceMate,
};
use serde::Deserialize;

#[allow(dead_code)]
#[path = "concentric.rs"]
pub mod concentric;

pub use concentric::scale_pose_lengths;
use concentric::{PoseRecord, concentric_fixture};

const FIXTURE: &str = include_str!("shoulder.json");

pub fn shoulder_fixture() -> (MixedAssembly, Vec<Candidate>) {
    let (base, _) = concentric_fixture();
    let Fixture {
        plane,
        point,
        mate,
        candidates,
        ..
    } = serde_json::from_str(FIXTURE).expect("valid shoulder fixture JSON");
    let mut references: Vec<_> = base.references.into_iter().map(Reference::Axis).collect();
    references.push(Reference::Plane(PlaneReference {
        id: plane.id,
        body: plane.body,
        origin: plane.origin,
        normal: plane.normal,
    }));
    references.push(Reference::Point(PointReference {
        id: point.id,
        body: point.body,
        point: point.point,
    }));
    let mut mates: Vec<_> = base.mates.into_iter().map(Mate::Concentric).collect();
    mates.push(Mate::SignedPointPlaneDistance(
        SignedPointPlaneDistanceMate {
            id: mate.id,
            plane: mate.plane,
            point: mate.point,
            distance: mate.distance,
        },
    ));
    (
        MixedAssembly {
            bodies: base.bodies,
            references,
            mates,
            tolerances: base.tolerances,
        },
        candidates,
    )
}

pub fn scale_mixed_assembly_lengths(assembly: &mut MixedAssembly, scale: f64) {
    for body in &mut assembly.bodies {
        body.pose = scale_pose_lengths(body.pose, scale);
    }
    for reference in &mut assembly.references {
        let coordinates = match reference {
            Reference::Axis(axis) => &mut axis.origin,
            Reference::Plane(plane) => &mut plane.origin,
            Reference::Point(point) => &mut point.point,
            Reference::Frame(frame) => &mut frame.origin,
        };
        *coordinates = coordinates.map(|value| value * scale);
    }
    for mate in &mut assembly.mates {
        if let Mate::SignedPointPlaneDistance(shoulder) = mate {
            shoulder.distance *= scale;
        }
    }
    assembly.tolerances.linear *= scale;
}

#[derive(Deserialize)]
struct Fixture {
    plane: PlaneRecord,
    point: PointRecord,
    mate: MateRecord,
    edits: [MateRecord; 2],
    candidates: Vec<Candidate>,
}

#[derive(Deserialize)]
struct PlaneRecord {
    id: u64,
    body: u64,
    origin: [f64; 3],
    normal: [f64; 3],
}

#[derive(Deserialize)]
struct PointRecord {
    id: u64,
    body: u64,
    point: [f64; 3],
}

#[derive(Deserialize)]
struct MateRecord {
    id: u64,
    plane: u64,
    point: u64,
    distance: f64,
}

#[derive(Deserialize)]
pub struct Candidate {
    pub name: String,
    pub shaft_pose: PoseRecord,
    pub shoulder_deviation: f64,
    pub axis_angle: f64,
    pub violated_mates: Vec<MateId>,
}

#[allow(dead_code)]
pub fn shoulder_edits() -> [SignedPointPlaneDistanceMate; 2] {
    let fixture: Fixture = serde_json::from_str(FIXTURE).expect("valid shoulder fixture JSON");
    fixture.edits.map(|mate| SignedPointPlaneDistanceMate {
        id: mate.id,
        plane: mate.plane,
        point: mate.point,
        distance: mate.distance,
    })
}
