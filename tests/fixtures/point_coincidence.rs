use assur::{
    Mate, MateId, MixedAssembly, PlaneReference, PointReference, Reference,
    SignedPointPlaneDistanceMate,
};
use serde::Deserialize;

#[allow(dead_code)]
#[path = "concentric.rs"]
mod concentric;

pub use concentric::scale_pose_lengths;
use concentric::{PoseRecord, concentric_fixture, scale_assembly_lengths};

#[derive(Deserialize)]
struct Fixture {
    target: [f64; 3],
    moving_point: [f64; 3],
    planes: Vec<Plane>,
    candidates: Vec<Candidate>,
}

#[derive(Deserialize)]
struct Plane {
    reference: u64,
    mate: MateId,
    normal: [f64; 3],
}

#[derive(Deserialize)]
pub struct Candidate {
    pub name: String,
    pub pose: PoseRecord,
    pub violations: Vec<MateId>,
}

pub fn point_fixture(scale: f64) -> (MixedAssembly, Vec<Candidate>) {
    let fixture: Fixture = serde_json::from_str(include_str!("point-coincidence.json"))
        .expect("valid point coincidence fixture");
    let (mut base, _) = concentric_fixture();
    scale_assembly_lengths(&mut base, scale);
    let mut references = vec![Reference::Point(PointReference {
        id: 21,
        body: 20,
        point: fixture.moving_point.map(|coordinate| coordinate * scale),
    })];
    let mut mates = Vec::new();
    for plane in fixture.planes {
        references.push(Reference::Plane(PlaneReference {
            id: plane.reference,
            body: 10,
            origin: fixture.target.map(|coordinate| coordinate * scale),
            normal: plane.normal,
        }));
        mates.push(Mate::SignedPointPlaneDistance(
            SignedPointPlaneDistanceMate {
                id: plane.mate,
                plane: plane.reference,
                point: 21,
                distance: 0.0,
            },
        ));
    }
    (
        MixedAssembly {
            bodies: base.bodies,
            tolerances: base.tolerances,
            references,
            mates,
        },
        fixture.candidates,
    )
}
