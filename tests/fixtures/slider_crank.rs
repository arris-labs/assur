use assur::{
    AxisReference, Body, BodyId, FrameReference, Mate, MateId, MixedAssembly, Placements, Pose,
    Reference, ReferenceId, RevoluteMate, SliderMate, Tolerances,
};
use serde::Deserialize;
use std::f64::consts::PI;

const FIXTURE: &str = include_str!("slider-crank.json");

pub struct SliderCrankFixture {
    pub bodies: [Body; 4],
    pub revolutes: [Joint<AxisReference>; 3],
    pub slider: Joint<FrameReference>,
    pub ground_direction: [f64; 3],
    pub crank_direction: [f64; 3],
    pub tolerances: Tolerances,
}

pub struct Joint<Attachment> {
    pub id: MateId,
    pub a: Attachment,
    pub b: Attachment,
}

impl SliderCrankFixture {
    pub fn assembly(&self) -> MixedAssembly {
        let revolutes = self.revolutes.iter();
        let references = revolutes
            .clone()
            .flat_map(|joint| [Reference::Axis(joint.a), Reference::Axis(joint.b)])
            .chain([
                Reference::Frame(self.slider.a),
                Reference::Frame(self.slider.b),
            ])
            .collect();
        let mates = revolutes
            .map(|joint| {
                Mate::Revolute(RevoluteMate {
                    id: joint.id,
                    reference_a: joint.a.id,
                    reference_b: joint.b.id,
                })
            })
            .chain([Mate::Slider(SliderMate {
                id: self.slider.id,
                reference_a: self.slider.a.id,
                reference_b: self.slider.b.id,
            })])
            .collect();
        MixedAssembly {
            bodies: self.bodies.to_vec(),
            references,
            mates,
            tolerances: self.tolerances,
        }
    }

    pub fn lengths(&self) -> (f64, f64) {
        (self.revolutes[1].a.origin[0], self.revolutes[2].a.origin[0])
    }

    /// Closed-form oracle in the ground frame of the authored fixture.
    pub fn analytic_placements(&self, angle: f64) -> Placements {
        let (crank_radius, rod_length) = self.lengths();
        let (cosine, sine, crank_rotation) = if angle == 0.0 {
            (1.0, 0.0, Pose::IDENTITY.rotation)
        } else if angle.abs() == PI {
            (-1.0, 0.0, [0.0, 0.0, 0.0, 1.0])
        } else {
            (libm::cos(angle), libm::sin(angle), rotation_z(angle))
        };
        let pin = [crank_radius * cosine, crank_radius * sine, 0.0];
        let rod_x = libm::sqrt(rod_length * rod_length - pin[1] * pin[1]);
        let rod_angle = libm::atan2(-pin[1], rod_x);
        let crank_pose = Pose {
            rotation: crank_rotation,
            ..Pose::IDENTITY
        };
        let rod_pose = Pose {
            translation: pin,
            rotation: rotation_z(rod_angle),
        };
        let slider_pose = Pose {
            translation: [pin[0] + rod_x, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        Placements::from([
            (self.revolutes[0].a.body, Pose::IDENTITY),
            (self.revolutes[0].b.body, crank_pose),
            (self.revolutes[1].b.body, rod_pose),
            (self.slider.b.body, slider_pose),
        ])
    }
}

fn rotation_z(angle: f64) -> [f64; 4] {
    [libm::cos(0.5 * angle), 0.0, 0.0, libm::sin(0.5 * angle)]
}

pub fn slider_crank_fixture(units_per_metre: f64) -> SliderCrankFixture {
    let fixture: Fixture = serde_json::from_str(FIXTURE).expect("valid slider-crank fixture JSON");
    let scale = |coordinates: [f64; 3]| coordinates.map(|value| value * units_per_metre);
    let axis = |raw: Axis| AxisReference {
        id: raw.id,
        body: raw.body,
        origin: scale(raw.origin),
        direction: raw.direction,
    };
    let frame = |raw: Frame| FrameReference {
        id: raw.id,
        body: raw.body,
        origin: scale(raw.origin),
        rotation: raw.rotation,
    };
    SliderCrankFixture {
        bodies: fixture.bodies.map(|raw| Body {
            id: raw.id,
            pose: Pose {
                translation: scale(raw.translation),
                rotation: raw.rotation,
            },
            grounded: raw.grounded,
        }),
        revolutes: fixture.revolutes.map(|raw| Joint {
            id: raw.id,
            a: axis(raw.a),
            b: axis(raw.b),
        }),
        slider: Joint {
            id: fixture.slider.id,
            a: frame(fixture.slider.a),
            b: frame(fixture.slider.b),
        },
        ground_direction: fixture.ground_direction,
        crank_direction: fixture.crank_direction,
        tolerances: Tolerances {
            linear: fixture.linear_tolerance * units_per_metre,
            angular: fixture.angular_tolerance,
        },
    }
}

#[derive(Deserialize)]
struct Fixture {
    bodies: [AuthoredBody; 4],
    revolutes: [AuthoredJoint<Axis>; 3],
    slider: AuthoredJoint<Frame>,
    ground_direction: [f64; 3],
    crank_direction: [f64; 3],
    linear_tolerance: f64,
    angular_tolerance: f64,
}

#[derive(Deserialize)]
struct AuthoredBody {
    id: BodyId,
    grounded: bool,
    translation: [f64; 3],
    rotation: [f64; 4],
}

#[derive(Deserialize)]
struct AuthoredJoint<Attachment> {
    id: MateId,
    a: Attachment,
    b: Attachment,
}

#[derive(Deserialize)]
struct Axis {
    id: ReferenceId,
    body: BodyId,
    origin: [f64; 3],
    direction: [f64; 3],
}

#[derive(Deserialize)]
struct Frame {
    id: ReferenceId,
    body: BodyId,
    origin: [f64; 3],
    rotation: [f64; 4],
}
