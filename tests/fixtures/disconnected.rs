use assur::Assembly;
use serde::Deserialize;

#[allow(dead_code)]
#[path = "concentric.rs"]
mod concentric;

use concentric::{concentric_fixture, scale_assembly_lengths};

#[derive(Deserialize)]
struct Edit {
    floating_id_offset: u64,
    floating_translation: [f64; 3],
}

pub fn disconnected_fixture(scale: f64) -> Assembly {
    let edit: Edit =
        serde_json::from_str(include_str!("disconnected.json")).expect("valid disconnected edit");
    let (mut assembly, _) = concentric_fixture();
    let mut floating = assembly.clone();
    for body in &mut floating.bodies {
        body.id += edit.floating_id_offset;
        body.grounded = false;
        for (coordinate, offset) in body
            .pose
            .translation
            .iter_mut()
            .zip(edit.floating_translation)
        {
            *coordinate += offset;
        }
    }
    for reference in &mut floating.references {
        reference.id += edit.floating_id_offset;
        reference.body += edit.floating_id_offset;
    }
    for mate in &mut floating.mates {
        mate.id += edit.floating_id_offset;
        mate.reference_a += edit.floating_id_offset;
        mate.reference_b += edit.floating_id_offset;
    }
    assembly.bodies.extend(floating.bodies);
    assembly.references.extend(floating.references);
    assembly.mates.extend(floating.mates);
    scale_assembly_lengths(&mut assembly, scale);
    assembly
}
