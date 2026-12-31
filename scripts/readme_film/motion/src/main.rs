//! Works out what happens in the film at the top of README.md with this library: a robot
//! on four legs with an arm fetches a box from upstairs, as in the example
//! `headless_dog_errand`. Writes it as JSON, with the building, for `scene.py` to draw.
//!
//! ```bash
//! cargo run --release --manifest-path scripts/readme_film/motion/Cargo.toml
//! ```

#[path = "../../../../crates/rust_robotics/examples/support/building.rs"]
#[allow(dead_code)]
mod building;
#[path = "../../../../crates/rust_robotics/examples/support/errand.rs"]
#[allow(dead_code)]
mod errand;

use errand::{walls, Block, Errand, Moment, BAR, BUTTON, DOOR, HINGE, THING};
use rust_robotics::core::Point3D;
use rust_robotics::planning::walker::Stance;

fn list(values: &[f64]) -> String {
    let each: Vec<String> = values.iter().map(|v| format!("{v:.4}")).collect();
    format!("[{}]", each.join(","))
}

fn moment(m: &Moment) -> String {
    let pose = |p: nalgebra::Isometry3<f64>| {
        let (t, r) = (p.translation, p.rotation);
        list(&[t.x, t.y, t.z, r.w, r.i, r.j, r.k])
    };
    let feet: Vec<f64> = m.feet.iter().flat_map(|f| [f.x, f.y, f.z]).collect();
    format!(
        "{{\"what\":{:?},\"body\":{},\"feet\":{},\"arm\":{},\"thing\":{},\"rest\":{}}}",
        m.what,
        pose(m.body()),
        list(&feet),
        list(&m.arm),
        pose(m.thing),
        list(&[m.finger, m.door, m.lift[0], m.lift[1], m.cabin])
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let from = Stance {
        position: Point3D::new(14.0, 3.0, 0.0),
        yaw: 3.0,
    };
    let mut errand = Errand::new(from)?;
    errand.run()?;
    let block = |(name, low, high): &Block| format!("[{name:?},{},{}]", list(low), list(high));
    let blocks: Vec<String> = walls()
        .iter()
        .chain([&DOOR, &BAR, &BUTTON])
        .map(block)
        .collect();
    let moments: Vec<String> = errand.moments.iter().map(moment).collect();
    println!(
        "{{\"dt\":{},\"hinge\":{},\"box\":{},\n\"blocks\":[{}],\n\"moments\":[{}]}}",
        errand::DT,
        list(&HINGE),
        list(&THING),
        blocks.join(","),
        moments.join(",\n")
    );
    Ok(())
}
