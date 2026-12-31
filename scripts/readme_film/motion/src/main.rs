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

use std::sync::Arc;

use rust_robotics::core::Point3D;

use errand::{walls, Block, Errand, Moment, BAR, BUTTON, DOOR, HINGE, THING};

fn list(values: &[f64]) -> String {
    let each: Vec<String> = values.iter().map(|v| format!("{v:.4}")).collect();
    format!("[{}]", each.join(","))
}

/// `way` is the number of the way that it follows.
fn moment(m: &Moment, way: usize) -> String {
    let pose = |p: nalgebra::Isometry3<f64>| {
        let (t, r) = (p.translation, p.rotation);
        list(&[t.x, t.y, t.z, r.w, r.i, r.j, r.k])
    };
    let feet: Vec<f64> = m.feet.iter().flat_map(|f| [f.x, f.y, f.z]).collect();
    let steps = m.steps.iter().map(|p| match p {
        Some(p) => list(&[p.x, p.y, p.z]),
        None => "null".to_owned(),
    });
    let steps: Vec<String> = steps.collect();
    format!(
        "{{\"steps\":[{}],\"way\":{way},\"hand\":{},\"speeds\":{},\"what\":{:?},\"body\":{},\"feet\":{},\"arm\":{},\"thing\":{},\"rest\":{}}}",
        steps.join(","),
        m.by_hand,
        list(&[m.sent.ahead, m.sent.turn, m.speed.ahead, m.speed.turn]),
        m.what,
        pose(m.body()),
        list(&feet),
        list(&m.arm),
        pose(m.thing),
        list(&[m.finger, m.door, m.lift[0], m.lift[1], m.cabin])
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut errand = Errand::new(errand::settings())?;
    errand.run()?;
    let block = |(name, low, high): &Block| format!("[{name:?},{},{}]", list(low), list(high));
    let blocks: Vec<String> = walls()
        .iter()
        .chain([&DOOR, &BAR, &BUTTON])
        .map(block)
        .collect();
    let points = |points: &[Point3D]| {
        let each = points
            .iter()
            .map(|p| format!("[{:.2},{:.2},{:.2}]", p.x, p.y, p.z));
        format!("[{}]", each.collect::<Vec<_>>().join(","))
    };
    let mut ways: Vec<Arc<Vec<Point3D>>> = Vec::new();
    let mut moments = Vec::new();
    for m in &errand.moments {
        if ways.last().map_or(true, |w| !Arc::ptr_eq(w, &m.way)) {
            ways.push(m.way.clone());
        }
        moments.push(moment(m, ways.len() - 1));
    }
    let ways: Vec<String> = ways.iter().map(|w| points(w)).collect();
    // Five turns of the lidar in a second, and half of its points.
    let scans = errand.moments.iter().step_by(4).map(|m| {
        let some: Vec<Point3D> = errand::scan(m).into_iter().step_by(2).collect();
        points(&some)
    });
    let scans: Vec<String> = scans.collect();
    println!(
        "{{\"dt\":{},\"hinge\":{},\"box\":{},\n\"blocks\":[{}],\n\"moments\":[{}],\n\"ways\":[{}],\n\"scans\":[{}]}}",
        errand::DT,
        list(&HINGE),
        list(&THING),
        blocks.join(","),
        moments.join(",\n"),
        ways.join(",\n"),
        scans.join(",\n")
    );
    Ok(())
}
