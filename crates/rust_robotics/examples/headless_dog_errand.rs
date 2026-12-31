//! A robot on four legs with an arm fetches a box from upstairs: it calls the lift, rides
//! up, opens a door, takes the box from a table, and brings it down the stairs, since that
//! is sooner then. Body and arm are planned together, and all of it is checked against the
//! building.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_dog_errand --features "planning,control,manipulation"
//! ```

#[path = "support/building.rs"]
mod building;
#[path = "support/errand.rs"]
mod errand;

use errand::Errand;
use rust_robotics::core::Point3D;
use rust_robotics::planning::storeys::Stage;
use rust_robotics::planning::walker::Stance;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let from = Stance {
        position: Point3D::new(14.0, 3.0, 0.0),
        yaw: 3.0,
    };
    let mut errand = Errand::new(from)?;
    let done = errand.run();
    let mut last = "";
    for m in &errand.moments {
        if m.what != last {
            let p = m.stance.position;
            println!(
                "{:6.1} s  {:20} from ({:5.2}, {:5.2}, {:4.2})",
                m.time, m.what, p.x, p.y, p.z
            );
            last = m.what;
        }
    }
    done?;
    for (what, time) in &errand.thought {
        println!("{what}: planned in {:.0} ms", 1e3 * time);
    }
    for route in &errand.routes {
        let by_lift = route.stages.iter().any(|s| matches!(s, Stage::Ride { .. }));
        println!(
            "{} in about {:.0} s",
            if by_lift { "by lift" } else { "on foot" },
            route.time
        );
    }
    let end = &errand.moments[errand.moments.len() - 1];
    println!(
        "done after {:.0} s, the box is at {:.3}",
        end.time,
        end.thing.translation.vector.transpose()
    );
    Ok(())
}
