//! A robot on four legs with an arm fetches a box from upstairs: it calls the lift, rides
//! up, opens a door, takes the box from a table, and brings it down the stairs, since that
//! is sooner then. Body and arm are planned together, and all of it is checked against the
//! building. Where exactly the button, the door and the box are it finds with a depth camera
//! in its hand.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_dog_errand --features "planning,control,manipulation"
//! ```
//!
//! With four numbers after ` -- ` the box and the button are elsewhere: the box along the table
//! \[m\] and turned \[rad\], the button along the wall and up \[m\], such as `0.4 1.2 -0.1 0.15`.

#[path = "support/building.rs"]
mod building;
#[path = "support/errand.rs"]
mod errand;

use errand::Errand;
use rust_robotics::planning::storeys::Stage;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let numbers: Result<Vec<f64>, _> = std::env::args().skip(1).map(|a| a.parse()).collect();
    let mut settings = errand::settings();
    match numbers?[..] {
        [] => {}
        [along, turned, aside, up] => {
            settings.thing = (along, turned);
            settings.button = [aside, up];
        }
        _ => return Err("four numbers, or none".into()),
    }
    let mut errand = Errand::new(settings)?;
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
