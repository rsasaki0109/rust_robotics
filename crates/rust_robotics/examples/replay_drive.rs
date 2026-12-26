//! Goes through a drive that was recorded, as by `navigator_node` with
//! `NAVIGATOR_RECORD`: what happened when, whether this program does the same
//! again, and why the robot did not arrive.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example replay_drive --features "planning,control" -- drive.rrnav
//! ```

use std::error::Error;
use std::fs::File;
use std::io::BufReader;

use rust_robotics::navigation::record::Replay;

fn main() -> Result<(), Box<dyn Error>> {
    let path = std::env::args().nth(1).ok_or("usage: replay_drive FILE")?;
    let mut replay = Replay::new(BufReader::new(File::open(path)?))?;
    let (mut last, mut begin, mut end) = (None, None, 0.0);
    let (mut updates, mut different) = (0, 0);
    while let Some(step) = replay.step()? {
        end = step.state.time - *begin.get_or_insert(step.state.time);
        updates += 1;
        if !step.same {
            if different == 0 {
                println!(
                    "{end:8.2} s  another command than then: {:?} instead of {:?}",
                    (step.update.linear, step.update.angular),
                    step.recorded
                );
            }
            different += 1;
        }
        let navigator = replay.navigator();
        let now = (step.update.status, navigator.goals().next().copied());
        if last != Some(now) {
            last = Some(now);
            let p = step.state.pose;
            let goal = now.1.map(|g| (g.position.x, g.position.y));
            println!(
                "{end:8.2} s  at ({:.2}, {:.2}, {:.2})  {:?}, goal {goal:.2?}",
                p.x, p.y, p.yaw, now.0
            );
        }
    }
    println!("{end:8.2} s  end; {different} of {updates} commands differ\n");
    println!("{}", replay.navigator().explain());
    Ok(())
}
