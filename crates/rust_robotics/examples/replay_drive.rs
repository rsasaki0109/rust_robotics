//! Goes through a drive that was recorded, as by `navigator_node` with
//! `NAVIGATOR_RECORD`: what happened when, whether this program does the same
//! again, and why the robot did not arrive. Drives in 3D too, as recorded by
//! `headless_terrain_navigator`.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example replay_drive --features "planning,control" -- drive.rrnav
//! ```

use std::error::Error;
use std::fs::File;
use std::io::{BufRead, BufReader};

use rust_robotics::navigation::record::Replay;
use rust_robotics::navigation::terrain::record::{is_terrain, TerrainReplay};

fn main() -> Result<(), Box<dyn Error>> {
    let path = std::env::args().nth(1).ok_or("usage: replay_drive FILE")?;
    let mut file = BufReader::new(File::open(path)?);
    if is_terrain(file.fill_buf()?) {
        return in_3d(TerrainReplay::new(file)?);
    }
    let mut replay = Replay::new(file)?;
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

fn in_3d(mut replay: TerrainReplay<BufReader<File>>) -> Result<(), Box<dyn Error>> {
    let (mut last, mut begin, mut end) = (None, None, 0.0);
    let (mut updates, mut different) = (0, 0);
    while let Some(step) = replay.step()? {
        end = step.state.time - *begin.get_or_insert(step.state.time);
        updates += 1;
        different += usize::from(!step.same);
        let now = (step.update.status, replay.navigator().detours());
        if last != Some(now) {
            last = Some(now);
            let (p, yaw) = (step.state.position, step.state.yaw);
            println!(
                "{end:8.2} s  at ({:.2}, {:.2}, {:.2}), heading {yaw:.2}  {:?}, {} other way(s)",
                p.x, p.y, p.z, now.0, now.1
            );
        }
    }
    println!("{end:8.2} s  end; {different} of {updates} commands differ\n");
    println!("{}", replay.navigator().explain());
    Ok(())
}
