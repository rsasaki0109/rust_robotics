//! An arm brings a part to its place, while someone moves the part and it slips out of the
//! hand. What to do then is not written down anywhere: it follows from what each step needs
//! and gives, see `rust_robotics::core::routine`.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_retry --features manipulation
//! ```

#[path = "support/table.rs"]
#[allow(dead_code)]
mod table;

use table::{on_table, Arm, Trouble};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut arm = Arm::new(on_table(0.5, -0.3, 0.4), on_table(0.55, 0.3, 0.0), 1)?;
    arm.troubles = vec![
        (2.0, Trouble::Moves([0.6, -0.1, -0.5])),
        (10.0, Trouble::Slips),
    ];
    let tell = |time: f64, what: &str| println!("{time:5.1} s  {what}");
    let routine = arm.run(tell)?;
    if let Some(why) = routine.why() {
        return Err(why.into());
    }
    let part = arm.part.ok_or("the part is gone")?;
    let off = (part.translation.vector - arm.goal.translation.vector).norm();
    println!(
        "{:5.1} s  the part is in its place, {:.0} mm off",
        arm.time,
        1e3 * off
    );

    println!("\nand once more, but someone takes the part away:");
    let mut arm = Arm::new(on_table(0.5, -0.3, 0.4), on_table(0.55, 0.3, 0.0), 2)?;
    arm.troubles = vec![(2.0, Trouble::Vanishes)];
    println!("{}", arm.run(|_, _| ())?.why().ok_or("it should give up")?);
    Ok(())
}
