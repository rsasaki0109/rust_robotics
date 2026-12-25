//! An arm that follows commands moment by moment, 100 times per second, as a
//! joystick or a camera would give them:
//!
//! 1. "Down" onto a table: it brakes in time, and goes back up.
//! 2. A box appears on the way while it is moving: it brakes at once.
//! 3. It follows a target that goes around in a circle.
//! 4. Told to go into a wall at an angle it slides along it, and with
//!    `slide: false` it stops in front of it.
//! 5. Sent to the other side of a lower wall it notices that it does not get there
//!    that way, plans a detour while it waits, and follows it.
//! 6. The same with a cup in the hand that must not tilt.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_servo --features manipulation
//! ```

use std::time::{Duration, Instant};

use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::constrained::ToolConstraint;
use rust_robotics::manipulation::detour::{DetourConfig, PoseServo, Progress};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::servo::{Servo, ServoCommand, ServoConfig, ServoStep};

/// Most that a cup may tilt \[rad\].
const TILT: f64 = 0.05;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

const HOME: [f64; 6] = [0.0, 0.5, 1.4, 0.0, std::f64::consts::PI - 1.9, 0.0];

struct Run {
    scene: PlanningScene,
    servo: Servo,
    longest: f64,
    closest: f64,
}

impl Run {
    fn step(&mut self, command: &ServoCommand) -> Result<ServoStep> {
        let start = Instant::now();
        let step = self.servo.step(&self.scene, command)?;
        self.longest = self.longest.max(start.elapsed().as_secs_f64() * 1e6);
        self.closest = self.closest.min(self.scene.min_distance(&step.positions));
        Ok(step)
    }

    /// Gives the same command for some steps and shows how it goes.
    fn go(&mut self, name: &str, command: &ServoCommand, steps: usize) -> Result<()> {
        for k in 1..=steps {
            let step = self.step(command)?;
            if k % 25 == 0 {
                let tool = self.tool().translation.vector;
                println!(
                    "  {name:<9} {:.2} s  tool {:>6.3} {:>6.3} {:>6.3}  {:?}",
                    k as f64 * 0.01,
                    tool.x,
                    tool.y,
                    tool.z,
                    step.status
                );
            }
        }
        Ok(())
    }

    fn tool(&self) -> Isometry3<f64> {
        let chain = self.scene.chain();
        chain.forward_kinematics(self.servo.positions())
    }

    fn block(&mut self, name: &str, half: [f64; 3], at: [f64; 3]) {
        let half_extents = Vector3::from(half);
        let at = Isometry3::translation(at[0], at[1], at[2]);
        let object = WorldObject::new(name, Shape::Box { half_extents }, at);
        self.scene.add_object(object);
    }

    /// Gets from `q` to `goal`, with detours. Returns how far from it the tool
    /// is in the end \[m\], and how far it tilted on the way \[rad\].
    fn around(
        &mut self,
        q: &[f64],
        goal: &Isometry3<f64>,
        cup: &ToolConstraint,
        constraints: Vec<ToolConstraint>,
    ) -> Result<(f64, f64)> {
        let config = ServoConfig {
            constraints,
            ..Default::default()
        };
        let servo = Servo::new(self.scene.chain(), q, config)?;
        let mut servo = PoseServo::new(servo, DetourConfig::default())?;
        let mut before = None;
        let begin = Instant::now();
        let (mut left, mut tilt) = (f64::INFINITY, 0.0_f64);
        for k in 0..800 {
            // In real time, as the plan is made meanwhile.
            let time = f64::from(k) * 0.01;
            let due = begin + Duration::from_secs_f64(time);
            std::thread::sleep(due.saturating_duration_since(Instant::now()));
            let start = Instant::now();
            let step = servo.step(&self.scene, goal)?;
            self.longest = self.longest.max(start.elapsed().as_secs_f64() * 1e6);
            self.closest = self.closest.min(self.scene.min_distance(&step.positions));
            let tool = self.scene.chain().forward_kinematics(&step.positions);
            left = (tool.translation.vector - goal.translation.vector).norm();
            tilt = tilt.max(cup.usage(&tool) * TILT);
            let now = servo.progress();
            if before != Some(now) {
                before = Some(now);
                let name = format!("{now:?}");
                println!("  {time:.2} s  {name:<8} {:>4.0} mm to go", 1e3 * left);
            }
            if now == Progress::Direct && left < 1e-3 {
                println!(
                    "  {time:.2} s  there, tilted by up to {:.1} deg",
                    tilt.to_degrees()
                );
                break;
            }
        }
        Ok((left, tilt))
    }
}

fn along(x: f64, y: f64, z: f64) -> ServoCommand {
    ServoCommand::Twist {
        linear: Vector3::new(x, y, z),
        angular: Vector3::zeros(),
    }
}

fn main() -> Result<()> {
    let chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    let servo = Servo::new(&chain, &HOME, ServoConfig::default())?;
    let mut scene = PlanningScene::new(chain);
    scene.generate_collision_matrix(2000, 0.95, 1);
    scene.set_padding(0.01);
    let mut run = Run {
        scene,
        servo,
        longest: 0.0,
        closest: f64::INFINITY,
    };
    run.block("table", [0.25, 0.6, 0.1], [0.55, 0.0, 0.1]);

    println!("Onto the table and back");
    run.go("down", &along(0.0, 0.0, -0.3), 150)?;
    run.go("up", &along(0.0, 0.0, 0.3), 75)?;
    run.go("stop", &ServoCommand::Stop, 25)?;

    println!("A box appears while the arm moves to the side");
    run.go("side", &along(0.0, 0.2, 0.0), 50)?;
    let tool = run.tool().translation.vector;
    run.block("box", [0.1, 0.02, 0.15], [tool.x, tool.y + 0.16, tool.z]);
    run.go("side", &along(0.0, 0.2, 0.0), 100)?;
    run.scene.remove_object("box");

    println!("After a target that goes around");
    let centre = run.tool();
    let mut worst = 0.0_f64;
    for k in 0..800 {
        let turn = f64::from(k) * 0.01;
        let away = Vector3::new(0.0, turn.sin(), turn.cos() - 1.0) * 0.05;
        let goal = Isometry3::from(away) * centre;
        run.step(&ServoCommand::Pose(goal))?;
        if k >= 100 {
            let off = run.tool().translation.vector - goal.translation.vector;
            worst = worst.max(off.norm());
        }
    }
    println!("  at most {:.1} mm behind it", 1e3 * worst);

    println!("Into a wall at an angle");
    let from = run.tool().translation.vector;
    run.block("wall", [0.2, 0.02, 0.2], [from.x, from.y + 0.15, from.z]);
    let q = run.servo.positions().to_vec();
    let mut far = [0.0; 2];
    for (slide, far) in [false, true].into_iter().zip(&mut far) {
        let config = ServoConfig {
            slide,
            ..Default::default()
        };
        run.servo = Servo::new(run.scene.chain(), &q, config)?;
        let name = if slide { "sliding" } else { "stopping" };
        run.go(name, &along(-0.1, 0.2, 0.0), 150)?;
        *far = from.x - run.tool().translation.x;
        println!("  {:.0} mm along the wall in the end", 1e3 * *far);
    }

    println!("To the other side of a lower wall");
    run.scene.remove_object("wall");
    let at = [from.x, from.y + 0.15, from.z - 0.05];
    run.block("wall", [0.15, 0.02, 0.1], at);
    let tool = run.scene.chain().forward_kinematics(&q);
    let goal = Isometry3::translation(-0.12, 0.3, 0.0) * tool;
    let cup = ToolConstraint::keep_upright(&tool, TILT);
    let (left, free) = run.around(&q, &goal, &cup, vec![])?;
    println!("The same with a cup that must not tilt");
    let (left_too, tilt) = run.around(&q, &goal, &cup, vec![cup.clone()])?;

    println!(
        "Never closer than {:.1} mm to anything; longest step {:.0} us",
        1e3 * run.closest,
        run.longest
    );
    if run.closest < 0.01 || worst > 0.01 {
        return Err("the arm came too close or lost the target".into());
    }
    if far[1] < 1.5 * far[0] {
        return Err("sliding should make the difference".into());
    }
    if left.max(left_too) > 1e-3 {
        return Err("it should get to the other side of the lower wall".into());
    }
    if tilt > 1.001 * TILT || free <= tilt {
        return Err("only the constraint should keep the cup upright".into());
    }
    Ok(())
}
