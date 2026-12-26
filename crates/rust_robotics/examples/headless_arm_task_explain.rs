//! Tasks that fail, each for one of the usual reasons: why, and what helps.
//! The MoveIt Task Constructor tells which stage failed; here the ways to do
//! that step are looked at again, and changes to it are tried on the whole task.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_task_explain --features manipulation
//! ```
//!
//! With `-- FOLDER` the tasks are written there, for the Plan Replay tab of the
//! playground. With `-- FOLDER NAME` only that one.

use std::fs::{create_dir_all, File};
use std::path::PathBuf;
use std::time::Instant;

use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::sample_robots::arm6_with_fingers;
use rust_robotics::manipulation::{
    box_grasps, pick, put, Gripper, PlanningScene, RobotModel, Shape, Step, Straight, Target, Task,
    TaskConfig, TaskRecord, WorldObject,
};

const HAND: [&str; 3] = ["gripper", "left_finger", "right_finger"];
const OPEN: [(&str, f64); 1] = [("finger", 0.045)];
const CLOSED: [(&str, f64); 1] = [("finger", 0.0)];
const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
const PART: Vector3<f64> = Vector3::new(0.02, 0.03, 0.05);
const FAR: (f64, f64) = (0.03, 0.08);
const NEAR: (f64, f64) = (0.02, 0.05);

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// A task that works: a part is carried from one side of a table to the other.
struct Setup {
    scene: PlanningScene,
    start: Vec<f64>,
    steps: Vec<Step>,
}

fn at(x: f64, y: f64, z: f64) -> Isometry3<f64> {
    Isometry3::translation(x, y, z)
}

fn setup(model: &RobotModel) -> Result<Setup> {
    let mut setup = Setup {
        scene: PlanningScene::new(model.chain("base_link", "tool0")?),
        start: HOME.to_vec(),
        steps: vec![Step::Fingers(
            OPEN.map(|(name, at)| (name.to_string(), at)).to_vec(),
        )],
    };
    setup.add("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]);
    setup.add("part", PART.into(), [0.5, -0.3, 0.25]);
    setup.scene.generate_collision_matrix(10_000, 0.95, 1);
    setup
        .steps
        .extend(pick("part", box_grasps(&PART, 0.08, 0.02), FAR, NEAR));
    setup
        .steps
        .extend(put(vec![at(0.5, 0.3, 0.25)], None, NEAR, FAR));
    setup
        .steps
        .push(Step::go(Target::Joints(vec![HOME.to_vec()])));
    Ok(setup)
}

impl Setup {
    fn add(&mut self, name: &str, half_extents: [f64; 3], [x, y, z]: [f64; 3]) {
        let half_extents = half_extents.into();
        let shape = Shape::Box { half_extents };
        self.scene
            .add_object(WorldObject::new(name, shape, at(x, y, z)));
    }

    fn place(&mut self, x: f64, y: f64, z: f64) {
        for step in &mut self.steps {
            if let Step::Move {
                to: Target::Place { poses, .. },
                ..
            } = step
            {
                *poses = vec![at(x, y, z)];
            }
        }
    }

    fn grasps(&mut self, change: impl Fn(&mut Vec<Isometry3<f64>>)) {
        for step in &mut self.steps {
            if let Step::Move {
                to: Target::Grasp { grasps, .. },
                ..
            } = step
            {
                change(grasps);
            }
        }
    }
}

type Spoil = fn(&mut Setup);

const CASES: [(&str, Spoil); 14] = [
    ("Fingers left closed", |s| {
        s.steps.remove(0);
    }),
    ("Place out of reach", |s| {
        s.add("table", [0.6, 0.6, 0.1], [0.95, 0.0, 0.1]);
        s.place(1.2, 0.3, 0.25);
    }),
    ("Place taken", |s| {
        s.add("other", PART.into(), [0.51, 0.32, 0.25]);
    }),
    ("Place inside the table", |s| s.place(0.5, 0.3, 0.24)),
    ("Part out of reach", |s| {
        s.add("table", [0.6, 0.6, 0.1], [0.95, 0.0, 0.1]);
        s.add("part", PART.into(), [1.15, -0.3, 0.25]);
    }),
    ("No room to lift it", |s| {
        s.add("shelf", [0.1, 0.1, 0.01], [0.62, -0.3, 0.325]);
        s.grasps(|g| {
            // From the front only.
            let level = |g: &Isometry3<f64>| (g.rotation * Vector3::z()).z.abs() < 0.1;
            g.retain(level);
        });
    }),
    ("Neighbours in the way", |s| {
        s.add("left", [0.02, 0.02, 0.05], [0.5, -0.245, 0.25]);
        s.add("right", [0.02, 0.02, 0.05], [0.5, -0.355, 0.25]);
        s.add("back", [0.02, 0.03, 0.05], [0.545, -0.3, 0.25]);
        s.add("front", [0.02, 0.03, 0.05], [0.455, -0.3, 0.25]);
    }),
    ("Grasp beside it", |s| {
        s.grasps(|g| g.iter_mut().for_each(|g| *g *= at(0.0, 0.0, -0.05)));
    }),
    ("Too wide for the hand", |s| {
        s.add("part", [0.06, 0.06, 0.05], [0.5, -0.3, 0.25]);
        s.grasps(|g| *g = box_grasps(&Vector3::new(0.06, 0.06, 0.05), 0.08, 0.02));
    }),
    ("Lift forgotten", |s| {
        s.steps.remove(3);
    }),
    ("Start in a wall", |s| {
        s.add("wall", [0.05, 0.3, 0.3], [0.25, -0.4, 0.75]);
    }),
    ("Stands on something", |s| {
        s.add("mat", [0.05, 0.05, 0.003], [0.5, 0.3, 0.203]);
    }),
    ("Carried upright", |s| {
        for step in &mut s.steps {
            if let Step::Move {
                to: Target::Place { poses, .. },
                keep_upright,
                ..
            } = step
            {
                *keep_upright = Some(0.1);
                // Lying down.
                poses[0] = at(0.5, 0.3, 0.23)
                    * Isometry3::rotation(Vector3::x() * std::f64::consts::FRAC_PI_2);
            }
        }
    }),
    ("Too long a lift", |s| {
        s.steps[3] = Step::Straight(Straight::base([0.0, 0.0, 1.0], (0.9, 1.0)));
    }),
];

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let folder = args.next().map(PathBuf::from);
    let only = args.next();
    if let Some(folder) = &folder {
        create_dir_all(folder)?;
    }
    let model = RobotModel::from_urdf_str(&arm6_with_fingers())?;
    let gripper = Gripper::new(&model, &HAND, &OPEN, &CLOSED)?;
    let mut unhelped = 0;
    for (name, spoil) in CASES {
        if only.as_ref().is_some_and(|only| only != name) {
            continue;
        }
        let mut setup = setup(&model)?;
        spoil(&mut setup);
        let task = Task::new(
            &setup.scene,
            gripper.clone(),
            setup.steps,
            TaskConfig::default(),
        )?;
        println!("== {name}");
        let t = Instant::now();
        let plan = task.plan(&setup.start);
        println!("Planned for {:.2} s.", t.elapsed().as_secs_f64());
        match plan {
            Ok(_) => println!("It works."),
            Err(error) => println!("{error}"),
        }
        let t = Instant::now();
        let record = TaskRecord::new(&task, &setup.start).explained()?;
        let took = t.elapsed().as_secs_f64();
        let Some(why) = &record.why else { continue };
        println!("{why}\nExplained in {took:.2} s.");
        // Follow each suggestion.
        for (k, problem) in why.problems.iter().enumerate() {
            for (n, fix) in problem.fixes.iter().enumerate() {
                let fixed = record.fixed(why, k, n)?;
                if (why.enough && why.problems.len() == 1) && fixed.plan().is_err() {
                    return Err(format!("this does not help: {fix}").into());
                }
            }
        }
        if why.enough && why.problems.is_empty() && record.started(why).plan().is_err() {
            return Err("another start does not help".into());
        }
        unhelped += usize::from(!why.enough);
        println!();
        if let Some(folder) = &folder {
            let file = name.to_lowercase().replace(' ', "_") + ".rrtask";
            record.write(File::create(folder.join(file))?)?;
        }
    }
    println!("{unhelped} without a way out");
    Ok(())
}
