//! Motions that have to keep a constraint, such as to carry a cup upright, spoiled
//! in one known way each: does [`explain`](rust_robotics::manipulation::explain) tell
//! which, and do its suggestions help when a planner with other random numbers follows them?

use std::f64::consts::PI;
use std::time::Instant;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::explain::{ExplainConfig, Goal, Reason};
use rust_robotics::manipulation::ik::{solve_ik_filtered, IkConfig};
use rust_robotics::manipulation::{
    ConstrainedRrtConnect, PlanRecord, PlanningScene, RecordedGoal, ToolConstraint,
};

use super::{median, Result, Robot};

/// Largest tilt \[rad\].
const TILT: f64 = 0.1;

const KINDS: [&str; 8] = [
    "Start tilted too far",
    "Goal pose tilted too far",
    "Goal joints tilted too far",
    "Axis of the constraint the wrong way round",
    "Turning about the axis not allowed either",
    "Goal outside of the box to stay in",
    "Box too low to get over the divider",
    "Nothing wrong",
];

fn tells(kind: usize, reason: &Reason) -> bool {
    match kind {
        0 | 3 => matches!(reason, Reason::StartBreaks(_)),
        1 | 2 | 4 | 5 => matches!(reason, Reason::GoalBreaks(_)),
        _ => matches!(reason, Reason::NoWayKeeping { .. }),
    }
}

/// The straight motions of the path keep the constraints and touch nothing.
pub fn plans(record: &PlanRecord) -> bool {
    let config = record.config.clone();
    let planner = ConstrainedRrtConnect::new(&record.scene, config.constraints, config.constrained);
    record.plan().is_ok_and(|(path, _)| {
        planner.is_ok_and(|p| path.windows(2).all(|w| p.is_motion_valid(&w[0], &w[1])))
    })
}

pub fn reseeded(mut record: PlanRecord, seed: u64) -> PlanRecord {
    record.config.constrained.seed = seed;
    record.config.ik.seed = seed;
    record
}

/// A motion that works, over the divider, or `None` if this one does not.
pub fn sound(scene: &PlanningScene, scale: f64, rng: &mut StdRng) -> Option<PlanRecord> {
    let mut place = |side: f64| {
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), rng.random_range(-0.8..0.8));
        let down = turn * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
        let (x, y) = (rng.random_range(0.35..0.6), rng.random_range(0.2..0.35));
        let at = Vector3::new(x, side * y, rng.random_range(0.3..0.45)) * scale;
        Isometry3::from_parts(at.into(), down)
    };
    let (from, to) = (place(-1.0), place(1.0));
    let ik = IkConfig::default();
    let middle: Vec<f64> = scene
        .chain()
        .joints()
        .iter()
        .map(|j| 0.5 * (j.lower + j.upper))
        .collect();
    let valid = |q: &[f64]| scene.is_motion_valid(q, q);
    let start = solve_ik_filtered(scene.chain(), &from, &middle, &ik, valid)
        .ok()?
        .q;
    let config = ExplainConfig {
        constraints: vec![ToolConstraint::keep_upright(&from, TILT)],
        ..Default::default()
    };
    let record = PlanRecord::new(scene, &start, Goal::Tool(&to), config);
    plans(&record).then_some(record)
}

fn spoiled(kind: usize, sound: &PlanRecord, scale: f64, rng: &mut StdRng) -> Option<PlanRecord> {
    let mut record = sound.clone();
    let RecordedGoal::Tool(goal) = sound.goal else {
        return None;
    };
    let chain = sound.scene.chain();
    let valid = |q: &[f64]| sound.scene.is_motion_valid(q, q);
    let mut tilted = |pose: &Isometry3<f64>| {
        let about = rng.random_range(-PI..PI);
        let by = Vector3::new(about.cos(), about.sin(), 0.0) * rng.random_range(0.2..0.6);
        pose * UnitQuaternion::new(by)
    };
    let reach = |pose: &Isometry3<f64>| {
        let found = solve_ik_filtered(chain, pose, &sound.start, &IkConfig::default(), valid);
        found.ok().map(|s| s.q)
    };
    let from = chain.forward_kinematics(&sound.start);
    match kind {
        0 => record.start = reach(&tilted(&from))?,
        1 => record.goal = RecordedGoal::Tool(tilted(&goal)),
        2 => record.goal = RecordedGoal::Joints(reach(&tilted(&goal))?),
        3 => {
            if let ToolConstraint::Axis { direction, .. } = &mut record.config.constraints[0] {
                *direction = -*direction;
            }
        }
        4 => {
            record.config.constraints = vec![ToolConstraint::Orientation {
                target: from.rotation,
                tolerance: TILT,
            }];
            if from.rotation.angle_to(&goal.rotation) < 0.2 {
                return None;
            }
        }
        5 | 6 => {
            // Both ends are in it at first.
            let (a, b) = (from.translation.vector, goal.translation.vector);
            let mut half = (a - b).abs() / 2.0 + Vector3::repeat(0.05 * scale);
            let mut centre = (a + b) / 2.0;
            if kind == 5 {
                half.z += 0.3 * scale;
                half.y -= 0.075 * scale;
                centre.y -= 0.075 * scale + rng.random_range(0.0..0.05) * scale;
            }
            let centre = Isometry3::from_parts(centre.into(), UnitQuaternion::identity());
            record.config.constraints.push(ToolConstraint::Position {
                centre,
                half_extents: half,
            });
        }
        _ => return Some(record),
    }
    // Some of them work all the same.
    (!plans(&reseeded(record.clone(), 1)) && !plans(&record)).then_some(record)
}

pub fn run(robot: &Robot, count: usize, seed: u64) -> Result<()> {
    println!("| What is wrong | Cases | Reason told | With a suggestion that works | Suggestions that work | Median time [ms] | Longest [ms] |\n|---|---|---|---|---|---|---|");
    let scene = robot.scene()?;
    let rows: Vec<_> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..4)
            .map(|part| {
                let scene = &scene;
                scope.spawn(move || {
                    let kinds = (0..KINDS.len()).filter(|k| k % 4 == part);
                    kinds
                        .map(|kind| {
                            (
                                kind,
                                row(kind, scene, robot.scale, count.div_ceil(KINDS.len()), seed),
                            )
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        let done = threads.into_iter().map(|t| t.join().expect("no panic"));
        let mut rows: Vec<_> = done.flatten().collect();
        rows.sort_by_key(|r| r.0);
        rows
    });
    for (_, row) in rows {
        println!("{row}");
    }
    Ok(())
}

fn row(kind: usize, scene: &PlanningScene, scale: f64, cases: usize, seed: u64) -> String {
    let mut rng = StdRng::seed_from_u64(1_000 * seed + kind as u64);
    let nothing = kind + 1 == KINDS.len();
    let (mut told, mut helped, mut good, mut all) = (0, 0, 0, 0);
    let mut times = Vec::new();
    let mut tries = 0;
    while times.len() < cases && tries < 40 * cases {
        tries += 1;
        let Some(sound) = sound(scene, scale, &mut rng) else {
            continue;
        };
        let Some(record) = spoiled(kind, &sound, scale, &mut rng) else {
            continue;
        };
        let clock = Instant::now();
        let Ok(record) = record.explained() else {
            continue;
        };
        times.push(clock.elapsed().as_secs_f64() * 1e3);
        let Some(why) = &record.why else { continue };
        told += usize::from(match why.problems.first() {
            Some(first) => !nothing && tells(kind, &first.reason),
            None => nothing,
        });
        let mut some = false;
        for (k, problem) in why.problems.iter().enumerate() {
            for n in 0..problem.fixes.len() {
                let fixed = record.fixed(why, k, n);
                let works = fixed.is_ok_and(|r| plans(&reseeded(r, 77)));
                (all, good, some) = (all + 1, good + usize::from(works), some || works);
            }
        }
        helped += usize::from(some);
    }
    let longest = times.iter().copied().fold(0.0, f64::max);
    format!(
        "| {} | {} | {told} | {helped} | {good} of {all} | {:.0} | {longest:.0} |",
        KINDS[kind],
        times.len(),
        median(&times)
    )
}
