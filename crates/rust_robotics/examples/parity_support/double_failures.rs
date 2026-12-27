//! Motions that keep a cup upright, spoiled in two ways at once: is each of the
//! two told, and is there a way out if a planner with other random numbers
//! follows the suggestions?

use std::f64::consts::PI;
use std::time::Instant;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::explain::Reason;
use rust_robotics::manipulation::ik::{solve_ik, solve_ik_filtered, IkConfig};
use rust_robotics::manipulation::{
    PlanRecord, PlanningScene, RecordedGoal, Shape, ToolConstraint, WorldObject,
};

use super::constraint_failures::{plans, reseeded, sound};
use super::{median, Result, Robot};

#[derive(Debug, Clone, Copy, PartialEq)]
enum Fault {
    StartTilted,
    StartTouches,
    GoalTilted,
    GoalTouches,
    TooFar,
    Wall,
    BoxTooLow,
}

use Fault::*;
const FAULTS: [Fault; 7] = [
    StartTilted,
    StartTouches,
    GoalTilted,
    GoalTouches,
    TooFar,
    Wall,
    BoxTooLow,
];

impl Fault {
    fn name(self) -> &'static str {
        match self {
            StartTilted => "start tilted",
            StartTouches => "start in contact",
            GoalTilted => "goal tilted",
            GoalTouches => "goal in contact",
            TooFar => "goal out of reach",
            Wall => "wall in the way",
            BoxTooLow => "box to stay in too low",
        }
    }

    fn is_told(self, reason: &Reason) -> bool {
        match self {
            StartTilted => matches!(reason, Reason::StartBreaks(_)),
            StartTouches => matches!(reason, Reason::StartTouches(_)),
            GoalTilted => matches!(reason, Reason::GoalBreaks(_)),
            GoalTouches => matches!(reason, Reason::GoalTouches { .. }),
            TooFar => matches!(
                reason,
                Reason::OutOfReach { .. } | Reason::CannotTurnThatWay { .. }
            ),
            Wall | BoxTooLow => {
                matches!(reason, Reason::NoWay { .. } | Reason::NoWayKeeping { .. })
            }
        }
    }

    fn spoil(self, record: &mut PlanRecord, scale: f64, rng: &mut StdRng) -> Option<()> {
        let RecordedGoal::Tool(goal) = record.goal else {
            return None;
        };
        let chain = record.scene.chain().clone();
        let from = chain.forward_kinematics(&record.start);
        let mut tilted = |pose: &Isometry3<f64>| {
            let about = rng.random_range(-PI..PI);
            let by = Vector3::new(about.cos(), about.sin(), 0.0) * rng.random_range(0.2..0.6);
            pose * UnitQuaternion::new(by)
        };
        match self {
            StartTilted => {
                let valid = |q: &[f64]| record.scene.is_motion_valid(q, q);
                let ik = IkConfig::default();
                let there = solve_ik_filtered(&chain, &tilted(&from), &record.start, &ik, valid);
                record.start = there.ok()?.q;
            }
            GoalTilted => record.goal = RecordedGoal::Tool(tilted(&goal)),
            StartTouches | GoalTouches => {
                let (name, at) = match self {
                    StartTouches => ("crate", from),
                    _ => ("part", goal),
                };
                let aside = Vector3::from_fn(|_, _| rng.random_range(-0.03..0.03)) * scale;
                let half_extents = Vector3::repeat(0.04 * scale);
                let place = Isometry3::from_parts(
                    (at.translation.vector + aside).into(),
                    UnitQuaternion::identity(),
                );
                let shape = Shape::Box { half_extents };
                record
                    .scene
                    .add_object(WorldObject::new(name, shape, place));
            }
            TooFar => {
                let anywhere = IkConfig {
                    position_only: true,
                    ..IkConfig::default()
                };
                let mut pose = goal;
                let out = Vector3::new(goal.translation.x, goal.translation.y, 0.0).normalize();
                while solve_ik(&chain, &pose, &record.start, &anywhere).is_ok() {
                    pose.translation.vector += 0.02 * scale * out;
                }
                pose.translation.vector += rng.random_range(0.0..0.05) * scale * out;
                record.goal = RecordedGoal::Tool(pose);
            }
            Wall => {
                // On either side of the arm, or it turns the other way round.
                let inner = rng.random_range(0.12..0.2) * scale;
                for (name, side) in [("wall", 1.0), ("back wall", -1.0)] {
                    let half_extents = Vector3::new(1.0, 0.01, 1.5) * scale;
                    let at = Isometry3::translation(
                        side * (inner + half_extents.x),
                        0.0,
                        half_extents.z + 0.01,
                    );
                    let shape = Shape::Box { half_extents };
                    record.scene.add_object(WorldObject::new(name, shape, at));
                }
                // Not through the base: that would be another thing that is wrong.
                let contacts = record.scene.contacts(&record.start);
                if contacts.iter().any(|c| c.second.ends_with("wall")) {
                    return None;
                }
            }
            BoxTooLow => {
                // Both ends are in it.
                let (a, b) = (from.translation.vector, goal.translation.vector);
                let half_extents = (a - b).abs() / 2.0 + Vector3::repeat(0.05 * scale);
                let centre = Isometry3::from_parts(((a + b) / 2.0).into(), Default::default());
                let constraints = &mut record.config.constraints;
                constraints.push(ToolConstraint::Position {
                    centre,
                    half_extents,
                });
            }
        }
        Some(())
    }
}

fn fails(record: &PlanRecord) -> bool {
    !plans(record) && !plans(&reseeded(record.clone(), 1))
}

#[derive(Default)]
struct Row {
    /// How many were told both, planned with the first suggestions, and with any.
    counts: [usize; 3],
    /// Suggestions, and how many of them work.
    each: [usize; 2],
    times: Vec<f64>,
}

fn row(pair: [Fault; 2], scene: &PlanningScene, scale: f64, cases: usize, seed: u64) -> Row {
    let mut rng = StdRng::seed_from_u64(1_000 * seed + 10 * pair[0] as u64 + pair[1] as u64);
    let mut row = Row::default();
    for _ in 0..30 * cases {
        if row.times.len() == cases {
            break;
        }
        let Some(sound) = sound(scene, scale, &mut rng) else {
            continue;
        };
        // Each of them alone is enough to spoil it.
        let mut alone = sound.clone();
        let mut both = sound;
        let made = pair[0].spoil(&mut both, scale, &mut rng);
        let again = &mut rng.clone();
        if made.is_none()
            || pair[1].spoil(&mut alone, scale, again).is_none()
            || !fails(&both)
            || !fails(&alone)
            || pair[1].spoil(&mut both, scale, &mut rng).is_none()
            || !fails(&both)
        {
            continue;
        }
        let clock = Instant::now();
        let Ok(record) = both.explained() else {
            continue;
        };
        row.times.push(clock.elapsed().as_secs_f64() * 1e3);
        let Some(why) = &record.why else { continue };
        let told = |fault: Fault| why.problems.iter().any(|p| fault.is_told(&p.reason));
        let mut works = Vec::new();
        for (k, problem) in why.problems.iter().enumerate() {
            for n in 0..problem.fixes.len() {
                let fixed = record.fixed(why, k, n);
                works.push(fixed.is_ok_and(|r| plans(&reseeded(r, 77))));
            }
        }
        let first = works.first() == Some(&true);
        let good = works.iter().filter(|w| **w).count();
        let one = [told(pair[0]) && told(pair[1]), first, good > 0];
        (0..3).for_each(|k| row.counts[k] += usize::from(one[k]));
        row.each[0] += works.len();
        row.each[1] += good;
        if std::env::var_os("SHOW").is_some() && !first {
            println!("{pair:?}\n{why}\n{works:?}\n");
        }
    }
    row
}

pub fn run(robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let scene = robot.scene()?;
    let pairs = (0..FAULTS.len()).flat_map(|b| (0..b).map(move |a| [FAULTS[a], FAULTS[b]]));
    // A goal that is moved back within reach no longer touches what was at it.
    let pairs = pairs.filter(|pair| *pair != [GoalTouches, TooFar]);
    let pairs: Vec<_> = pairs.collect();
    let cases = count.div_ceil(pairs.len());
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut rows: Vec<(usize, Row)> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..4)
            .map(|_| {
                scope.spawn(|| {
                    let mut done = Vec::new();
                    loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        let Some(pair) = pairs.get(k) else {
                            return done;
                        };
                        done.push((k, row(*pair, &scene, robot.scale, cases, seed)));
                    }
                })
            })
            .collect();
        let done = threads.into_iter().map(|t| t.join().expect("no panic"));
        done.flatten().collect()
    });
    rows.sort_by_key(|r| r.0);
    println!("| What is wrong | Cases | Both told | Works with the first suggestions | With any | Suggestions that work | Median time [ms] | Longest [ms] |\n|---|---|---|---|---|---|---|---|");
    let print = |name: &str, r: &Row| {
        let longest = r.times.iter().copied().fold(0.0, f64::max);
        let [told, first, any] = r.counts;
        let ([all, good], cases) = (r.each, r.times.len());
        let middle = median(&r.times);
        println!("| {name} | {cases} | {told} | {first} | {any} | {good} of {all} | {middle:.0} | {longest:.0} |");
    };
    let mut sum = Row::default();
    for (k, r) in &rows {
        // A wall fits in with no base that is too wide for it.
        if r.times.is_empty() {
            continue;
        }
        let [a, b] = pairs[*k];
        print(&format!("{}, {}", a.name(), b.name()), r);
        (0..3).for_each(|k| sum.counts[k] += r.counts[k]);
        (0..2).for_each(|k| sum.each[k] += r.each[k]);
        sum.times.extend(&r.times);
    }
    print("Together", &sum);
    Ok(())
}
