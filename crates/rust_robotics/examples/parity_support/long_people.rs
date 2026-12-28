//! Robots that are not round among people, for
//! [`Navigator`](rust_robotics::navigation::Navigator) and Nav2
//! (`scripts/parity/nav2_stranded.py --long-people`). Nobody gives way: who
//! runs into the robot stands for a second and turns round.

use std::fmt::Write as _;
use std::path::Path;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::core::{Point2D, Pose2D};
use serde_json::{json, Value};

use super::long::{self, has_way, snap};
use super::stranded::{self, Block, Case, Person, PERSON};
use super::Result;

const KINDS: [(&str, &str); 4] = [
    ("room", "Across a room with three people"),
    ("hall", "Along a corridor with two people"),
    ("door", "Through a door, people on both sides"),
    ("alley", "Out of a dead end, two people pass its mouth"),
];
const FOLDER: &str = "long_people";

fn case(kind: &'static str, rng: &mut StdRng) -> (Case, Vec<Point2D>) {
    loop {
        let mut case = stranded::case_of(&["nothing"], rng);
        case.kind = kind;
        case.known.clear();
        let (shape, corners, length, width, front) = long::robot(rng);
        let around = shape.circumscribed_radius();
        case.start.x = rng.random_range(0.9..2.0);
        case.goal.x = rng.random_range(7.5..9.0);
        let speed = |rng: &mut StdRng| rng.random_range(0.3..0.8);
        let mut routes: Vec<Vec<[f64; 2]>> = Vec::new();
        let mut boxes = 0;
        match kind {
            "room" => {
                boxes = 4;
                for k in 0..3 {
                    // Round a triangle across the way.
                    let x = 2.6 + 1.7 * k as f64;
                    let mut at = |low: f64, high: f64| {
                        [x + rng.random_range(0.0..1.7), rng.random_range(low..high)]
                    };
                    routes.push(vec![at(0.4, 1.6), at(4.4, 5.6), at(2.0, 4.0)]);
                }
            }
            "hall" => {
                // Room for the robot, a person, and a little more.
                let wide = snap(width + 2.0 * PERSON + rng.random_range(0.6..1.1));
                let low = snap(rng.random_range(0.5..5.5 - wide));
                case.known = vec![[2.5, 0.0, 7.0, low], [2.5, low + wide, 7.0, 6.0]];
                for _ in 0..2 {
                    let mut lane = || low + rng.random_range(PERSON + 0.1..wide - PERSON - 0.1);
                    let (a, b) = (lane(), lane());
                    routes.push(vec![[2.0, a], [7.5, a], [7.5, b], [2.0, b]]);
                }
            }
            "door" => {
                let wide = snap(width + rng.random_range(0.25..0.5));
                let low = snap(rng.random_range(1.0..4.2));
                case.known = vec![[4.9, 0.0, 5.1, low], [4.9, low + wide, 5.1, 6.0]];
                for (from, to) in [(3.4, 4.5), (5.5, 6.6)] {
                    let mut x = || rng.random_range(from..to);
                    routes.push(vec![[x(), 0.4], [x(), 5.6]]);
                }
            }
            _ => {
                let wide = snap(width + rng.random_range(0.25..0.5));
                let low = snap(rng.random_range(1.0..4.2));
                let deep = snap(rng.random_range(1.6..2.4));
                case.known = vec![[0.0, 0.0, deep, low], [0.0, low + wide, deep, 6.0]];
                case.start = Pose2D::new(
                    0.1 + front + rng.random_range(0.1..0.3),
                    low + wide / 2.0,
                    std::f64::consts::PI,
                );
                for k in 0..2 {
                    let from = deep + 0.3 + 0.8 * k as f64;
                    let mut x = || rng.random_range(from..from + 0.8);
                    routes.push(vec![[x(), 0.4], [x(), 5.6]]);
                }
            }
        }
        for _ in 0..boxes {
            let (x, y) = (rng.random_range(2.5..7.5), rng.random_range(0.3..5.0));
            let (w, h) = (rng.random_range(0.3..0.7), rng.random_range(0.3..0.7));
            case.known.push([x, y, x + w, y + h]);
        }
        case.people = routes
            .into_iter()
            .map(|route| Person::new(route, speed(rng), rng.random_range(0.0..1.0)))
            .collect();
        let to_block = |b: &Block, p: Point2D| {
            let (dx, dy) = (
                (b[0] - p.x).max(p.x - b[2]).max(0.0),
                (b[1] - p.y).max(p.y - b[3]).max(0.0),
            );
            dx.hypot(dy)
        };
        // Nobody walks through furniture, or over the start or the goal.
        let apart = |p: Point2D, q: Point2D| (p.x - q.x).hypot(p.y - q.y);
        let start = Point2D::new(case.start.x, case.start.y);
        let clear = case.people.iter().flat_map(Person::places).all(|p| {
            case.known.iter().all(|b| to_block(b, p) > PERSON + 0.05)
                && apart(p, case.goal) > around + PERSON + 0.3
                && (kind == "alley" || apart(p, start) > around + PERSON + 0.3)
        });
        let cells = case.cells(true);
        let goal = Pose2D::new(case.goal.x, case.goal.y, 0.0);
        if clear
            && length > 2.0 * width - 0.4
            && stranded::fits(&cells, &shape, case.start, 0.05)
            && [0.0, 0.8, 1.6, 2.4]
                .iter()
                .all(|yaw| stranded::fits(&cells, &shape, Pose2D { yaw: *yaw, ..goal }, 0.05))
            && has_way(&case, &shape)
        {
            case.radius = shape.inscribed_radius();
            case.footprint = Some(shape);
            return (case, corners);
        }
    }
}

pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let each = count.div_ceil(KINDS.len());
    let mut cases = Vec::new();
    for (k, (kind, _)) in KINDS.iter().enumerate() {
        let mut rng = StdRng::seed_from_u64(12_700 + 100 * seed + k as u64);
        cases.extend((0..each).map(|_| case(kind, &mut rng)));
    }
    long::drive(&dir.join(FOLDER), &cases)
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join(FOLDER);
    let read = |name: &str| -> Result<Value> {
        Ok(serde_json::from_str(&std::fs::read_to_string(
            dir.join(name),
        )?)?)
    };
    let problems = read("problems.json")?;
    let problems = problems["problems"].as_array().cloned().unwrap_or_default();
    let mut text = "### Robots that are not round among people\n\n| | | Arrived | Arrived without touching anyone or anything | Touched someone while moving | Someone walked into it while it stood | Ran into something else | Median time |\n|---|---|---|---|---|---|---|---|\n".to_string();
    let all = long::RESULTS.map(read);
    let kinds = KINDS.iter().map(|k| (Some(k.0), k.1));
    for (kind, title) in kinds.chain([(None, "All")]) {
        for results in all.iter().flatten() {
            let (mut drives, mut arrived, mut clean) = (0, 0, 0);
            let (mut moving, mut standing, mut bumps) = (0, 0, 0);
            let mut times = Vec::new();
            for problem in &problems {
                let list = results["results"].as_array().into_iter().flatten();
                let Some(r) = list.into_iter().find(|r| r["id"] == problem["id"]) else {
                    continue;
                };
                if kind.is_some_and(|k| problem["kind"] != k) {
                    continue;
                }
                drives += 1;
                let hits = r["hits"].as_array().cloned().unwrap_or_default();
                let while_moving = hits.iter().filter(|h| h["moving"] == json!(true)).count();
                moving += while_moving;
                standing += hits.len() - while_moving;
                bumps += r["bumps"].as_u64().unwrap_or(0);
                if r["solved"] == true {
                    arrived += 1;
                    clean += usize::from(hits.is_empty() && r["bumps"] == 0);
                    let last = r["track"].as_array().and_then(|t| t.last());
                    times.extend(last.and_then(|l| l[0].as_f64()));
                }
            }
            times.sort_by(f64::total_cmp);
            writeln!(
                text,
                "| {title} | {} | {arrived}/{drives} | {clean}/{drives} | {moving} | {standing} | {bumps} | {:.1} s |",
                results["planner"].as_str().unwrap_or("?"),
                times.get(times.len() / 2).copied().unwrap_or(f64::NAN),
            )?;
        }
    }
    Ok(text)
}
