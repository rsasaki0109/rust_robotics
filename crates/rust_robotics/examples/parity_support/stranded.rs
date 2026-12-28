//! Drives that cannot get to their goal, each for one known reason, for
//! [`Navigator::explain`] and Nav2 (`scripts/parity/nav2_stranded.py`): is the
//! reason told, and does the robot arrive with the suggestions?

use std::fs::File;
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{normalize_angle, Point2D, Pose2D};
use rust_robotics::navigation::{
    explain::Fix, record::Recorder, zones::Zones, Footprint, Goal, NavigationStatus, Navigator,
    NavigatorConfig, OccupancyMap, RobotState, Scan,
};
use serde_json::{json, Value};

use super::{failures::report, write, Result};

pub const KINDS: [(&str, &str); 11] = [
    ("goal_on_map", "Goal inside furniture on the map"),
    ("goal_seen", "Goal under a box not on the map"),
    ("narrow", "Door too narrow"),
    ("shut", "Box not on the map in the only door"),
    ("scans_stop", "Scans stop"),
    ("clock", "Scans carry another clock"),
    ("laser_turned", "Laser mounted the wrong way"),
    ("wrong_pose", "Robot not where it is said to be"),
    ("base_dead", "Base does not move"),
    ("base_reversed", "Base turns the wrong way"),
    ("nothing", "Nothing wrong"),
];

pub const RES: f64 = 0.05;
pub const WIDTH: usize = 200;
pub const HEIGHT: usize = 120;
pub const RADIUS: f64 = 0.22;
const DT: f64 = 0.05;
const RANGE: f64 = 6.0;
const BEAMS: usize = 180;
/// Longest drive \[s\]. At 12 % of it scans stop.
const LONGEST: f64 = 120.0;

pub type Block = [f64; 4];

/// Radius of a person \[m\].
pub const PERSON: f64 = 0.2;
/// Who ran into the robot stands for so long, as at each place of the way \[s\].
const STARTLED: f64 = 1.0;

/// Walks from place to place and begins again.
#[derive(Debug, Clone)]
pub struct Person {
    route: Vec<[f64; 2]>,
    /// \[m/s\]
    speed: f64,
    /// Where on the round, from the first place on \[m\].
    along: f64,
    way_round: f64,
    /// Stands until then.
    waits: f64,
    touches: bool,
}

impl Person {
    /// Begins at this share of the round.
    pub fn new(route: Vec<[f64; 2]>, speed: f64, share: f64) -> Self {
        let mut person = Self {
            route,
            speed,
            along: 0.0,
            way_round: 1.0,
            waits: 0.0,
            touches: false,
        };
        person.along = share * person.round();
        person
    }

    fn legs(&self) -> impl Iterator<Item = ([f64; 2], [f64; 2], f64)> + '_ {
        let n = self.route.len();
        (0..n).map(move |k| {
            let (a, b) = (self.route[k], self.route[(k + 1) % n]);
            (a, b, (b[0] - a[0]).hypot(b[1] - a[1]))
        })
    }

    fn round(&self) -> f64 {
        self.legs().map(|l| l.2).sum()
    }

    /// Which one it is there.
    fn leg(&self, along: f64) -> usize {
        let mut left = along.rem_euclid(self.round());
        let before = self.legs().take_while(|l| {
            left -= l.2;
            left > 0.0
        });
        before.count()
    }

    fn at(&self, along: f64) -> Point2D {
        let mut left = along.rem_euclid(self.round());
        for (a, b, long) in self.legs() {
            if left <= long && long > 0.0 {
                let s = left / long;
                return Point2D::new(a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]));
            }
            left -= long;
        }
        Point2D::new(self.route[0][0], self.route[0][1])
    }

    /// Everywhere they come, 5 cm apart.
    pub fn places(&self) -> impl Iterator<Item = Point2D> + '_ {
        (0..=(self.round() / 0.05) as usize).map(|k| self.at(0.05 * k as f64))
    }

    /// Room between them and the robot \[m\].
    fn gap(&self, along: f64, robot: Pose2D, shape: &Footprint) -> f64 {
        let p = self.at(along);
        let (s, c) = robot.yaw.sin_cos();
        let (dx, dy) = (p.x - robot.x, p.y - robot.y);
        shape.distance(Point2D::new(c * dx + s * dy, c * dy - s * dx)) - PERSON
    }

    /// They stand and will turn round. Whether that is news.
    fn startle(&mut self, time: f64) -> bool {
        if self.touches {
            return false;
        }
        self.touches = true;
        self.waits = time + STARTLED;
        self.way_round = -self.way_round;
        true
    }

    /// One step on, unless the robot is there: whether they walked into it.
    fn walk(&mut self, robot: Pose2D, shape: &Footprint, time: f64) -> bool {
        if time < self.waits {
            return false;
        }
        let next = self.along + self.way_round * self.speed * DT;
        let gap = self.gap(next, robot, shape);
        if gap < 0.0 && gap < self.gap(self.along, robot, shape) {
            return self.startle(time);
        }
        if self.leg(next) != self.leg(self.along) {
            // Nobody turns at full speed.
            self.waits = time + STARTLED;
        }
        self.along = next;
        self.touches &= gap < 0.05;
        false
    }
}

#[derive(Debug, Clone)]
pub struct Case {
    pub kind: &'static str,
    pub known: Vec<Block>,
    pub hidden: Vec<Block>,
    pub start: Pose2D,
    pub goal: Point2D,
    pub goal_yaw: Option<f64>,
    /// Added to the pose that is said to be the robot's.
    pose_error: [f64; 3],
    /// How far the laser is turned from how it is said to be \[rad\].
    laser_yaw: f64,
    /// Added to the time of the scans \[s\].
    scan_shift: f64,
    /// Scans stop at this time.
    pub scans_until: f64,
    /// The base does these shares of what it is told.
    pub base: (f64, f64),
    words: Vec<Vec<&'static str>>,
    /// The radius that the navigator is told, and the robot has.
    pub radius: f64,
    /// Corners if it is not round.
    pub footprint: Option<Footprint>,
    pub zones: Zones,
    /// Only for robots that are not round.
    pub people: Vec<Person>,
}

impl Case {
    pub fn json(&self, id: usize) -> Value {
        json!({"id": id, "kind": self.kind, "known": self.known, "hidden": self.hidden,
               "start": [self.start.x, self.start.y, self.start.yaw],
               "goal": [self.goal.x, self.goal.y],
               "pose_error": self.pose_error, "laser_yaw": self.laser_yaw,
               "scan_shift": self.scan_shift, "base": self.base, "words": self.words,
               "people": self.people.iter().map(|p| json!({"route": p.route, "speed": p.speed, "along": p.along})).collect::<Vec<_>>(),
               "scans_until": self.scans_until.is_finite().then_some(self.scans_until)})
    }

    pub fn cells(&self, hidden: bool) -> Vec<bool> {
        let hidden = if hidden { &self.hidden[..] } else { &[] };
        (0..WIDTH * HEIGHT)
            .map(|i| {
                let (cx, cy) = (i % WIDTH, i / WIDTH);
                let (x, y) = ((cx as f64 + 0.5) * RES, (cy as f64 + 0.5) * RES);
                let inside = |b: &Block| x >= b[0] && y >= b[1] && x < b[2] && y < b[3];
                cx < 2
                    || cy < 2
                    || cx >= WIDTH - 2
                    || cy >= HEIGHT - 2
                    || self.known.iter().chain(hidden).any(inside)
            })
            .collect()
    }
}

fn room(cells: &[bool], x: f64, y: f64) -> f64 {
    let n = 12;
    let (cx, cy) = ((x / RES) as i64, (y / RES) as i64);
    let mut best = f64::INFINITY;
    for j in cy - n..=cy + n {
        for i in cx - n..=cx + n {
            let out = i < 0 || j < 0 || i >= WIDTH as i64 || j >= HEIGHT as i64;
            if out || cells[j as usize * WIDTH + i as usize] {
                // To the edge of the cell.
                let near = |v: f64, c: i64| v.clamp(c as f64 * RES, (c + 1) as f64 * RES) - v;
                best = f64::min(best, near(x, i).hypot(near(y, j)));
            }
        }
    }
    best
}

/// Whether there is so much room around a robot of this shape \[m\].
pub fn fits(cells: &[bool], shape: &Footprint, p: Pose2D, spare: f64) -> bool {
    let n = ((shape.circumscribed_radius() + spare.max(0.0)) / RES).ceil() as i64 + 1;
    let (cx, cy) = ((p.x / RES) as i64, (p.y / RES) as i64);
    let (sin, cos) = p.yaw.sin_cos();
    (cy - n..=cy + n).all(|j| {
        (cx - n..=cx + n).all(|i| {
            let out = i < 0 || j < 0 || i >= WIDTH as i64 || j >= HEIGHT as i64;
            // Nine points of the cell.
            !(out || cells[j as usize * WIDTH + i as usize])
                || (0..9).all(|k| {
                    let (u, v) = (f64::from(k % 3) / 2.0, f64::from(k / 3) / 2.0);
                    let (dx, dy) = ((i as f64 + u) * RES - p.x, (j as f64 + v) * RES - p.y);
                    let at = Point2D::new(cos * dx + sin * dy, cos * dy - sin * dx);
                    shape.distance(at) >= spare
                })
        })
    })
}

/// Words for each reason: all of one list have to be in the text.
pub fn words(kind: &str) -> Vec<Vec<&'static str>> {
    match kind {
        "goal_on_map" | "goal_seen" => vec![
            vec!["goal", "lethal"],
            vec!["goal", "occupied"],
            vec!["goal", "in collision"],
            vec!["stand at the goal"],
            vec!["goal is closed in"],
        ],
        "narrow" => vec![vec!["wide"], vec!["narrow"], vec!["gap"]],
        "shut" => vec![
            vec!["no way", "not on the map"],
            vec!["blocked"],
            vec!["door"],
        ],
        "scans_stop" => vec![
            vec!["scans", "stop"],
            vec!["scan", "out of date"],
            vec!["scan", "timeout"],
            vec!["scan", "not been updated"],
            vec!["scan", "too old"],
        ],
        "clock" => vec![
            vec!["clock"],
            vec!["timestamp"],
            vec!["scan", "extrapolation"],
        ],
        "laser_turned" | "wrong_pose" => vec![
            vec!["fit the map"],
            vec!["not match"],
            vec!["localiz", "lost"],
        ],
        "base_dead" => vec![
            vec!["base", "not follow"],
            vec!["base", "not mov"],
            vec!["robot", "not mov"],
            vec!["failed to make progress"],
        ],
        "base_reversed" => vec![
            vec!["other way round"],
            vec!["wrong way"],
            vec!["opposite"],
            vec!["revers", "turn"],
        ],
        _ => vec![],
    }
}

/// Two rooms with furniture and a door between them.
fn case(kind: &'static str, rng: &mut StdRng) -> Case {
    case_of(&[kind], rng)
}

/// With all of these wrong at once.
pub fn case_of(kinds: &[&'static str], rng: &mut StdRng) -> Case {
    'again: loop {
        let door = rng.random_range(1.0..5.0);
        let wide = if kinds.contains(&"narrow") {
            rng.random_range(0.24..0.36)
        } else {
            0.9
        };
        // On the cells, so that the door is as wide as it is said.
        let snap = |v: f64| (v / RES).round() * RES;
        let wide = snap(wide);
        let (low, high) = (snap(door - wide / 2.0), snap(door - wide / 2.0) + wide);
        let mut known = vec![[4.9, 0.0, 5.1, low], [4.9, high, 5.1, 6.0]];
        for _ in 0..5 {
            let (x, y) = (rng.random_range(0.3..9.0), rng.random_range(0.3..5.0));
            let (w, h) = (rng.random_range(0.3..0.9), rng.random_range(0.3..0.9));
            // Not in front of the door.
            if x > 6.0 || x + w < 4.0 {
                known.push([x, y, x + w, y + h]);
            }
        }
        let start = Pose2D::new(
            rng.random_range(0.6..3.8),
            rng.random_range(0.6..5.4),
            rng.random_range(-3.1..3.1),
        );
        let goal = Point2D::new(rng.random_range(6.2..9.3), rng.random_range(0.7..5.3));
        let mut case = Case {
            kind: kinds[0],
            known,
            hidden: vec![],
            start,
            goal,
            goal_yaw: None,
            pose_error: [0.0; 3],
            laser_yaw: 0.0,
            scan_shift: 0.0,
            scans_until: f64::INFINITY,
            base: (1.0, 1.0),
            words: vec![],
            radius: RADIUS,
            footprint: None,
            zones: Zones::new(),
            people: vec![],
        };
        let cells = case.cells(true);
        if room(&cells, start.x, start.y) < 0.4 || room(&cells, goal.x, goal.y) < 0.45 {
            continue;
        }
        let side = |rng: &mut StdRng| if rng.random_bool(0.5) { 1.0 } else { -1.0 };
        let around = |p: Point2D, w: f64, h: f64| [p.x - w, p.y - h, p.x + w, p.y + h];
        for kind in kinds {
            match *kind {
                "goal_on_map" => {
                    let block = around(goal, 0.8, 0.8);
                    if block[0] < 6.0 {
                        continue 'again;
                    }
                    case.known.push(block);
                }
                "goal_seen" => {
                    let (w, h) = (rng.random_range(0.25..0.4), rng.random_range(0.25..0.4));
                    case.hidden.push(around(goal, w, h));
                }
                "shut" => {
                    let half = rng.random_range(0.4..0.6);
                    let at = Point2D::new(5.0 + rng.random_range(0.0..0.2), (low + high) / 2.0);
                    case.hidden.push(around(at, 0.2, half));
                }
                "scans_stop" => case.scans_until = 3.0,
                "clock" => case.scan_shift = side(rng) * rng.random_range(3.0..30.0),
                "laser_turned" => {
                    case.laser_yaw =
                        [1.0, 2.0, -1.0][rng.random_range(0..3)] * std::f64::consts::FRAC_PI_2;
                }
                "wrong_pose" => {
                    let turn = side(rng) * rng.random_range(0.6..2.0);
                    let way = rng.random_range(-3.1..3.1f64);
                    let far = rng.random_range(0.8..1.6);
                    case.pose_error = [far * way.cos(), far * way.sin(), turn];
                    // It must be a place where the robot could be.
                    if room(
                        &cells,
                        start.x + case.pose_error[0],
                        start.y + case.pose_error[1],
                    ) < 0.4
                    {
                        continue 'again;
                    }
                }
                "base_dead" => case.base = (0.0, 0.0),
                "base_reversed" => case.base = (1.0, -1.0),
                _ => {}
            }
        }
        case.words = words(kinds[0]);
        return case;
    }
}

pub struct Run {
    pub status: NavigationStatus,
    pub navigator: Recorder<BufWriter<File>>,
    pub truth: Pose2D,
    /// Time since the goal was given, place, speed and heading, five times a second.
    pub track: Vec<[f64; 5]>,
    /// How many times it ran into something.
    pub bumps: usize,
    /// Each time it and a person touched, and whether it was moving.
    pub hits: Vec<Value>,
}

fn shifted(p: Pose2D, by: [f64; 3]) -> Pose2D {
    Pose2D::new(p.x + by[0], p.y + by[1], normalize_angle(p.yaw + by[2]))
}

/// `file` gets the recording.
pub fn run(case: &Case, file: Option<&Path>) -> Result<Run> {
    let (known, all) = (case.cells(false), case.cells(true));
    let occupancy: Vec<i8> = known.iter().map(|&o| 100 * i8::from(o)).collect();
    let map = OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &occupancy,
    };
    let config = NavigatorConfig {
        robot_radius: case.radius,
        footprint: case.footprint.clone(),
        ..Default::default()
    };
    let mut navigator = match file {
        Some(file) => {
            let file = BufWriter::new(File::create(file)?);
            Recorder::new(config, &map, file)?
        }
        None => Recorder::off(Navigator::new(config, &map)?),
    };
    let mut truth = case.start;
    // Turned about the start, as if the localizer began there wrongly.
    let turn = case.pose_error[2];
    let told = |p: Pose2D| {
        let (s, c) = turn.sin_cos();
        let (x, y) = (p.x - case.start.x, p.y - case.start.y);
        let at = Pose2D::new(
            case.start.x + c * x - s * y,
            case.start.y + s * x + c * y,
            p.yaw,
        );
        shifted(at, case.pose_error)
    };
    if !case.zones.is_empty() {
        navigator.set_zones(case.zones.clone())?;
    }
    navigator.set_goal(Goal {
        position: case.goal,
        yaw: case.goal_yaw,
    })?;
    let mut speed: (f64, f64) = (0.0, 0.0);
    let (mut people, mut hits) = (case.people.clone(), Vec::new());
    let mut track = Vec::new();
    let (mut bumps, mut held) = (0, false);
    for k in 0..(LONGEST / DT) as usize {
        let time = 100.0 + k as f64 * DT;
        if k % 4 == 0 {
            track.push([time - 100.0, truth.x, truth.y, speed.0, truth.yaw]);
        }
        let there: Vec<Point2D> = people.iter().map(|p| p.at(p.along)).collect();
        if k % 4 == 0 && time - 100.0 < case.scans_until {
            let step = std::f64::consts::TAU / BEAMS as f64;
            let ranges: Vec<f64> = (0..BEAMS)
                .map(|i| {
                    let (s, c) = (truth.yaw + case.laser_yaw + i as f64 * step).sin_cos();
                    let hit = (1..(RANGE / 0.02) as usize)
                        .map(|n| 0.02 * n as f64)
                        .find(|r| {
                            let (x, y) = (truth.x + r * c, truth.y + r * s);
                            there.iter().any(|p| (x - p.x).hypot(y - p.y) < PERSON)
                                || all[(y / RES) as usize * WIDTH + (x / RES) as usize]
                        });
                    hit.unwrap_or(f64::INFINITY)
                })
                .collect();
            let limits = (0.05, RANGE);
            let stamp = time + case.scan_shift;
            navigator.observe_scan(&Scan::from_ranges(
                told(truth),
                stamp,
                0.0,
                step,
                &ranges,
                limits,
            ));
        }
        let update = navigator.update(&RobotState {
            pose: told(truth),
            linear: speed.0,
            angular: speed.1,
            time,
        });
        if matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        ) {
            break;
        }
        let wanted = (update.linear * case.base.0, update.angular * case.base.1);
        speed.0 += (wanted.0 - speed.0).clamp(-0.125, 0.125);
        speed.1 += (wanted.1 - speed.1).clamp(-0.16, 0.16);
        let next = unicycle_step(truth, speed.0, speed.1, DT);
        let hit = |n: usize, person: &Person, moving: bool, truth: Pose2D, speed: (f64, f64)| {
            let at = person.at(person.along);
            json!({"time": time - 100.0, "person": n, "moving": moving, "at": [at.x, at.y],
                   "speed": [speed.0, speed.1], "robot": [truth.x, truth.y, truth.yaw]})
        };
        // Walls hold it, and people do.
        let mut held_by_someone = false;
        for (n, person) in people.iter_mut().enumerate() {
            let Some(shape) = &case.footprint else { break };
            let gap = person.gap(person.along, next, shape);
            if gap < 0.0 && gap < person.gap(person.along, truth, shape) {
                held_by_someone = true;
                if person.startle(time) {
                    hits.push(hit(n, person, true, truth, speed));
                }
            }
        }
        let free = match &case.footprint {
            Some(shape) => fits(&all, shape, next, -0.02),
            None => room(&all, next.x, next.y) >= case.radius - 0.02,
        };
        if free && !held_by_someone {
            truth = next;
        } else {
            speed.0 = 0.0;
            if case.footprint.is_none() {
                truth.yaw = next.yaw;
            } else {
                speed.1 = 0.0;
            }
        }
        bumps += usize::from(!free && !held);
        held = !free;
        if let Some(shape) = &case.footprint {
            for (n, person) in people.iter_mut().enumerate() {
                if person.walk(truth, shape, time) {
                    let moving = speed.0.abs() > 0.05 || speed.1.abs() > 0.1;
                    hits.push(hit(n, person, moving, truth, speed));
                }
            }
        }
    }
    let status = navigator.status();
    Ok(Run {
        status,
        navigator,
        truth,
        track,
        bumps,
        hits,
    })
}

/// Whether the robot arrives with this.
fn helps(case: &Case, first: &Run, fix: &Fix) -> Result<bool> {
    let mut case = case.clone();
    Ok(follow(&mut case, first.truth, fix) && arrives(&case, &run(&case, None)?))
}

pub fn arrives(case: &Case, run: &Run) -> bool {
    let away = (run.truth.x - case.goal.x).hypot(run.truth.y - case.goal.y);
    run.status == NavigationStatus::Reached && away < 0.4
}

/// Does what is suggested to a robot that ended up at `truth`. False if it cannot be tried.
pub fn follow(case: &mut Case, truth: Pose2D, fix: &Fix) -> bool {
    match fix {
        Fix::ShiftScanTimes(by) => case.scan_shift += by,
        Fix::TurnSensor { by, .. } => case.laser_yaw -= by,
        Fix::FlipSensor { .. } => return false,
        Fix::MoveEstimate { pose, .. } => {
            // Started again from there with the pose put right.
            case.start = truth;
            let t = truth;
            case.pose_error = [
                pose.x - t.x,
                pose.y - t.y,
                normalize_angle(pose.yaw - t.yaw),
            ];
        }
        Fix::MoveRobot(p) => (case.start.x, case.start.y) = (p.x, p.y),
        Fix::MoveGoal(p) => case.goal = *p,
        Fix::TurnGoal(yaw) => case.goal_yaw = Some(*yaw),
        Fix::Clear(places) => {
            let near = |b: &Block, p: &Point2D| {
                p.x > b[0] - 0.2 && p.x < b[2] + 0.2 && p.y > b[1] - 0.2 && p.y < b[3] + 0.2
            };
            case.hidden.retain(|b| !places.iter().any(|p| near(b, p)));
        }
        Fix::OpenZones(_) => return false,
        Fix::SmallerRadius(r) => case.radius = *r,
        Fix::TryAgain => {}
    }
    true
}

/// For `scripts/parity/nav2_stranded.py`.
pub fn write_problems(dir: &Path, problems: Vec<Value>) -> Result<()> {
    write(
        &dir.join("problems.json"),
        serde_json::to_string_pretty(&json!({"resolution": RES, "width": WIDTH, "height": HEIGHT,
            "radius": RADIUS, "range": RANGE, "beams": BEAMS, "longest": LONGEST, "problems": problems}))?,
    )
}

pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let dir = dir.join("stranded");
    std::fs::create_dir_all(&dir)?;
    let each = count.div_ceil(KINDS.len());
    let mut cases = Vec::new();
    for (k, (kind, _)) in KINDS.iter().enumerate() {
        let mut rng = StdRng::seed_from_u64(1700 + 100 * seed + k as u64);
        cases.extend((0..each).map(|_| case(kind, &mut rng)));
    }
    // In four threads, since the drives take a while.
    let one = |(id, case): (usize, &Case)| -> std::result::Result<Value, String> {
        let text = |e: Box<dyn std::error::Error>| e.to_string();
        let file = dir.join(format!("drive_{id}.rrnav"));
        let run = run(case, Some(&file)).map_err(text)?;
        let t = Instant::now();
        let why = run.navigator.explain();
        let time = t.elapsed().as_secs_f64() * 1e3;
        let fixes: Vec<&Fix> = why.problems.iter().flat_map(|p| &p.fixes).collect();
        let mut good = 0;
        for fix in &fixes {
            good += usize::from(helps(case, &run, fix).map_err(text)?);
        }
        let reached = run.status == NavigationStatus::Reached;
        Ok(
            json!({"id": id, "solved": reached, "text": why.to_string(), "time_ms": time,
                  "suggested": fixes.len(), "good": good, "status": format!("{:?}", run.status)}),
        )
    };
    let results: std::result::Result<Vec<Value>, String> = std::thread::scope(|scope| {
        let part = cases.len().div_ceil(4).max(1);
        let one = &one;
        let threads: Vec<_> = cases
            .chunks(part)
            .enumerate()
            .map(|(k, cases)| {
                scope.spawn(move || {
                    let numbered = cases.iter().enumerate();
                    numbered
                        .map(|(i, c)| one((k * part + i, c)))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        threads
            .into_iter()
            .flat_map(|t| t.join().expect("no panic"))
            .collect()
    });
    let problems = cases.iter().enumerate();
    let problems = problems.map(|(id, c)| c.json(id)).collect();
    write_problems(&dir, problems)?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(
            &json!({"planner": "RustRobotics explain", "results": results?}),
        )?,
    )?;
    println!("stranded: {} cases -> {}", cases.len(), dir.display());
    Ok(())
}

pub fn compare(dir: &Path) -> Result<String> {
    if !dir.join("stranded/problems.json").exists() {
        return Ok(String::new());
    }
    report(&dir.join("stranded"), "Why a robot does not arrive", &KINDS)
}
