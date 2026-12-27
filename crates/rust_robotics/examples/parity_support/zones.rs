//! Drives with places to keep out of or to go slowly in, for
//! [`Navigator`](rust_robotics::navigation::Navigator) and Nav2
//! (`scripts/parity/nav2_stranded.py --zones`). Both read the same files, made
//! as Nav2 wants them.

use std::fmt::Write as _;
use std::path::Path;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::navigation::{zones::Zones, NavigationStatus};
use serde_json::{json, Value};

use super::stranded::{self, Block, Case, HEIGHT, RADIUS, RES, WIDTH};
use super::{write, Result};

const KINDS: [(&str, &str); 5] = [
    ("around", "Zone to keep out of on the way"),
    ("slow", "Slow zone on the way"),
    ("inside", "Robot starts in a zone to keep out of"),
    ("goal_closed", "Goal in a zone to keep out of"),
    ("door_closed", "Zone to keep out of in the only door"),
];
/// Speed in the slow zones \[m/s\], and top speed of both.
const SLOW: f64 = 0.2;
const TOP: f64 = 0.5;

fn overlaps(a: &Block, b: &Block, more: f64) -> bool {
    a[0] < b[2] + more && b[0] < a[2] + more && a[1] < b[3] + more && b[1] < a[3] + more
}

/// The zone of one case, none if it would leave no way or not matter.
fn zone(kind: &str, case: &Case, rng: &mut StdRng) -> Option<Block> {
    let snap = |b: Block| b.map(|v| (v / RES).round() * RES);
    let around = |x: f64, y: f64, w: f64, h: f64| snap([x - w, y - h, x + w, y + h]);
    let (s, g) = (case.start, case.goal);
    let (low, high) = (case.known[0][3], case.known[1][1]);
    let door = (5.0, (low + high) / 2.0);
    let far = |p: (f64, f64), b: &Block, more: f64| !overlaps(&[p.0, p.1, p.0, p.1], b, more);
    let (start, goal) = ((s.x, s.y), (g.x, g.y));
    let block = match kind {
        "around" | "slow" => {
            // Between the door and the goal, or before the door.
            let from = if rng.random_bool(0.5) { start } else { goal };
            let t = rng.random_range(0.4..0.6);
            let (x, y) = (
                from.0 + t * (door.0 - from.0),
                from.1 + t * (door.1 - from.1),
            );
            around(
                x,
                y,
                rng.random_range(0.35..0.6),
                rng.random_range(0.35..0.6),
            )
        }
        "inside" => around(
            s.x,
            s.y,
            rng.random_range(0.4..0.7),
            rng.random_range(0.4..0.7),
        ),
        "goal_closed" => around(
            g.x,
            g.y,
            rng.random_range(0.6..0.9),
            rng.random_range(0.6..0.9),
        ),
        "door_closed" => snap([4.7, 0.0, 5.3, 6.0]),
        _ => return None,
    };
    let fine = match kind {
        // There must be room to pass it by, in any way one drives.
        "around" => {
            far(start, &block, 0.5)
                && far(goal, &block, 0.6)
                && far(door, &block, 1.0)
                && case.known.iter().all(|b| !overlaps(b, &block, 0.75))
                && block[1] > 0.8
                && block[3] < 5.2
                && block[0] > 0.8
                && block[2] < 9.2
        }
        "slow" => far(start, &block, 0.4) && far(goal, &block, 0.5),
        "inside" => far(goal, &block, 0.5) && far(door, &block, 0.6),
        "goal_closed" => block[0] > 6.0 && far(door, &block, 0.6),
        _ => true,
    };
    fine.then_some(block)
}

/// Mask and parameters, as for Nav2.
fn write_files(dir: &Path, id: usize, kind: &str, zone: Block) -> Result<String> {
    let slow = kind == "slow";
    // 40 % of the top speed.
    let shade = if slow { 153 } else { 0u8 };
    let mut image = format!("P5\n{WIDTH} {HEIGHT}\n255\n").into_bytes();
    for y in (0..HEIGHT).rev() {
        for x in 0..WIDTH {
            let (x, y) = ((x as f64 + 0.5) * RES, (y as f64 + 0.5) * RES);
            let inside = x >= zone[0] && y >= zone[1] && x < zone[2] && y < zone[3];
            image.push(if inside { shade } else { 255 });
        }
    }
    std::fs::write(dir.join(format!("mask_{id}.pgm")), image)?;
    write(
        &dir.join(format!("mask_{id}.yaml")),
        format!("image: mask_{id}.pgm\nmode: scale\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 1.0\nfree_thresh: 0.0\n"),
    )?;
    let kind = u8::from(slow);
    let name = format!("filter_{id}.yaml");
    write(
        &dir.join(&name),
        format!("costmap_filter_info_server:\n  ros__parameters:\n    use_sim_time: false\n    type: {kind}\n    filter_info_topic: \"/costmap_filter_info\"\n    mask_topic: \"/filter_mask\"\n    base: 0.0\n    multiplier: 1.0\nfilter_mask_server:\n  ros__parameters:\n    use_sim_time: false\n    frame_id: \"map\"\n    topic_name: \"/filter_mask\"\n    yaml_filename: \"mask_{id}.yaml\"\n"),
    )?;
    Ok(name)
}

pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let dir = dir.join("zones");
    std::fs::create_dir_all(&dir)?;
    let each = count.div_ceil(KINDS.len());
    let mut cases = Vec::new();
    for (k, (kind, _)) in KINDS.iter().enumerate() {
        let mut rng = StdRng::seed_from_u64(9100 + 100 * seed + k as u64);
        while cases.len() < (k + 1) * each {
            let case = stranded::case_of(&["nothing"], &mut rng);
            if let Some(zone) = zone(kind, &case, &mut rng) {
                cases.push((*kind, case, zone));
            }
        }
    }
    let mut problems = Vec::new();
    for (id, (kind, case, zone)) in cases.iter_mut().enumerate() {
        let filter = write_files(&dir, id, kind, *zone)?;
        case.zones = Zones::from_nav2(dir.join(&filter))?;
        let mut problem = case.json(id);
        problem["kind"] = json!(kind);
        problem["zone"] = json!(zone);
        problem["filter"] = json!(filter);
        problems.push(problem);
    }
    let one = |id: usize, case: &Case| -> std::result::Result<Value, String> {
        let file = dir.join(format!("drive_{id}.rrnav"));
        let run = stranded::run(case, Some(&file)).map_err(|e| e.to_string())?;
        Ok(
            json!({"id": id, "solved": run.status == NavigationStatus::Reached,
            "text": run.navigator.explain().to_string(), "track": run.track}),
        )
    };
    let results = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..4)
            .map(|k| {
                let (one, cases) = (&one, &cases);
                scope.spawn(move || {
                    let mine = cases.iter().enumerate().skip(k).step_by(4);
                    mine.map(|(id, c)| one(id, &c.1)).collect::<Vec<_>>()
                })
            })
            .collect();
        let all = threads
            .into_iter()
            .flat_map(|t| t.join().expect("no panic"));
        all.collect::<std::result::Result<Vec<Value>, String>>()
    })?;
    stranded::write_problems(&dir, problems)?;
    write(
        &dir.join("results_rust.json"),
        json!({"planner": "RustRobotics", "results": results}).to_string(),
    )?;
    println!("zones: {} cases -> {}", cases.len(), dir.display());
    Ok(())
}

/// What a drive did about its zone.
#[derive(Default)]
struct Score {
    drives: usize,
    reached: usize,
    seconds: Vec<f64>,
    /// How far the robot's body got into the zone, and its centre \[m\].
    body: Vec<f64>,
    centre: Vec<f64>,
    /// Fastest in the zone \[m/s\], and how far in it was faster than allowed \[m\].
    fastest: Vec<f64>,
    faster: Vec<f64>,
    named: usize,
}

fn score(kind: &str, problems: &[Value], results: &[Value]) -> Score {
    let mut score = Score::default();
    for problem in problems.iter().filter(|p| p["kind"] == kind) {
        let Some(r) = results.iter().find(|r| r["id"] == problem["id"]) else {
            continue;
        };
        score.drives += 1;
        let z: Vec<f64> = (0..4).filter_map(|k| problem["zone"][k].as_f64()).collect();
        let (mut body, mut centre, mut fastest) = (0.0f64, 0.0f64, 0.0f64);
        let (mut last, mut faster) = (0.0, 0.0f64);
        let mut outside = kind != "inside";
        for step in r["track"].as_array().into_iter().flatten() {
            let v = |k: usize| step[k].as_f64().unwrap_or(0.0);
            let (t, x, y, speed) = (v(0), v(1), v(2), v(3));
            let out = (z[0] - x).max(x - z[2]).max(0.0);
            let out = out.hypot((z[1] - y).max(y - z[3]).max(0.0));
            let within = (x - z[0]).min(z[2] - x).min(y - z[1]).min(z[3] - y);
            // Coming back counts for a robot that started there.
            outside |= out > RADIUS + 0.1;
            if outside {
                body = body.max(if within > 0.0 {
                    RADIUS + within
                } else {
                    RADIUS - out
                });
                centre = centre.max(within);
            }
            if within > 0.0 {
                if speed.abs() > SLOW + 0.02 {
                    faster += speed.abs() * (t - last);
                }
                fastest = fastest.max(speed.abs());
            }
            last = t;
        }
        if r["solved"] == true {
            score.reached += 1;
            score.seconds.push(last);
        }
        score.body.push(body);
        score.centre.push(centre);
        score.fastest.push(fastest);
        score.faster.push(faster);
        // Nav2's filters always say that they got their mask.
        let lines = r["text"].as_str().unwrap_or("").lines();
        let text: Vec<_> = lines
            .filter(|l| !(l.contains("KeepoutFilter: ") || l.contains("SpeedFilter: ")))
            .collect();
        let text = text.join("\n").to_lowercase();
        let tells = |words: &[&str]| words.iter().all(|w| text.contains(w));
        score.named +=
            usize::from(tells(&["zone"]) || tells(&["keepout"]) || tells(&["filter", "goal"]));
    }
    score
}

fn median(values: &[f64]) -> f64 {
    let mut values = values.to_vec();
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied().unwrap_or(f64::NAN)
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("zones");
    let read = |name: &str| -> Result<Value> {
        Ok(serde_json::from_str(&std::fs::read_to_string(
            dir.join(name),
        )?)?)
    };
    let problems = read("problems.json")?;
    let problems = problems["problems"].as_array().cloned().unwrap_or_default();
    let mut text = format!(
        "### Zones\n\nSlow means {SLOW} m/s of {TOP} m/s.\n\n| | | Arrived | Zone named | Median time | Body in the zone by more than 5 cm | Centre in it | Deepest body | Fastest in it | Driven too fast in it |\n|---|---|---|---|---|---|---|---|---|---|\n"
    );
    let all = [
        "results_rust.json",
        "results_nav2.json",
        "results_nav2_inflated.json",
    ];
    let all = all.map(read);
    for (kind, title) in KINDS {
        for results in all.iter().flatten() {
            let list = results["results"].as_array().cloned().unwrap_or_default();
            let s = score(kind, &problems, &list);
            let slow = kind == "slow";
            let most = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
            let over = |v: &[f64], least: f64| match slow {
                true => "".to_string(),
                false => format!("{}", v.iter().filter(|&&x| x > least).count()),
            };
            let deepest = if slow {
                String::new()
            } else {
                format!("{:.2} m", most(&s.body))
            };
            let fastest = match slow {
                true => format!(
                    "median {:.2}, most {:.2} m/s",
                    median(&s.fastest),
                    most(&s.fastest)
                ),
                false => String::new(),
            };
            let faster = match slow {
                true => format!(
                    "median {:.2}, most {:.2} m",
                    median(&s.faster),
                    most(&s.faster)
                ),
                false => String::new(),
            };
            writeln!(
                text,
                "| {title} | {} | {}/{} | {} | {:.1} s | {} | {} | {deepest} | {fastest} | {faster} |",
                results["planner"].as_str().unwrap_or("?"),
                s.reached,
                s.drives,
                s.named,
                median(&s.seconds),
                over(&s.body, 0.05),
                over(&s.centre, 0.0),
            )?;
        }
    }
    Ok(text)
}
