//! Drives that do not arrive for two reasons at once: are both told, and how often
//! does the robot have to be asked until it arrives, if what it says is done?

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics::navigation::explain::{Explanation, Obstacle, Reason};
use rust_robotics::navigation::NavigationStatus;
use serde_json::{json, Value};

use super::stranded::{arrives, case_of, follow, run, words, write_problems, Case, KINDS};
use super::{median, results_files, write, Result};

/// Times that it is asked at most.
const ROUNDS: usize = 4;

/// These are about the same thing.
const APART: [[&str; 2]; 5] = [
    ["goal_on_map", "goal_seen"],
    ["narrow", "shut"],
    ["scans_stop", "clock"],
    ["laser_turned", "wrong_pose"],
    ["base_dead", "base_reversed"],
];

fn is_told(kind: &str, reason: &Reason) -> bool {
    let of_goal = |by: Obstacle| match reason {
        Reason::GoalBlocked { by: b, .. } | Reason::GoalEnclosed { by: b, .. } => *b == by,
        _ => false,
    };
    match kind {
        "goal_on_map" => of_goal(Obstacle::OnMap),
        "goal_seen" => of_goal(Obstacle::Seen),
        "narrow" => {
            matches!(reason, Reason::TooNarrow { by, .. } if *by == Obstacle::OnMap)
        }
        "shut" => matches!(reason, Reason::TooNarrow { by, .. } if *by == Obstacle::Seen),
        "scans_stop" => matches!(reason, Reason::ScansStopped { .. }),
        "clock" => matches!(reason, Reason::ClocksDiffer { .. }),
        "laser_turned" | "wrong_pose" => matches!(reason, Reason::ScanOffMap { .. }),
        "base_dead" => matches!(reason, Reason::BaseDoesNotFollow { .. }),
        "base_reversed" => matches!(reason, Reason::TurnsBackwards),
        _ => false,
    }
}

#[derive(Default)]
struct Row {
    cases: usize,
    told: usize,
    /// Reasons that are not among the two.
    others: usize,
    /// Arrived after asking this often.
    rounds: [usize; ROUNDS],
    times: Vec<f64>,
    /// Each problem with what was said at first, to be compared with others.
    said: Vec<(Value, Value)>,
}

/// Does all that is said, the first suggestion for each. What has none is repaired.
fn done(case: &mut Case, run: &super::stranded::Run, why: &Explanation) {
    for problem in &why.problems {
        match (&problem.reason, problem.fixes.first()) {
            (_, Some(fix)) => {
                follow(case, run.truth, fix);
            }
            (Reason::ScansStopped { .. }, _) => case.scans_until = f64::INFINITY,
            (Reason::BaseDoesNotFollow { .. } | Reason::TurnsBackwards, _) => {
                case.base = (1.0, 1.0);
            }
            (Reason::TooNarrow { .. }, _) => case.radius = 0.1,
            _ => {}
        }
    }
}

fn row(pair: [&'static str; 2], cases: usize, seed: u64) -> Result<Row> {
    let number = |k: &str| KINDS.iter().position(|x| x.0 == k).unwrap_or(0) as u64;
    let seed = 10_000 * (seed + 1) + 100 * number(pair[0]) + number(pair[1]);
    let mut rng = StdRng::seed_from_u64(seed);
    let mut row = Row::default();
    while row.cases < cases {
        let mut case = case_of(&pair, &mut rng);
        let mut last = run(&case, None)?;
        if last.status == NavigationStatus::Reached {
            continue;
        }
        row.cases += 1;
        let mut problem = case.json(0);
        problem["both"] = json!(pair.map(|k| json!({"kind": k, "words": words(k)})));
        for round in 0..ROUNDS {
            let clock = Instant::now();
            let why = last.navigator.explain();
            row.times.push(clock.elapsed().as_secs_f64() * 1e3);
            if round == 0 {
                let answer = json!({"solved": false, "text": why.to_string(),
                                    "time_ms": row.times[row.times.len() - 1]});
                row.said.push((problem.take(), answer));
                let mut reasons = why.problems.iter().map(|p| &p.reason);
                let told = |k: &&str| why.problems.iter().any(|p| is_told(k, &p.reason));
                row.told += usize::from(pair.iter().all(told));
                let other = |r: &&Reason| !pair.iter().any(|k| is_told(k, r));
                row.others += usize::from(reasons.any(|r| other(&r)));
            }
            if std::env::var_os("SHOW").is_some() {
                println!("{pair:?} {} round {round}: {why}\n", row.cases);
            }
            done(&mut case, &last, &why);
            last = run(&case, None)?;
            if arrives(&case, &last) {
                row.rounds[round] += 1;
                break;
            }
        }
    }
    Ok(row)
}

pub fn run_all(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let kinds: Vec<&str> = KINDS
        .iter()
        .map(|k| k.0)
        .filter(|k| *k != "nothing")
        .collect();
    let pairs = (0..kinds.len()).flat_map(|b| (0..b).map(move |a| (a, b)));
    let pairs: Vec<[&str; 2]> = pairs
        .map(|(a, b)| [kinds[a], kinds[b]])
        .filter(|pair| !APART.contains(pair))
        .collect();
    let cases = count.div_ceil(pairs.len());
    let next = AtomicUsize::new(0);
    let mut rows = std::thread::scope(|scope| {
        let work = || {
            let mut done = Vec::new();
            while let Some(pair) = pairs.get(next.fetch_add(1, Ordering::Relaxed)) {
                let row = row(*pair, cases, seed).map_err(|e| e.to_string())?;
                done.push((*pair, row));
            }
            Ok::<_, String>(done)
        };
        let threads: Vec<_> = (0..4).map(|_| scope.spawn(work)).collect();
        let all = threads.into_iter().map(|t| t.join().expect("no panic"));
        all.collect::<std::result::Result<Vec<_>, _>>()
    })?
    .into_iter()
    .flatten()
    .collect::<Vec<_>>();
    rows.sort_by_key(|(pair, _)| pairs.iter().position(|p| p == pair));
    println!("| What is wrong | Drives | Both told | Something else told | Arrives after asking once | Twice | More often | Never | Median time [ms] | Longest [ms] |\n|---|---|---|---|---|---|---|---|---|---|");
    let print = |name: &str, r: &Row| {
        let [once, twice, more @ ..] = r.rounds;
        let more = more.iter().sum::<usize>();
        let never = r.cases - once - twice - more;
        let longest = r.times.iter().copied().fold(0.0, f64::max);
        let middle = median(&r.times);
        println!("| {name} | {} | {} | {} | {once} | {twice} | {more} | {never} | {middle:.0} | {longest:.0} |", r.cases, r.told, r.others);
    };
    let mut sum = Row::default();
    for (pair, r) in &rows {
        print(&pair.join(", "), r);
        sum.cases += r.cases;
        sum.told += r.told;
        sum.others += r.others;
        (0..ROUNDS).for_each(|k| sum.rounds[k] += r.rounds[k]);
        sum.times.extend(&r.times);
    }
    print("Together", &sum);
    let (problems, results) = numbered(rows.into_iter().flat_map(|(_, r)| r.said));
    let dir = dir.join("double_stranded");
    fs::create_dir_all(&dir)?;
    write_problems(&dir, problems)?;
    write_answers(&dir, "RustRobotics explain", results)
}

/// Problems and answers with the same numbers.
pub fn numbered(said: impl Iterator<Item = (Value, Value)>) -> (Vec<Value>, Vec<Value>) {
    let each = said.enumerate().map(|(id, (mut problem, mut answer))| {
        (problem["id"], answer["id"]) = (json!(id), json!(id));
        (problem, answer)
    });
    each.unzip()
}

pub fn write_answers(dir: &Path, planner: &str, results: Vec<Value>) -> Result<()> {
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(&json!({"planner": planner, "results": results}))?,
    )
}

/// How often each planner tells both of the two things, by the words for them.
pub fn compare(dir: &Path, title: &str, kinds: &[(&str, &str)]) -> Result<String> {
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("problems.json"))?)?;
    let problems = spec["problems"].as_array().ok_or("no problems")?;
    let mut report = format!("## {title}\n");
    for file in results_files(dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        // Problems where none, one or both are told.
        let mut told = [0; 3];
        let (mut cases, mut solved) = (0, 0);
        let mut times = Vec::new();
        // With and without a reason, of those that it did not succeed with.
        let mut each: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().ok_or("a result without id")? as usize;
            let problem = problems.get(id).ok_or("a result for no problem")?;
            cases += 1;
            times.extend(r["time_ms"].as_f64());
            if r["solved"] == true {
                solved += 1;
                continue;
            }
            let text = r["text"].as_str().unwrap_or_default().to_lowercase();
            let has = |word: &Value| {
                let word = word.as_str().unwrap_or_default().to_lowercase();
                text.contains(&word)
            };
            let mut count = 0;
            for fault in problem["both"].as_array().into_iter().flatten() {
                let mut sets = fault["words"].as_array().into_iter().flatten();
                let is_told = sets.any(|s| s.as_array().is_some_and(|s| s.iter().all(has)));
                let of = each
                    .entry(fault["kind"].as_str().unwrap_or("?"))
                    .or_default();
                of.0 += usize::from(is_told);
                of.1 += 1;
                count += usize::from(is_told);
            }
            told[count.min(2)] += 1;
        }
        let [none, one, both] = told;
        let middle = median(&times);
        report.push_str(&format!(
            "\n{}: {cases} cases, {solved} succeeded all the same, {both} both told, {one} one, {none} none, median {middle:.0} ms\n\n| What is wrong | Told |\n|---|---|\n",
            data["planner"].as_str().unwrap_or("?")
        ));
        for (kind, title) in kinds {
            if let Some((told, of)) = each.get(kind) {
                report.push_str(&format!("| {title} | {told} of {of} |\n"));
            }
        }
    }
    Ok(report)
}
