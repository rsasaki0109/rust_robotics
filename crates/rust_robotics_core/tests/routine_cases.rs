//! What a routine does in many made-up cases, step by step, is written down in
//! `routine_cases.json`. `ros2_nodes/launch/routine_test.py` lets the routines for
//! ROS 2 do the same, so that both go on alike.
//!
//! `UPDATE=1 cargo test -p rust_robotics_core --test routine_cases` writes it anew.

use rust_robotics_core::routine::{Attempt, Outcome, Performer, Progress, Routine, Step};

struct Dice(u32);

impl Dice {
    fn below(&mut self, n: u32) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 16) % n
    }

    /// Each of three facts in one of so many cases.
    fn facts(&mut self, n: u32) -> Vec<u32> {
        (0..3).filter(|_| self.below(n) == 0).collect()
    }
}

/// A step, by its number: what comes of it, and which facts are not true after that.
type Planned = (usize, u32, Vec<u32>);

struct Robot {
    gives: Vec<Vec<u32>>,
    facts: Vec<u32>,
    planned: Vec<Planned>,
    did: Vec<String>,
}

impl Performer<u32> for Robot {
    fn is_true(&mut self, fact: u32) -> bool {
        self.facts.contains(&fact)
    }

    fn go_on(&mut self, attempt: &Attempt) -> Progress {
        if attempt.begins {
            let after = attempt.after.unwrap_or("");
            let did = format!("{} {} {after}", attempt.way_name, attempt.before);
            self.did.push(did.trim().to_string());
        }
        let step: usize = attempt.step[1..].parse().unwrap();
        if self.planned.first().is_some_and(|p| p.0 == step) {
            let (_, progress, lost) = self.planned.remove(0);
            self.facts.retain(|fact| !lost.contains(fact));
            return match progress {
                0 => Progress::Busy,
                1 => Progress::Done,
                _ => Progress::Failed("no way".into()),
            };
        }
        self.facts.extend(&self.gives[step]);
        Progress::Done
    }

    fn stop(&mut self, attempt: &Attempt) {
        self.did.push(format!("stop {}", attempt.way_name));
    }

    fn describe(&self, fact: u32) -> String {
        format!("not {fact}")
    }
}

/// `stubborn`: each step needs what the one before gives, and one of them fails again and again.
fn case(dice: &mut Dice, stubborn: bool) -> String {
    let more = if stubborn { 6 } else { 0 };
    let tries = more + dice.below(7) as usize;
    let count = more / 2 + 1 + dice.below(5 - more as u32 / 2) as usize;
    let (mut steps, mut said, mut gives) = (vec![], vec![], vec![]);
    for k in 0..count {
        let mut facts = [dice.facts(6), dice.facts(6), dice.facts(2)];
        if stubborn {
            let k = k as u32;
            facts = [
                (k > 0).then(|| k - 1).into_iter().collect(),
                vec![],
                vec![k],
            ];
        }
        let (ways, rounds) = (1 + dice.below(3), 1 + dice.below(3) as usize);
        let rounds = if stubborn { 1 } else { rounds };
        let within = [2.0, 1000.0][dice.below(2) as usize];
        let unless_so = dice.below(4) == 0;
        let mut step = Step::new(&format!("s{k}")).rounds(rounds).within(within);
        let [needs, keeps, given] = &facts;
        step = needs.iter().fold(step, |step, &f| step.needs(f));
        step = keeps.iter().fold(step, |step, &f| step.keeps(f));
        step = given.iter().fold(step, |step, &f| step.gives(f));
        step = (1..ways).fold(step, |step, w| step.or(&format!("s{k}w{w}")));
        steps.push(if unless_so { step.unless_so() } else { step });
        said.push(format!(
            r#"{{"needs":{needs:?},"keeps":{keeps:?},"gives":{given:?},"ways":{ways},"rounds":{rounds},"within":{within},"unless_so":{unless_so}}}"#
        ));
        gives.push(given.clone());
    }
    let facts = dice.facts(2);
    let mut planned: Vec<Planned> = (0..dice.below(12))
        .map(|_| {
            (
                dice.below(count as u32) as usize,
                dice.below(3),
                dice.facts(3),
            )
        })
        .collect();
    if stubborn {
        let step = count - 1 - dice.below(2) as usize;
        planned = vec![(step, 2, vec![]); 4 + dice.below(10) as usize];
    }
    let plan = planned.iter().map(|(s, p, l)| format!("[{s},{p},{l:?}]"));
    let plan = plan.collect::<Vec<_>>().join(",");
    let begins = format!("{facts:?}");
    let mut robot = Robot {
        gives,
        facts,
        planned,
        did: vec![],
    };
    let mut routine = Routine::new(steps).with_tries(tries);
    let mut time = 0.0;
    while routine.go_on(&mut robot, time) == Outcome::Busy {
        time += 1.0;
        assert!(time < 1000.0, "it does not end");
    }
    let why = routine.why().unwrap_or_default().replace('\n', "\\n");
    format!(
        r#"{{"tries":{tries},"steps":[{}],"facts":{begins},"plan":[{plan}],"did":{:?},"setbacks":{:?},"time":{time},"why":"{why}"}}"#,
        said.join(","),
        robot.did,
        routine
            .setbacks()
            .iter()
            .map(|s| s.to_string())
            .collect::<Vec<_>>(),
    )
}

#[test]
fn does_what_is_written_down() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/routine_cases.json");
    let mut dice = Dice(11);
    let all: Vec<_> = (0..260).map(|k| case(&mut dice, k >= 200)).collect();
    let all = format!("[\n{}\n]\n", all.join(",\n"));
    if std::env::var_os("UPDATE").is_some() {
        std::fs::write(path, &all).unwrap();
    }
    let known = std::fs::read_to_string(path).unwrap().replace('\r', "");
    for (is, was) in all.lines().zip(known.lines()) {
        assert_eq!(is, was);
    }
    assert_eq!(all.lines().count(), known.lines().count());
}
