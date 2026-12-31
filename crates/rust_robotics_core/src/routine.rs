//! Several steps one after the other, and what to do if one of them does not
//! work or its result does not last.
//!
//! Each [`Step`] says which facts it needs and which it gives, such as "the box
//! is in the hand". What a robot does and how it tells whether a fact is true is
//! up to a [`Performer`]. From that, a [`Routine`] knows by itself how to go on
//! when something goes wrong:
//!
//! - A step fails, takes too long, or is done without giving what it should: it
//!   is tried in the next of its ways.
//! - A fact that a step needs is not true any more: it goes back to the step
//!   that gives it, however far that is, and on from there.
//! - All ways of a step have failed: it goes back to where that got what it
//!   needs, since that may have been wrong, such as the place of the box, and
//!   does that in the next of its ways.
//! - It still fails after all ways of that one: it goes back further, to where
//!   that one got what it needs, such as where the robot stands.
//! - A step that is done again otherwise begins with the way that it did last.
//! - After too many new tries it gives up, and tells what it tried and why each
//!   of these failed.
//!
//! It never waits: [`Routine::go_on`] is to be called again and again, for
//! example with each round of the control loop.
//!
//! ```
//! use rust_robotics_core::routine::{Attempt, Outcome, Performer, Progress, Routine, Step};
//!
//! #[derive(Clone, Copy, PartialEq)]
//! enum Fact {
//!     Seen,
//!     Held,
//! }
//!
//! /// Drops the box once.
//! #[derive(Default)]
//! struct Robot {
//!     seen: bool,
//!     held: bool,
//!     dropped: bool,
//! }
//!
//! impl Performer<Fact> for Robot {
//!     fn is_true(&mut self, fact: Fact) -> bool {
//!         match fact {
//!             Fact::Seen => self.seen,
//!             Fact::Held => self.held,
//!         }
//!     }
//!
//!     fn go_on(&mut self, attempt: &Attempt) -> Progress {
//!         match attempt.step {
//!             "look" => self.seen = true,
//!             "take" => self.held = true,
//!             "carry" if !self.dropped => {
//!                 (self.dropped, self.held, self.seen) = (true, false, false);
//!                 return Progress::Busy;
//!             }
//!             _ => {}
//!         }
//!         Progress::Done
//!     }
//! }
//!
//! let mut routine = Routine::new([
//!     Step::new("look").gives(Fact::Seen),
//!     Step::new("take").needs(Fact::Seen).gives(Fact::Held),
//!     Step::new("carry").keeps(Fact::Held),
//! ]);
//! let mut robot = Robot::default();
//! let mut time = 0.0;
//! while routine.go_on(&mut robot, time) == Outcome::Busy {
//!     time += 0.1;
//! }
//! assert!(robot.held);
//! // It looked again, as it had to take the box once more.
//! assert_eq!(routine.setbacks().len(), 1);
//! assert_eq!(routine.setbacks()[0].step, "carry");
//! ```

use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::fmt;

/// One of the things to be done, with facts of type `F`.
#[derive(Debug, Clone, PartialEq)]
pub struct Step<F> {
    name: String,
    needs: Vec<F>,
    keeps: Vec<F>,
    gives: Vec<F>,
    ways: Vec<String>,
    rounds: usize,
    patience: f64,
    unless_so: bool,
}

impl<F> Step<F> {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            needs: Vec::new(),
            keeps: Vec::new(),
            gives: Vec::new(),
            ways: [name.to_string()].into(),
            rounds: 1,
            patience: f64::INFINITY,
            unless_so: false,
        }
    }

    /// That has to be true when it begins.
    pub fn needs(mut self, fact: F) -> Self {
        self.needs.push(fact);
        self
    }

    /// That has to be true when it begins, and all the time until it is done.
    pub fn keeps(mut self, fact: F) -> Self {
        self.keeps.push(fact);
        self
    }

    /// That is true when it is done, or else it has failed.
    pub fn gives(mut self, fact: F) -> Self {
        self.gives.push(fact);
        self
    }

    /// Leave it out if all that it gives is true already when its turn comes, for
    /// example as the routine was begun once more. Not for steps that do more
    /// than that: "let go of it" gives "it is in its place", which may well be
    /// true while the hand still holds it.
    pub fn unless_so(mut self) -> Self {
        self.unless_so = true;
        self
    }

    /// Another way to do it, for when those before have failed.
    pub fn or(mut self, way: &str) -> Self {
        self.ways.push(way.to_string());
        self
    }

    /// Go through its ways so many times, instead of once.
    pub fn rounds(mut self, rounds: usize) -> Self {
        self.rounds = rounds.max(1);
        self
    }

    /// It has failed if it is not done after so long \[s\].
    pub fn within(mut self, patience: f64) -> Self {
        self.patience = patience;
        self
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}

/// What is to be done now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attempt<'a> {
    /// The name of the step.
    pub step: &'a str,
    /// Which of its ways, from zero, and what that is called: like the step, or
    /// as given to [`Step::or`].
    pub way: usize,
    pub way_name: &'a str,
    /// Whether this is the first call for it.
    pub begins: bool,
    /// How often this step was begun before.
    pub before: usize,
    /// What went wrong last, if it is on its way to mend that.
    pub after: Option<&'a str>,
}

/// How far a [`Performer`] is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Progress {
    Busy,
    Done,
    /// It does not work in this way, and why.
    Failed(String),
}

/// What does the steps, and looks how things are.
pub trait Performer<F> {
    /// Whether that is so, as far as can be told now. Best asked of a sensor,
    /// rather than remembered.
    fn is_true(&mut self, fact: F) -> bool;

    /// Do a little of that.
    fn go_on(&mut self, attempt: &Attempt) -> Progress;

    /// Stop with that before it is done, as something it keeps is not true any
    /// more or it took too long.
    fn stop(&mut self, _attempt: &Attempt) {}

    /// How to say that a fact is not true, for the reasons given.
    fn describe(&self, _fact: F) -> String {
        "something it needs is not so any more".to_string()
    }
}

/// How far a [`Routine`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    Busy,
    Done,
    /// [`Routine::why`] says why.
    GaveUp,
}

/// Something that went wrong.
#[derive(Debug, Clone, PartialEq)]
pub struct Setback {
    pub time: f64,
    /// Which step, in which of its ways, and why.
    pub step: String,
    pub way: String,
    pub why: String,
    /// The step that it went on with, if it did not give up.
    pub then: Option<String>,
}

impl fmt::Display for Setback {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:.1} s, {}", self.time, self.step)?;
        if self.way != self.step {
            write!(f, " ({})", self.way)?;
        }
        write!(f, ": {}", self.why)?;
        match &self.then {
            Some(then) => write!(f, "; went on with: {then}"),
            None => write!(f, "; gave up"),
        }
    }
}

/// Steps that are done one after the other. See the [module](self).
#[derive(Debug, Clone, PartialEq)]
pub struct Routine<F> {
    steps: Vec<Step<F>>,
    most: usize,
    at: usize,
    /// So many ways of this step failed since it began with it.
    failures: usize,
    /// The way that each step begins with.
    first: Vec<usize>,
    /// Since when it does this step, if it has begun.
    since: Option<f64>,
    /// Whether to do it even if all that it gives seems to be true.
    anew: bool,
    begun: Vec<usize>,
    /// How often each step sent it back to the one before since that was done
    /// from another start, or this one worked.
    sent: Vec<usize>,
    /// Which step failed last. Up to there it is on its way to mend that.
    failed: usize,
    setbacks: Vec<Setback>,
    outcome: Outcome,
}

impl<F: Copy + PartialEq> Routine<F> {
    pub fn new(steps: impl IntoIterator<Item = Step<F>>) -> Self {
        let steps: Vec<_> = steps.into_iter().collect();
        Self {
            most: 5,
            at: 0,
            failures: 0,
            first: steps.iter().map(|_| 0).collect(),
            since: None,
            anew: false,
            begun: steps.iter().map(|_| 0).collect(),
            sent: steps.iter().map(|_| 0).collect(),
            failed: 0,
            setbacks: Vec::new(),
            outcome: Outcome::Busy,
            steps,
        }
    }

    /// So many new tries in all before it gives up, 5 if not given.
    pub fn with_tries(mut self, most: usize) -> Self {
        self.most = most;
        self
    }

    /// Do a little more, at that time \[s\] of a clock that never goes back.
    pub fn go_on(&mut self, performer: &mut impl Performer<F>, time: f64) -> Outcome {
        if self.outcome != Outcome::Busy {
            return self.outcome;
        }
        if self.since.is_none() {
            self.leave_out(performer);
        }
        let Some(step) = self.steps.get(self.at) else {
            self.outcome = Outcome::Done;
            return self.outcome;
        };
        let begins = self.since.is_none();
        let first: &[F] = if begins { &step.needs } else { &[] };
        let facts = first.iter().chain(&step.keeps).copied();
        let missing = facts.into_iter().find(|&fact| !performer.is_true(fact));
        if let Some(fact) = missing {
            if !begins {
                performer.stop(&self.attempt(false));
            }
            let why = performer.describe(fact);
            let to = self.giver(self.at, fact);
            if let (true, true, Some(to)) = (begins, self.anew, to) {
                // Still on the way back, so this is not another failure.
                self.begin(to, true);
                self.say_then();
                return self.outcome;
            }
            return self.set_back(time, why, to);
        }
        let since = *self.since.get_or_insert(time);
        if !begins && time - since > step.patience {
            let why = alloc::format!("not done after {} s", step.patience);
            performer.stop(&self.attempt(false));
            return self.try_anew(performer, time, why);
        }
        let progress = performer.go_on(&self.attempt(begins));
        if begins {
            self.begun[self.at] += 1;
        }
        match progress {
            Progress::Busy => {}
            Progress::Failed(why) => return self.try_anew(performer, time, why),
            Progress::Done => {
                let step = &self.steps[self.at];
                let gives = step.gives.iter().copied();
                let missing = gives.into_iter().find(|&fact| !performer.is_true(fact));
                if let Some(fact) = missing {
                    let why = performer.describe(fact);
                    return self.try_anew(performer, time, why);
                }
                self.sent[self.at] = 0;
                self.begin(self.at + 1, false);
                if self.at == self.steps.len() {
                    self.outcome = Outcome::Done;
                }
            }
        }
        self.outcome
    }

    /// What it does now, unless it is done or has given up.
    pub fn now(&self) -> Option<Attempt<'_>> {
        let busy = self.outcome == Outcome::Busy && self.at < self.steps.len();
        busy.then(|| self.attempt(self.since.is_none()))
    }

    /// All that went wrong so far.
    pub fn setbacks(&self) -> &[Setback] {
        &self.setbacks
    }

    /// Why it gave up, with all that it tried.
    pub fn why(&self) -> Option<String> {
        let last = self.setbacks.last()?;
        if self.outcome != Outcome::GaveUp {
            return None;
        }
        let mut said = alloc::format!("{}: {}", last.step, last.why);
        if self.setbacks.len() > 1 {
            said += &alloc::format!(", after {} more tries:", self.setbacks.len() - 1);
            for setback in &self.setbacks {
                said += &alloc::format!("\n  - {setback}");
            }
        }
        Some(said)
    }

    fn attempt(&self, begins: bool) -> Attempt<'_> {
        let step = &self.steps[self.at];
        let way = self.way();
        let mends = self.setbacks.last().filter(|_| self.at <= self.failed);
        Attempt {
            step: &step.name,
            way,
            way_name: &step.ways[way],
            begins,
            before: self.begun[self.at] - usize::from(!begins),
            after: mends.map(|s| s.why.as_str()),
        }
    }

    /// Steps that have nothing left to give.
    fn leave_out(&mut self, performer: &mut impl Performer<F>) {
        while let Some(step) = self.steps.get(self.at) {
            let given = |&fact: &F| performer.is_true(fact);
            if self.anew || !step.unless_so || !step.gives.iter().all(given) {
                break;
            }
            self.begin(self.at + 1, false);
        }
    }

    fn way(&self) -> usize {
        (self.first[self.at] + self.failures) % self.steps[self.at].ways.len()
    }

    fn begin(&mut self, at: usize, anew: bool) {
        self.first[self.at] = self.way();
        (self.at, self.failures, self.since, self.anew) = (at, 0, None, anew);
    }

    /// The last step before that one that gives a fact.
    fn giver(&self, at: usize, fact: F) -> Option<usize> {
        let before = &self.steps[..at];
        before.iter().rposition(|step| step.gives.contains(&fact))
    }

    /// The last step before that one that gives something it needs.
    fn source(&self, at: usize) -> Option<usize> {
        let step = &self.steps[at];
        let facts = step.needs.iter().chain(&step.keeps);
        facts.filter_map(|&fact| self.giver(at, fact)).max()
    }

    /// Where to go back to as all ways of that step have failed. All on the way
    /// there are to be done in another way than the one that led here.
    fn back_from(&mut self, mut at: usize) -> Option<usize> {
        let mut to = self.source(at)?;
        self.first[at] += 1;
        loop {
            self.first[to] += 1;
            self.sent[at] += 1;
            // The way that led here first counts, but it may have been bad luck.
            let ways = self.steps[to].ways.len().max(2);
            match self.source(to) {
                Some(further) if self.sent[at] >= ways => {
                    self.sent[at] = 0;
                    (at, to) = (to, further);
                }
                _ => return Some(to),
            }
        }
    }

    /// This step failed.
    fn try_anew(
        &mut self,
        performer: &mut impl Performer<F>,
        time: f64,
        mut why: String,
    ) -> Outcome {
        let step = &self.steps[self.at];
        let facts = || step.needs.iter().chain(&step.keeps).copied();
        if let Some(fact) = facts().find(|&fact| !performer.is_true(fact)) {
            let missing = performer.describe(fact);
            if missing != why {
                why = alloc::format!("{why}; {missing}");
            }
            let to = self.giver(self.at, fact);
            return self.set_back(time, why, to);
        }
        let failures = self.failures + 1;
        if failures < step.ways.len() * step.rounds {
            let (at, first) = (self.at, self.first[self.at]);
            let outcome = self.set_back(time, why, Some(at));
            (self.first[at], self.failures) = (first, failures);
            self.say_then();
            return outcome;
        }
        let from = self.at;
        let outcome = self.set_back(time, why, self.source(from));
        if outcome == Outcome::Busy {
            if let Some(to) = self.back_from(from) {
                self.at = to;
            }
            self.say_then();
        }
        outcome
    }

    /// Go on with that step, if there is one and it has not tried too often.
    fn set_back(&mut self, time: f64, why: String, to: Option<usize>) -> Outcome {
        let to = to.filter(|_| self.setbacks.len() < self.most);
        let step = &self.steps[self.at];
        self.failed = self.at;
        self.setbacks.push(Setback {
            time,
            step: step.name.clone(),
            way: step.ways[self.way()].clone(),
            why,
            then: None,
        });
        match to {
            Some(to) => {
                self.begin(to, true);
                self.say_then();
            }
            None => self.outcome = Outcome::GaveUp,
        }
        self.outcome
    }

    /// What it goes on with after the last setback.
    fn say_then(&mut self) {
        let way = self.steps[self.at].ways[self.way()].clone();
        if let (Some(last), Outcome::Busy) = (self.setbacks.last_mut(), self.outcome) {
            last.then = Some(way);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::VecDeque;
    #[cfg(not(feature = "std"))]
    use alloc::vec;

    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Fact {
        Seen,
        Held,
        There,
    }
    use Fact::*;

    /// Does each step in one go, but for what is written down.
    #[derive(Default)]
    struct Robot {
        facts: Vec<Fact>,
        /// Of which step, and how that goes instead.
        planned: VecDeque<(&'static str, Progress, Vec<Fact>)>,
        did: Vec<String>,
        stopped: usize,
    }

    impl Performer<Fact> for Robot {
        fn is_true(&mut self, fact: Fact) -> bool {
            self.facts.contains(&fact)
        }

        fn go_on(&mut self, attempt: &Attempt) -> Progress {
            if attempt.begins {
                self.did.push(attempt.way_name.to_string());
            }
            if self.planned.front().is_some_and(|p| p.0 == attempt.step) {
                let (_, progress, lost) = self.planned.pop_front().unwrap();
                self.facts.retain(|fact| !lost.contains(fact));
                return progress;
            }
            match attempt.step {
                "look" => self.facts.push(Seen),
                "take" => self.facts.push(Held),
                "carry" => self.facts.push(There),
                "put" => self.facts.retain(|&fact| fact != Held),
                _ => {}
            }
            Progress::Done
        }

        fn stop(&mut self, _: &Attempt) {
            self.stopped += 1;
        }

        fn describe(&self, fact: Fact) -> String {
            alloc::format!("not {fact:?}")
        }
    }

    fn steps() -> [Step<Fact>; 4] {
        [
            Step::new("look").gives(Seen),
            Step::new("take")
                .or("take from the side")
                .needs(Seen)
                .gives(Held),
            Step::new("carry").keeps(Held).gives(There).within(5.0),
            Step::new("put").needs(Held).needs(There),
        ]
    }

    fn run(planned: Vec<(&'static str, Progress, Vec<Fact>)>) -> (Robot, Routine<Fact>) {
        let mut robot = Robot {
            planned: planned.into(),
            ..Robot::default()
        };
        let mut routine = Routine::new(steps());
        for k in 0..1000 {
            if routine.go_on(&mut robot, k as f64) != Outcome::Busy {
                return (robot, routine);
            }
        }
        panic!("it does not end: {routine:?}");
    }

    fn failed() -> Progress {
        Progress::Failed("no way".to_string())
    }

    #[test]
    fn does_one_after_the_other() {
        let (robot, routine) = run(vec![]);
        assert_eq!(robot.did, ["look", "take", "carry", "put"]);
        assert_eq!(routine.outcome, Outcome::Done);
        assert!(routine.setbacks().is_empty() && routine.why().is_none());
        assert!(routine.now().is_none());
    }

    #[test]
    fn goes_back_to_what_gives_a_fact() {
        // It still knows where the box is, then not any more.
        let (robot, _) = run(vec![("carry", Progress::Busy, vec![Held])]);
        assert_eq!(robot.did, ["look", "take", "carry", "take", "carry", "put"]);
        assert_eq!(robot.stopped, 1);
        let (robot, routine) = run(vec![("carry", Progress::Busy, vec![Held, Seen])]);
        let all = ["look", "take", "carry", "look", "take", "carry", "put"];
        assert_eq!(robot.did, all);
        // One for both, as only one thing went wrong.
        let then: Vec<_> = routine.setbacks().iter().map(|s| s.then.clone()).collect();
        assert_eq!(then, [Some("look".to_string())]);
    }

    #[test]
    fn tries_other_ways_and_then_what_was_before() {
        let (robot, _) = run(vec![("take", failed(), vec![])]);
        let all = ["look", "take", "take from the side", "carry", "put"];
        assert_eq!(robot.did, all);
        // Done without giving anything is a failure too.
        let empty = ("take", Progress::Done, vec![]);
        let (robot, _) = run(vec![empty.clone(), empty]);
        let all = ["look", "take", "take from the side", "look", "take"];
        assert_eq!(robot.did[..5], all);
        assert_eq!(robot.did[5..], ["carry", "put"]);
    }

    #[test]
    fn goes_back_further_if_that_does_not_help() {
        // The part cannot be reached from where the robot stands.
        let steps = [
            Step::new("look").or("look from there").gives(Seen),
            Step::new("take")
                .or("take otherwise")
                .needs(Seen)
                .gives(Held),
            Step::new("lift").needs(Held),
        ];
        let mut routine = Routine::new(steps);
        let mut robot = Robot {
            planned: vec![("lift", failed(), vec![]); 3].into(),
            ..Robot::default()
        };
        while routine.go_on(&mut robot, 0.0) == Outcome::Busy {}
        let did = "look, take, lift, take otherwise, lift, look from there, take, lift, \
                   take otherwise, lift";
        assert_eq!(robot.did.join(", "), did);
        let then: Vec<_> = routine.setbacks().iter().map(|s| s.then.clone()).collect();
        let then: Vec<_> = then.iter().flatten().collect();
        assert_eq!(
            then,
            ["take otherwise", "look from there", "take otherwise"]
        );
    }

    #[test]
    fn does_not_wait_for_ever() {
        let busy = ("carry", Progress::Busy, vec![]);
        let (robot, routine) = run(vec![busy; 7]);
        assert_eq!(robot.stopped, 1);
        assert_eq!(routine.setbacks()[0].why, "not done after 5 s");
        // What it held may have been the reason, as there is no other way.
        assert_eq!(robot.did[2..4], ["carry", "take from the side"]);
    }

    #[test]
    fn begins_with_another_way_or_with_the_one_that_worked() {
        let step = Step::new;
        let mut routine = Routine::new([
            step("look").or("look there").gives(Seen),
            step("take").needs(Seen).gives(Held),
            step("carry").keeps(Held),
        ]);
        let empty = || Progress::Failed("empty".to_string());
        let mut robot = Robot::default();
        // Nothing is in the first place, and what is from the other one falls down.
        robot.planned.push_back(("take", empty(), vec![]));
        robot
            .planned
            .push_back(("carry", Progress::Busy, vec![Held, Seen]));
        while routine.go_on(&mut robot, 0.0) == Outcome::Busy {}
        let did = "look, take, look there, take, carry, look there, take, carry";
        assert_eq!(robot.did.join(", "), did);
        assert_eq!(routine.setbacks().len(), 2);
    }

    #[test]
    fn gives_up_and_says_why() {
        let (robot, routine) = run(vec![("take", failed(), vec![]); 100]);
        assert_eq!(routine.outcome, Outcome::GaveUp);
        assert_eq!(routine.setbacks().len(), 6);
        assert_eq!(robot.did.iter().filter(|d| d.contains("take")).count(), 6);
        let why = routine.why().unwrap();
        assert!(
            why.starts_with("take: no way, after 5 more tries:"),
            "{why}"
        );
        assert!(why.contains("take (take from the side): no way; went on with: look"));
        assert!(why.ends_with("gave up"));
        // Nothing gives what it needs.
        let mut routine = Routine::new([Step::new("put").needs(Held)]);
        assert_eq!(routine.go_on(&mut Robot::default(), 0.0), Outcome::GaveUp);
        assert_eq!(routine.why().unwrap(), "put: not Held");
    }

    #[test]
    fn leaves_out_what_is_so_already() {
        let mut robot = Robot {
            facts: vec![Seen, Held],
            ..Robot::default()
        };
        // The rest of them are done all the same.
        let [look, take, carry, put] = steps();
        let mut routine = Routine::new([look.unless_so(), take.unless_so(), carry, put]);
        robot.facts.push(There);
        while routine.go_on(&mut robot, 0.0) == Outcome::Busy {}
        assert_eq!(robot.did, ["carry", "put"]);
        assert_eq!(routine.go_on(&mut robot, 1.0), Outcome::Done);
        assert_eq!(routine.now(), None);
    }

    #[test]
    fn ends_whatever_goes_wrong() {
        // All kinds of things at all kinds of moments.
        let mut dice = 1_u32;
        let mut roll = |n: u32| {
            dice = dice.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (dice >> 16) % n
        };
        for _ in 0..2000 {
            let names = ["look", "take", "carry", "put"];
            let planned = (0..roll(12)).map(|_| {
                let progress = match roll(3) {
                    0 => Progress::Busy,
                    1 => Progress::Done,
                    _ => failed(),
                };
                let lost = [Seen, Held, There].into_iter().filter(|_| roll(2) == 0);
                let lost = lost.collect();
                (names[roll(4) as usize], progress, lost)
            });
            let planned = planned.collect();
            let (robot, routine) = run(planned);
            assert!(routine.setbacks().len() <= 6);
            if routine.outcome == Outcome::Done {
                assert_eq!(robot.did.last().unwrap(), "put");
            }
        }
    }
}
