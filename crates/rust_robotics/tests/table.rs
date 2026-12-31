//! An arm that helps itself when a part is moved or slips out of its hand.
#![cfg(feature = "manipulation")]

#[path = "../examples/support/table.rs"]
#[allow(dead_code)]
mod table;

use table::{on_table, Arm, Trouble};

struct Dice(u64);

impl Dice {
    fn between(&mut self, a: f64, b: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        a + (b - a) * (self.0 >> 12) as f64 / (1_u64 << 52) as f64
    }

    fn place(&mut self) -> [f64; 3] {
        let (x, y) = (self.between(0.42, 0.65), self.between(-0.35, 0.1));
        [x, y, self.between(-3.0, 3.0)]
    }
}

/// Up to four troubles at any time. Whether it brought the part, and how often it had to try
/// something once more.
fn brings(seed: u64) -> (bool, usize) {
    let mut dice = Dice(seed * 7919 + 1);
    let [x, y, yaw] = dice.place();
    let mut arm = Arm::new(on_table(x, y, yaw), on_table(0.55, 0.35, 0.0), seed).unwrap();
    for _ in 0..(seed % 5) {
        let trouble = match dice.between(0.0, 1.0) > 0.5 {
            true => Trouble::Moves(dice.place()),
            false => Trouble::Slips,
        };
        arm.troubles.push((dice.between(0.0, 12.0), trouble));
    }
    let troubles = arm.troubles.clone();
    let routine = arm.run(|_, _| ()).unwrap();
    let off = arm.part.unwrap().translation.vector - arm.goal.translation.vector;
    let there = off.norm() < 0.02 && arm.is_open();
    match routine.why() {
        // It never says that it is done if it is not.
        None => assert!(there, "{seed}: {off}"),
        Some(why) => println!("{seed} {troubles:?}: {why}"),
    }
    (routine.why().is_none(), routine.setbacks().len())
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn brings_the_part_whatever_happens() {
    let count = std::env::var("COUNT").map_or(40, |n| n.parse().unwrap());
    let all: Vec<_> = std::thread::scope(|s| {
        let threads: Vec<_> = (0..4)
            .map(|k| s.spawn(move || (k..count).step_by(4).map(brings).collect::<Vec<_>>()))
            .collect();
        threads
            .into_iter()
            .flat_map(|t| t.join().unwrap())
            .collect()
    });
    let (done, setbacks) = (all.iter().filter(|a| a.0).count(), all.iter().map(|a| a.1));
    println!("{done} of {count}, {} setbacks", setbacks.sum::<usize>());
    assert!(done * 100 >= all.len() * 95, "{done} of {count}");
}

#[test]
fn says_what_it_tried_if_the_part_is_gone() {
    let mut arm = Arm::new(on_table(0.5, -0.3, 0.4), on_table(0.55, 0.3, 0.0), 2).unwrap();
    arm.troubles = vec![(2.0, Trouble::Vanishes)];
    let why = arm.run(|_, _| ()).unwrap().why().unwrap();
    assert!(
        why.starts_with("look for the part: no part to be seen there"),
        "{why}"
    );
}
