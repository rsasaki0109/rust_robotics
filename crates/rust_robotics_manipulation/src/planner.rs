//! Joint-space motion planning: RRT-Connect (Kuffner & LaValle, 2000) with
//! shortcut smoothing, MoveIt's default OMPL pipeline. Pose goals are
//! turned into joint goals with IK, keeping only collision-free solutions.

use std::time::Duration;
use web_time::Instant;

use nalgebra::Isometry3;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::{PlanningScene, MOTION_MARGIN};
use crate::explain::state_problems;
use crate::ik::{solve_ik_filtered, IkConfig};
use crate::robot_model::KinematicChain;

/// Parameters of [`RrtConnect`].
#[derive(Debug, Clone, PartialEq)]
pub struct RrtConnectConfig {
    /// Longest tree edge, max-norm over joints \[rad\].
    pub range: f64,
    /// Samples before giving up.
    pub max_iterations: usize,
    /// Random shortcut attempts on the solution, at most: they end when they
    /// no longer make it notably shorter.
    pub shortcut_iterations: usize,
    /// Time for one plan. When it is over, a search fails and a path already
    /// found is no longer made shorter; a motion check under way is finished
    /// first, which can take some tens of milliseconds. The result then depends on how fast
    /// the computer is; without a limit it is always the same.
    pub max_time: Option<Duration>,
    pub seed: u64,
}

impl Default for RrtConnectConfig {
    fn default() -> Self {
        Self {
            range: 0.5,
            max_iterations: 20_000,
            shortcut_iterations: 300,
            max_time: None,
            seed: 0,
        }
    }
}

/// Counters from one plan.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlanStats {
    pub iterations: usize,
    pub tree_nodes: usize,
    pub raw_waypoints: usize,
    pub raw_length: f64,
    pub smoothed_length: f64,
}

/// States of a tree that are compared at once.
const BLOCK: usize = 16;

pub(crate) struct Tree {
    nodes: Vec<Vec<f64>>,
    parents: Vec<usize>,
    /// The nodes again for the search of the nearest: for each block of them
    /// the values of the first joint, then those of the second and so on.
    blocks: Vec<[f64; BLOCK]>,
}

impl Tree {
    pub(crate) fn new(root: Vec<f64>) -> Self {
        Self::with_roots(vec![root])
    }

    pub(crate) fn with_roots(roots: Vec<Vec<f64>>) -> Self {
        let mut tree = Self {
            nodes: Vec::new(),
            parents: Vec::new(),
            blocks: Vec::new(),
        };
        for root in roots {
            tree.push(root, usize::MAX);
        }
        tree
    }

    pub(crate) fn len(&self) -> usize {
        self.nodes.len()
    }

    pub(crate) fn node(&self, i: usize) -> &[f64] {
        &self.nodes[i]
    }

    pub(crate) fn nearest(&self, q: &[f64]) -> usize {
        let mut best = 0;
        let mut best_d = f64::INFINITY;
        for (k, block) in self.blocks.chunks_exact(q.len().max(1)).enumerate() {
            let mut away = [0.0; BLOCK];
            for (values, v) in block.iter().zip(q) {
                for (d, value) in away.iter_mut().zip(values) {
                    *d += (value - v) * (value - v);
                }
            }
            // Places not taken yet are infinitely far.
            if away.iter().fold(f64::INFINITY, |a, &d| a.min(d)) < best_d {
                for (i, &d) in away.iter().enumerate() {
                    if d < best_d {
                        best_d = d;
                        best = k * BLOCK + i;
                    }
                }
            }
        }
        best
    }

    pub(crate) fn push(&mut self, q: Vec<f64>, parent: usize) -> usize {
        let place = self.nodes.len() % BLOCK;
        if place == 0 {
            let grown = self.blocks.len() + q.len();
            self.blocks.resize(grown, [f64::INFINITY; BLOCK]);
        }
        let last = self.blocks.len() - q.len();
        for (values, v) in self.blocks[last..].iter_mut().zip(&q) {
            values[place] = *v;
        }
        self.nodes.push(q);
        self.parents.push(parent);
        self.nodes.len() - 1
    }

    pub(crate) fn path_to_root(&self, mut i: usize) -> Vec<Vec<f64>> {
        let mut path = vec![self.nodes[i].clone()];
        while self.parents[i] != usize::MAX {
            i = self.parents[i];
            path.push(self.nodes[i].clone());
        }
        path
    }
}

enum Extend {
    Reached(usize),
    Advanced(usize),
    Trapped,
}

pub(crate) fn lerp(a: &[f64], b: &[f64], t: f64) -> Vec<f64> {
    a.iter().zip(b).map(|(x, y)| x + t * (y - x)).collect()
}

pub(crate) fn max_norm(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

/// Joint-space path length (Euclidean).
pub fn path_length(path: &[Vec<f64>]) -> f64 {
    path.windows(2)
        .map(|w| {
            w[0].iter()
                .zip(&w[1])
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                .sqrt()
        })
        .sum()
}

/// The same tool pose with each joint that can turn by more than a full turn
/// at the one of its equal positions nearest to `start`.
fn nearest_turns(chain: &KinematicChain, start: &[f64], mut q: Vec<f64>) -> Vec<f64> {
    use std::f64::consts::TAU;
    for ((v, from), joint) in q.iter_mut().zip(start).zip(chain.joints()) {
        if !joint.prismatic {
            let turned = *v + ((from - *v) / TAU).round() * TAU;
            if joint.lower <= turned && turned <= joint.upper {
                *v = turned;
            }
        }
    }
    q
}

/// Joint goals for a tool pose from the IK seeds numbered `candidates`,
/// nearest to `start` first.
pub(crate) fn ik_goals(
    chain: &KinematicChain,
    start: &[f64],
    target: &Isometry3<f64>,
    ik: &IkConfig,
    candidates: std::ops::Range<usize>,
    valid: impl Fn(&[f64]) -> bool,
) -> Vec<Vec<f64>> {
    let mut goals: Vec<Vec<f64>> = candidates
        .filter_map(|k| {
            let config = IkConfig {
                seed: ik.seed.wrapping_add(k as u64 * 7919),
                ..ik.clone()
            };
            let seed = if k == 0 {
                start.to_vec()
            } else {
                vec![0.0; chain.dof()]
            };
            let solution = solve_ik_filtered(chain, target, &seed, &config, &valid);
            solution.ok().map(|s| nearest_turns(chain, start, s.q))
        })
        .collect();
    let away = |q: &[f64]| path_length(&[start.to_vec(), q.to_vec()]);
    goals.sort_by(|a, b| away(a).total_cmp(&away(b)));
    goals.dedup_by(|a, b| max_norm(a, b) < 1e-3);
    goals
}

/// IK seeds tried on top if there is no straight way to a tool pose: some of
/// the solutions may be cut off from the start.
const MORE_CANDIDATES: usize = 12;

/// Clearance that shortcuts of a path have to keep on top of the padding, if
/// its ends do \[m\]. Otherwise they are drawn to the obstacles until they all
/// but touch, and checking such motions takes longest.
const SHORTCUT_MARGIN: f64 = 1e-3;

pub(crate) fn shortcut_margin(scene: &PlanningScene, path: &[Vec<f64>]) -> f64 {
    let clear = |q: &Vec<f64>| scene.is_motion_clear(q, q, SHORTCUT_MARGIN);
    match path.first().is_some_and(clear) && path.last().is_some_and(clear) {
        true => SHORTCUT_MARGIN,
        false => MOTION_MARGIN,
    }
}

/// The end of the time that a plan may take, if there is one.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Deadline(Option<Instant>);

impl Deadline {
    pub(crate) fn after(time: Option<Duration>) -> Self {
        Self(time.and_then(|time| Instant::now().checked_add(time)))
    }

    pub(crate) fn is_over(&self) -> bool {
        self.0.is_some_and(|end| Instant::now() >= end)
    }
}

/// Watches whether shortcuts still make a path shorter.
pub(crate) struct Gain {
    tries: usize,
    length: f64,
}

impl Gain {
    /// Shortcuts end if this many tries in a row ...
    const TRIES: usize = 50;
    /// ... take off less than this share of the length.
    const LEAST: f64 = 0.01;

    pub(crate) fn new(path: &[Vec<f64>]) -> Self {
        Self {
            tries: 0,
            length: path_length(path),
        }
    }

    /// To be called once per try. Whether it is worth going on.
    pub(crate) fn goes_on(&mut self, path: &[Vec<f64>]) -> bool {
        if self.tries == Self::TRIES {
            let length = path_length(path);
            if length > (1.0 - Self::LEAST) * self.length {
                return false;
            }
            *self = Self { tries: 0, length };
        }
        self.tries += 1;
        true
    }
}

/// RRT-Connect planner bound to a planning scene.
pub struct RrtConnect<'a> {
    scene: &'a PlanningScene,
    config: RrtConnectConfig,
}

impl<'a> RrtConnect<'a> {
    pub fn new(scene: &'a PlanningScene, config: RrtConnectConfig) -> RoboticsResult<Self> {
        if !(config.range > 0.0 && config.max_iterations > 0) {
            return Err(RoboticsError::InvalidParameter(
                "range and max_iterations must be positive".to_string(),
            ));
        }
        Ok(Self { scene, config })
    }

    fn extend(&self, tree: &mut Tree, target: &[f64]) -> Extend {
        let near = tree.nearest(target);
        let from = &tree.nodes[near];
        let d = max_norm(from, target);
        let (q, reached) = if d <= self.config.range {
            (target.to_vec(), true)
        } else {
            let t = self.config.range / d;
            (lerp(from, target, t), false)
        };
        if !self.scene.is_motion_valid(from, &q) {
            return Extend::Trapped;
        }
        let i = tree.push(q, near);
        if reached {
            Extend::Reached(i)
        } else {
            Extend::Advanced(i)
        }
    }

    fn connect(&self, tree: &mut Tree, target: &[f64]) -> Extend {
        loop {
            match self.extend(tree, target) {
                Extend::Advanced(_) => continue,
                other => return other,
            }
        }
    }

    /// Plan from `start` to `goal`; returns smoothed waypoints including
    /// both ends.
    pub fn plan(&self, start: &[f64], goal: &[f64]) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let deadline = Deadline::after(self.config.max_time);
        self.check_start(start)?;
        if goal.len() != start.len() {
            return Err(RoboticsError::InvalidParameter(format!(
                "start and goal need {} values",
                start.len()
            )));
        }
        if !self.scene.is_state_valid(goal) {
            return Err(self.invalid("goal", goal));
        }
        self.plan_to_any(start, vec![goal.to_vec()], Vec::new, deadline)
    }

    /// Plan to one of several valid states.
    pub(crate) fn plan_to_states(
        &self,
        start: &[f64],
        goals: Vec<Vec<f64>>,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let deadline = Deadline::after(self.config.max_time);
        self.check_start(start)?;
        self.plan_to_any(start, goals, Vec::new, deadline)
    }

    fn invalid(&self, which: &str, q: &[f64]) -> RoboticsError {
        let why = state_problems(self.scene, q);
        RoboticsError::PlanningError(format!("{which} state is invalid: {why}"))
    }

    /// Plan to one of several valid goals, the first that a straight motion
    /// leads to if there is one. If not, `more` of them are asked for.
    fn plan_to_any(
        &self,
        start: &[f64],
        mut goals: Vec<Vec<f64>>,
        more: impl FnOnce() -> Vec<Vec<f64>>,
        deadline: Deadline,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let mut stats = PlanStats::default();
        let direct = |goal: &&Vec<f64>| self.scene.is_motion_valid(start, goal);
        let raw = match goals.iter().find(direct) {
            Some(goal) => vec![start.to_vec(), goal.clone()],
            None => {
                for goal in more() {
                    if goals.iter().all(|known| max_norm(known, &goal) > 1e-3) {
                        goals.push(goal);
                    }
                }
                self.grow(start, goals, &mut stats, deadline)?
            }
        };
        stats.raw_waypoints = raw.len();
        stats.raw_length = path_length(&raw);
        let smoothed = self.shortcut_until(raw, deadline);
        stats.smoothed_length = path_length(&smoothed);
        Ok((smoothed, stats))
    }

    fn grow(
        &self,
        start: &[f64],
        goals: Vec<Vec<f64>>,
        stats: &mut PlanStats,
        deadline: Deadline,
    ) -> RoboticsResult<Vec<Vec<f64>>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed);
        let mut a = Tree::new(start.to_vec());
        let mut b = Tree::with_roots(goals);
        let mut a_is_start = true;
        for iteration in 0..self.config.max_iterations {
            if deadline.is_over() {
                break;
            }
            stats.iterations = iteration + 1;
            let sample = self.scene.chain().random_state(&mut rng);
            let new = match self.extend(&mut a, &sample) {
                Extend::Trapped => None,
                Extend::Advanced(i) | Extend::Reached(i) => Some(i),
            };
            if let Some(new) = new {
                let q_new = a.nodes[new].clone();
                if let Extend::Reached(other) = self.connect(&mut b, &q_new) {
                    stats.tree_nodes = a.nodes.len() + b.nodes.len();
                    let mut from_a = a.path_to_root(new);
                    from_a.reverse();
                    let from_b = b.path_to_root(other);
                    // q_new appears at the end of from_a and the start of from_b.
                    from_a.extend(from_b.into_iter().skip(1));
                    if !a_is_start {
                        from_a.reverse();
                    }
                    return Ok(from_a);
                }
            }
            std::mem::swap(&mut a, &mut b);
            a_is_start = !a_is_start;
        }
        stats.tree_nodes = a.nodes.len() + b.nodes.len();
        Err(RoboticsError::PlanningError(format!(
            "RRT-Connect found no path in {} iterations",
            stats.iterations
        )))
    }

    /// Random shortcutting: replace the stretch between two random points
    /// on the path (not only at waypoints) with a straight segment when it
    /// is valid, then drop waypoints that a direct segment can skip.
    pub fn shortcut(&self, path: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
        self.shortcut_until(path, Deadline::after(self.config.max_time))
    }

    fn shortcut_until(&self, mut path: Vec<Vec<f64>>, deadline: Deadline) -> Vec<Vec<f64>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed ^ 0x5eed);
        let margin = shortcut_margin(self.scene, &path);
        let mut gain = Gain::new(&path);
        for _ in 0..self.config.shortcut_iterations {
            if path.len() < 3 || deadline.is_over() || !gain.goes_on(&path) {
                break;
            }
            let n = path.len() - 1;
            let i = rng.random_range(0..n);
            let j = rng.random_range(0..n);
            let (i, j) = (i.min(j), i.max(j));
            if j <= i {
                continue;
            }
            let ti: f64 = rng.random_range(0.0..1.0);
            let tj: f64 = rng.random_range(0.0..1.0);
            let a = lerp(&path[i], &path[i + 1], ti);
            let b = lerp(&path[j], &path[j + 1], tj);
            let old: f64 = path_length(
                &[a.clone()]
                    .into_iter()
                    .chain(path[i + 1..=j].iter().cloned())
                    .chain([b.clone()])
                    .collect::<Vec<_>>(),
            );
            let new = path_length(&[a.clone(), b.clone()]);
            if new + 1e-9 >= old {
                continue;
            }
            if self.scene.is_motion_clear(&a, &b, margin) {
                let mut next = path[..=i].to_vec();
                next.push(a);
                next.push(b);
                next.extend(path[j + 1..].iter().cloned());
                path = next;
            }
        }
        // Drop redundant waypoints.
        let mut k = 0;
        while k + 2 < path.len() && !deadline.is_over() {
            if self.scene.is_motion_clear(&path[k], &path[k + 2], margin) {
                path.remove(k + 1);
            } else {
                k += 1;
            }
        }
        path
    }

    /// Plan to a tool pose: solve IK for collision-free goal configurations
    /// from several seeds, then plan to whichever of them is reached first,
    /// trying those near `start` first.
    pub fn plan_to_pose(
        &self,
        start: &[f64],
        target: &Isometry3<f64>,
        ik: &IkConfig,
        goal_candidates: usize,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let deadline = Deadline::after(self.config.max_time);
        let chain = self.scene.chain();
        self.check_start(start)?;
        let some = goal_candidates.max(1);
        let goals = |candidates| {
            let valid = |q: &[f64]| self.scene.is_state_valid(q);
            ik_goals(chain, start, target, ik, candidates, valid)
        };
        let first = goals(0..some);
        if first.is_empty() {
            return Err(RoboticsError::PlanningError(
                "no collision-free IK solution for the target; `explain` says why".to_string(),
            ));
        }
        let more = || goals(some..some + MORE_CANDIDATES);
        self.plan_to_any(start, first, more, deadline)
    }

    fn check_start(&self, start: &[f64]) -> RoboticsResult<()> {
        let dof = self.scene.chain().dof();
        if start.len() != dof {
            return Err(RoboticsError::InvalidParameter(format!(
                "start and goal need {dof} values"
            )));
        }
        if !self.scene.is_state_valid(start) {
            return Err(self.invalid("start", start));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_nearest_node() {
        let mut rng = StdRng::seed_from_u64(3);
        let mut draw = || (0..5).map(|_| rng.random_range(-1.0..1.0)).collect();
        let mut tree = Tree::new(draw());
        for k in 1..100 {
            let q: Vec<f64> = draw();
            let away = |i: &usize| path_length(&[tree.node(*i).to_vec(), q.clone()]);
            let nearest = (0..k).min_by(|a, b| away(a).total_cmp(&away(b)));
            assert_eq!(tree.nearest(&q), nearest.unwrap());
            assert_eq!(tree.push(q, 0), k);
        }
    }

    #[test]
    fn keeps_to_the_time_it_is_given() {
        let scene = scene_with_wall();
        let start = [-0.8, 0.6, 1.2, 0.0, 0.6, 0.0];
        let goal = [0.8, 0.6, 1.2, 0.0, 0.6, 0.0];
        let plan = |time: Duration| {
            let config = RrtConnectConfig {
                max_time: Some(time),
                ..RrtConnectConfig::default()
            };
            RrtConnect::new(&scene, config).unwrap().plan(&start, &goal)
        };
        let error = plan(Duration::ZERO).unwrap_err().to_string();
        assert!(error.contains("in 0 iterations"), "{error}");
        let (path, _) = plan(Duration::from_secs(1000)).unwrap();
        let free = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        assert_eq!(path, free.plan(&start, &goal).unwrap().0);
        // A path that is there already is returned as it is.
        let config = RrtConnectConfig {
            max_time: Some(Duration::ZERO),
            ..RrtConnectConfig::default()
        };
        let late = RrtConnect::new(&scene, config).unwrap();
        let detour = vec![start.to_vec(), vec![0.0; 6], start.to_vec()];
        assert_eq!(late.shortcut(detour.clone()), detour);
        assert!(free.shortcut(detour.clone()).len() < 3);
    }

    #[test]
    fn shortcuts_go_on_while_they_help() {
        let path = |length: f64| vec![vec![0.0], vec![length]];
        let mut gain = Gain::new(&path(1.0));
        let tries = |gain: &mut Gain, length: f64| {
            let path = path(length);
            (0..1000).take_while(|_| gain.goes_on(&path)).count()
        };
        // Half as long after the first tries, then no more.
        assert!((0..50).all(|_| gain.goes_on(&path(1.0))));
        assert_eq!(tries(&mut gain, 0.5), 50);
    }

    use crate::collision::{Shape, WorldObject};
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;
    use nalgebra::Vector3;

    fn scene_with_wall() -> PlanningScene {
        let chain = RobotModel::from_urdf_str(ARM6_URDF)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        let mut scene = PlanningScene::new(chain);
        // A wall in front of the robot between the two goals.
        scene.add_object(WorldObject::new(
            "wall",
            Shape::Box {
                half_extents: Vector3::new(0.3, 0.02, 0.35),
            },
            Isometry3::translation(0.45, 0.0, 0.35),
        ));
        scene.add_object(WorldObject::new(
            "floor",
            Shape::Box {
                half_extents: Vector3::new(2.0, 2.0, 0.01),
            },
            Isometry3::translation(0.0, 0.0, -0.02),
        ));
        // The base is bolted to the floor.
        scene.allow_object_collision("base_link", "floor").unwrap();
        scene
    }

    #[test]
    fn plans_around_a_wall() {
        let scene = scene_with_wall();
        let start = [-0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        let goal = [0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        assert!(scene.is_state_valid(&start), "{:?}", scene.contacts(&start));
        assert!(scene.is_state_valid(&goal));
        assert!(!scene.is_motion_valid(&start, &goal));
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let (path, stats) = planner.plan(&start, &goal).unwrap();
        assert_eq!(path.first().unwrap().as_slice(), &start);
        assert_eq!(path.last().unwrap().as_slice(), &goal);
        for w in path.windows(2) {
            assert!(scene.is_motion_valid(&w[0], &w[1]));
        }
        assert!(stats.smoothed_length <= stats.raw_length + 1e-9);
    }

    #[test]
    fn deterministic_for_a_seed() {
        let scene = scene_with_wall();
        let start = [-0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        let goal = [0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let (a, _) = planner.plan(&start, &goal).unwrap();
        let (b, _) = planner.plan(&start, &goal).unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn rejects_invalid_goal() {
        let scene = scene_with_wall();
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let start = [-0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        assert!(planner
            .plan(&start, &[0.0, 0.0, 2.6, 0.0, 2.1, 0.0])
            .is_err());
    }

    #[test]
    fn plans_to_a_pose() {
        let scene = scene_with_wall();
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let start = [-0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        let target_q = [0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
        let target = scene.chain().forward_kinematics(&target_q);
        let (path, _) = planner
            .plan_to_pose(&start, &target, &IkConfig::default(), 4)
            .unwrap();
        let reached = scene.chain().forward_kinematics(path.last().unwrap());
        assert!((reached.translation.vector - target.translation.vector).norm() < 1e-4);
    }
}
