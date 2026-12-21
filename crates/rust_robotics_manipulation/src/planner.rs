//! Joint-space motion planning: RRT-Connect (Kuffner & LaValle, 2000) with
//! shortcut smoothing, MoveIt's default OMPL pipeline. Pose goals are
//! turned into joint goals with IK, keeping only collision-free solutions.

use nalgebra::Isometry3;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::PlanningScene;
use crate::ik::{solve_ik_filtered, IkConfig};

/// Parameters of [`RrtConnect`].
#[derive(Debug, Clone, PartialEq)]
pub struct RrtConnectConfig {
    /// Longest tree edge, max-norm over joints \[rad\].
    pub range: f64,
    /// Edges are collision checked at states at most this far apart \[rad\].
    pub resolution: f64,
    /// Samples before giving up.
    pub max_iterations: usize,
    /// Random shortcut attempts on the solution.
    pub shortcut_iterations: usize,
    pub seed: u64,
}

impl Default for RrtConnectConfig {
    fn default() -> Self {
        Self {
            range: 0.5,
            resolution: 0.02,
            max_iterations: 20_000,
            shortcut_iterations: 300,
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

struct Tree {
    nodes: Vec<Vec<f64>>,
    parents: Vec<usize>,
}

impl Tree {
    fn new(root: Vec<f64>) -> Self {
        Self {
            nodes: vec![root],
            parents: vec![usize::MAX],
        }
    }

    fn nearest(&self, q: &[f64]) -> usize {
        let mut best = 0;
        let mut best_d = f64::INFINITY;
        for (i, n) in self.nodes.iter().enumerate() {
            let d: f64 = n.iter().zip(q).map(|(a, b)| (a - b) * (a - b)).sum();
            if d < best_d {
                best_d = d;
                best = i;
            }
        }
        best
    }

    fn push(&mut self, q: Vec<f64>, parent: usize) -> usize {
        self.nodes.push(q);
        self.parents.push(parent);
        self.nodes.len() - 1
    }

    fn path_to_root(&self, mut i: usize) -> Vec<Vec<f64>> {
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

fn max_norm(a: &[f64], b: &[f64]) -> f64 {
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

/// RRT-Connect planner bound to a planning scene.
pub struct RrtConnect<'a> {
    scene: &'a PlanningScene,
    config: RrtConnectConfig,
}

impl<'a> RrtConnect<'a> {
    pub fn new(scene: &'a PlanningScene, config: RrtConnectConfig) -> RoboticsResult<Self> {
        if !(config.range > 0.0 && config.resolution > 0.0 && config.max_iterations > 0) {
            return Err(RoboticsError::InvalidParameter(
                "range, resolution and max_iterations must be positive".to_string(),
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
            (
                from.iter()
                    .zip(target)
                    .map(|(a, b)| a + t * (b - a))
                    .collect(),
                false,
            )
        };
        if !self.scene.is_motion_valid(from, &q, self.config.resolution) {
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
        let dof = self.scene.chain().dof();
        if start.len() != dof || goal.len() != dof {
            return Err(RoboticsError::InvalidParameter(format!(
                "start and goal need {dof} values"
            )));
        }
        if !self.scene.is_state_valid(start) {
            return Err(RoboticsError::PlanningError(
                "start state is invalid".to_string(),
            ));
        }
        if !self.scene.is_state_valid(goal) {
            return Err(RoboticsError::PlanningError(
                "goal state is invalid".to_string(),
            ));
        }
        let mut stats = PlanStats::default();
        let raw = if self
            .scene
            .is_motion_valid(start, goal, self.config.resolution)
        {
            vec![start.to_vec(), goal.to_vec()]
        } else {
            self.grow(start, goal, &mut stats)?
        };
        stats.raw_waypoints = raw.len();
        stats.raw_length = path_length(&raw);
        let smoothed = self.shortcut(raw);
        stats.smoothed_length = path_length(&smoothed);
        Ok((smoothed, stats))
    }

    fn grow(
        &self,
        start: &[f64],
        goal: &[f64],
        stats: &mut PlanStats,
    ) -> RoboticsResult<Vec<Vec<f64>>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed);
        let joints = self.scene.chain().joints();
        let mut a = Tree::new(start.to_vec());
        let mut b = Tree::new(goal.to_vec());
        let mut a_is_start = true;
        for iteration in 0..self.config.max_iterations {
            stats.iterations = iteration + 1;
            let sample: Vec<f64> = joints
                .iter()
                .map(|j| {
                    if j.lower < j.upper {
                        rng.random_range(j.lower..=j.upper)
                    } else {
                        j.lower
                    }
                })
                .collect();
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
            self.config.max_iterations
        )))
    }

    /// Random shortcutting: replace the stretch between two random points
    /// on the path (not only at waypoints) with a straight segment when it
    /// is valid, then drop waypoints that a direct segment can skip.
    pub fn shortcut(&self, mut path: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed ^ 0x5eed);
        let lerp = |a: &[f64], b: &[f64], t: f64| -> Vec<f64> {
            a.iter().zip(b).map(|(x, y)| x + t * (y - x)).collect()
        };
        for _ in 0..self.config.shortcut_iterations {
            if path.len() < 3 {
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
            if self.scene.is_motion_valid(&a, &b, self.config.resolution) {
                let mut next = path[..=i].to_vec();
                next.push(a);
                next.push(b);
                next.extend(path[j + 1..].iter().cloned());
                path = next;
            }
        }
        // Drop redundant waypoints.
        let mut k = 0;
        while k + 2 < path.len() {
            if self
                .scene
                .is_motion_valid(&path[k], &path[k + 2], self.config.resolution)
            {
                path.remove(k + 1);
            } else {
                k += 1;
            }
        }
        path
    }

    /// Plan to a tool pose: solve IK for collision-free goal configurations
    /// (several IK seeds, nearest solution to `start` kept), then plan.
    pub fn plan_to_pose(
        &self,
        start: &[f64],
        target: &Isometry3<f64>,
        ik: &IkConfig,
        goal_candidates: usize,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let chain = self.scene.chain();
        let mut best: Option<Vec<f64>> = None;
        for k in 0..goal_candidates.max(1) {
            let config = IkConfig {
                seed: ik.seed.wrapping_add(k as u64 * 7919),
                ..ik.clone()
            };
            let seed = if k == 0 {
                start.to_vec()
            } else {
                vec![0.0; chain.dof()]
            };
            if let Ok(solution) = solve_ik_filtered(chain, target, &seed, &config, |q| {
                self.scene.is_state_valid(q)
            }) {
                let closer = best.as_ref().map_or(true, |b| {
                    path_length(&[start.to_vec(), solution.q.clone()])
                        < path_length(&[start.to_vec(), b.clone()])
                });
                if closer {
                    best = Some(solution.q);
                }
            }
        }
        let goal = best.ok_or_else(|| {
            RoboticsError::PlanningError("no collision-free IK solution for the target".to_string())
        })?;
        self.plan(start, &goal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
        assert!(!scene.is_motion_valid(&start, &goal, 0.02));
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let (path, stats) = planner.plan(&start, &goal).unwrap();
        assert_eq!(path.first().unwrap().as_slice(), &start);
        assert_eq!(path.last().unwrap().as_slice(), &goal);
        for w in path.windows(2) {
            assert!(scene.is_motion_valid(&w[0], &w[1], 0.01));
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
