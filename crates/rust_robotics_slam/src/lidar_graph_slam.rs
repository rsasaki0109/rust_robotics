//! 2D LiDAR graph SLAM: scan-to-map odometry plus loop closure.
//!
//! [`ScanToMapMatcher`] keeps local drift small but cannot remove it: once the
//! robot leaves the submap radius, errors are frozen into the trajectory. This
//! module adds the global layer on top of it:
//!
//! 1. **Pose-graph nodes** are created every `node_translation` / `node_yaw`
//!    of front-end motion and keep their body-frame scan. Consecutive nodes are
//!    linked by odometry edges measured by the front end.
//! 2. **Loop detection**: each new node searches older nodes (at least
//!    `loop_min_node_gap` back) within `loop_search_radius` of its current
//!    estimate, and registers its scan against the candidate's neighborhood
//!    map with coarse-to-fine point-to-line ICP.
//! 3. **Verification**: a closure is accepted only if the inlier ratio, mean
//!    residual, and correction size pass the gates; it then becomes a loop
//!    edge and the whole graph is re-optimized with
//!    [`optimize_pose_graph`](crate::pose_graph_optimization::optimize_pose_graph).
//! 4. **Wide search**: drift grows with the distance travelled, and after a
//!    long round trip the right node can be far outside `loop_search_radius`.
//!    New nodes are then also compared, by exhaustive correlative matching,
//!    with every old node that `loop_drift_rate` allows. One such match
//!    proves little in a building full of similar corridors, so they are
//!    held back until several from successive nodes agree with each other.
//!
//! The front end keeps running in its own (drifting) frame; only its relative
//! motion between nodes is used, so optimized node poses never disturb the
//! local matcher.

use std::collections::HashMap;

use nalgebra::{Matrix2, Matrix3, Vector2, Vector3};
use rust_robotics_core::Pose2D;

use crate::pose_graph_optimization::{
    optimize_pose_graph_warm, Edge2D, Pose2DNode, PoseGraphConfig,
};

/// Levenberg-Marquardt damping a fresh optimization starts from.
const INITIAL_DAMPING: f64 = 1.0e-3;
/// A nearby loop may correct this much, however short the way \[m\].
const DRIFT_MARGIN: f64 = 0.3;
use crate::scan_to_map::{
    compose_pose, register_seen, relative_pose, scan_points_with_normals, transform_scan_to_world,
    translational_observability, ScanRegistration, ScanToMapConfig, ScanToMapMatcher,
    ScanToMapUpdate,
};
use crate::wide_loop::CoarseMap;

/// Every this many old nodes one is a target of the wide search.
const WIDE_STRIDE: usize = 2;
/// Nodes before and after the target that make up its map, and nodes before
/// the new one that are matched along with it.
const WIDE_NEIGHBORS: usize = 3;
/// Wide search around each target \[m\]; targets are about 2 m apart.
const WIDE_REACH: f64 = 3.0;
/// Points farther than this from the robot are left out \[m\].
const WIDE_RANGE: f64 = 12.0;
/// Coarse matches per new node that are refined, best first.
const WIDE_REFINED: usize = 3;
/// Agreeing matches must come from nodes at most this far apart \[m\].
const WIDE_MEMORY: f64 = 15.0;

/// Tuning parameters for [`LidarGraphSlam`].
#[derive(Debug, Clone, Copy)]
pub struct LidarGraphSlamConfig {
    /// Local scan-to-map front end.
    pub front_end: ScanToMapConfig,
    /// Front-end translation between pose-graph nodes \[m\].
    pub node_translation: f64,
    /// Front-end rotation between pose-graph nodes \[rad\].
    pub node_yaw: f64,
    /// Older nodes within this distance of the new node are loop candidates \[m\].
    pub loop_search_radius: f64,
    /// Candidates must be at least this many nodes older than the new node
    /// (at least 1).
    pub loop_min_node_gap: usize,
    /// At most this many nearest candidates are verified per new node.
    pub loop_max_candidates: usize,
    /// The candidate's map uses nodes `candidate ± loop_map_neighbors`.
    pub loop_map_neighbors: usize,
    /// Correspondence radii for the coarse-to-fine loop registration \[m\].
    pub loop_correspondence_schedule: [f64; 3],
    /// Minimum fraction of scan points matched at the finest radius.
    pub loop_min_inlier_ratio: f64,
    /// Maximum mean point-to-line residual at the finest radius \[m\].
    pub loop_max_mean_residual: f64,
    /// Maximum loop correction translation relative to the estimate \[m\].
    pub loop_max_correction_translation: f64,
    /// Maximum loop correction rotation relative to the estimate \[rad\].
    pub loop_max_correction_yaw: f64,
    /// Reject loop matches that are not unique (perceptual aliasing): the
    /// accepted solution is re-registered from seeds shifted by
    /// ±`loop_ambiguity_shifts` along x and y, and any distinct alternative
    /// that scores nearly as well makes the match ambiguous.
    pub loop_ambiguity_check: bool,
    /// Seed shifts \[m\] used by the ambiguity check.
    pub loop_ambiguity_shifts: [f64; 3],
    /// An alternative is "nearly as good" when its inlier ratio is at least
    /// this fraction of the best match's.
    pub loop_ambiguity_ratio: f64,
    /// Alternatives closer than this to the best match are the same solution \[m\].
    pub loop_ambiguity_separation: f64,
    /// Largest expected drift per metre travelled \[m/m\]. Old nodes within
    /// this times the distance travelled since (loop edges count as short
    /// cuts) are compared by the wide search; 0 turns it off. It does not run
    /// with `deferred_optimization`. Nearby loops whose correction is more than
    /// this and a margin of 0.3 m are rejected, unless it is 0.
    pub loop_drift_rate: f64,
    /// Largest expected heading drift per metre travelled \[rad/m\].
    pub loop_yaw_drift_rate: f64,
    /// Upper bound on the radius of the wide search \[m\].
    pub loop_wide_radius: f64,
    /// Minimum score (0 to 1) of a coarse match in the wide search.
    pub loop_wide_min_score: f64,
    /// Maximum mean residual of a refined match of the wide search \[m\]:
    /// stricter than `loop_max_mean_residual`, because the estimate says
    /// little about whether the match is plausible.
    pub loop_wide_max_mean_residual: f64,
    /// This many matches from different nodes must agree before the wide
    /// search closes a loop.
    pub loop_wide_agreement: usize,
    /// Base standard deviations `(xy [m], yaw [rad])` of an odometry edge.
    pub odometry_sigma: (f64, f64),
    /// Odometry translation uncertainty per meter travelled in a direction
    /// the front end cannot observe (no match, or a degenerate match).
    pub odometry_scale_sigma: f64,
    /// Odometry heading uncertainty per meter travelled without any accepted
    /// scan match \[rad/m\].
    pub odometry_yaw_sigma: f64,
    /// A match is treated as fully degenerate along its weakest translation
    /// direction when `λ_min / λ_max` of the translational Hessian is 0, and
    /// fully constrained at or above this ratio (linear in between).
    pub degeneracy_ratio: f64,
    /// Standard deviations `(xy [m], yaw [rad])` of a loop edge.
    pub loop_sigma: (f64, f64),
    /// A new loop edge triggers re-optimization only when it disagrees with
    /// the current graph by more than `(xy [m], yaw [rad])`; consistent
    /// edges are kept and folded in by the next optimization.
    pub reoptimize_threshold: (f64, f64),
    /// When `true`, [`LidarGraphSlam::update`] only queues loop detection and
    /// marks the graph as needing re-optimization; the caller spreads that
    /// work over frames with [`LidarGraphSlam::background_step`] (for
    /// interactive applications).
    pub deferred_optimization: bool,
    /// Back-end optimizer settings.
    pub pose_graph: PoseGraphConfig,
}

impl Default for LidarGraphSlamConfig {
    fn default() -> Self {
        Self {
            front_end: ScanToMapConfig::default(),
            node_translation: 1.0,
            node_yaw: 0.5,
            loop_search_radius: 4.0,
            loop_min_node_gap: 15,
            loop_max_candidates: 3,
            loop_map_neighbors: 2,
            loop_correspondence_schedule: [1.0, 0.5, 0.2],
            loop_min_inlier_ratio: 0.6,
            loop_max_mean_residual: 0.05,
            loop_max_correction_translation: 3.0,
            loop_max_correction_yaw: 0.6,
            loop_ambiguity_check: true,
            loop_ambiguity_shifts: [1.0, 2.0, 3.0],
            loop_ambiguity_ratio: 0.9,
            loop_ambiguity_separation: 0.3,
            loop_drift_rate: 0.1,
            loop_yaw_drift_rate: 0.004,
            loop_wide_radius: 40.0,
            loop_wide_min_score: 0.55,
            loop_wide_max_mean_residual: 0.035,
            loop_wide_agreement: 3,
            odometry_sigma: (0.005, 0.0005),
            odometry_scale_sigma: 0.05,
            odometry_yaw_sigma: 0.05,
            degeneracy_ratio: 0.05,
            loop_sigma: (0.02, 0.003),
            reoptimize_threshold: (0.02, 0.005),
            deferred_optimization: false,
            pose_graph: PoseGraphConfig {
                max_iterations: 50,
                ..PoseGraphConfig::default()
            },
        }
    }
}

/// An accepted loop closure edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopClosure {
    /// Older node the new node was matched against.
    pub from: usize,
    /// New node.
    pub to: usize,
    /// Measured relative pose `from⁻¹ ⊕ to`.
    pub relative: Pose2D,
    /// Fraction of scan points matched at the finest correspondence radius.
    pub inlier_ratio: f64,
    /// Mean point-to-line residual at the finest radius \[m\].
    pub mean_residual: f64,
}

/// Diagnostics returned by [`LidarGraphSlam::update`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarGraphSlamUpdate {
    /// Front-end matcher diagnostics for this scan.
    pub front_end: ScanToMapUpdate,
    /// Best current pose estimate in the graph frame.
    pub pose: Pose2D,
    /// Index of the node created by this scan, if any.
    pub new_node: Option<usize>,
    /// Whether the pose graph was re-optimized during this update.
    pub optimized: bool,
    /// Loop closure accepted for the new node, if any.
    pub loop_closure: Option<LoopClosure>,
}

enum LoopVerification {
    Accepted(LoopClosure),
    Ambiguous,
    Rejected,
}

/// Ambiguity re-registrations per [`LidarGraphSlam::background_step`].
const AMBIGUITY_SEEDS_PER_STEP: usize = 2;

/// A loop match that passed the gates, with what the ambiguity check needs.
#[derive(Debug, Clone)]
struct LoopCheck {
    candidate: usize,
    index: usize,
    source: Vec<Vector2<f64>>,
    target: Vec<Vector2<f64>>,
    normals: Vec<Vector2<f64>>,
    registration: ScanRegistration,
    inlier_ratio: f64,
    /// Ambiguity seeds already re-registered.
    next_seed: usize,
}

/// Deferred loop detection for one node.
#[derive(Debug, Clone)]
struct LoopJob {
    index: usize,
    candidates: Vec<usize>,
    next_candidate: usize,
    check: Option<LoopCheck>,
}

/// A match of the wide search that waits for others to agree with it.
#[derive(Debug, Clone, Copy)]
struct WideMatch {
    closure: LoopClosure,
    /// Distance travelled when the new node was created \[m\].
    travelled: f64,
}

#[derive(Debug, Clone)]
struct Node {
    /// Optimized pose in the graph frame.
    pose: Pose2D,
    /// Front-end pose when the node was created.
    front_end_pose: Pose2D,
    scan: Vec<Vector2<f64>>,
    /// Distance travelled up to here \[m\].
    travelled: f64,
}

/// Scan-to-map odometry with pose-graph loop closure.
#[derive(Debug, Clone)]
pub struct LidarGraphSlam {
    config: LidarGraphSlamConfig,
    front_end: ScanToMapMatcher,
    nodes: Vec<Node>,
    edges: Vec<Edge2D>,
    loop_closures: Vec<LoopClosure>,
    /// Loop matches rejected by the ambiguity check.
    ambiguous_loop_rejections: usize,
    /// A loop edge disagreed with the graph and optimization has not converged.
    optimization_pending: bool,
    /// Levenberg-Marquardt damping carried between [`Self::optimize_step`]
    /// calls.
    damping: f64,
    /// Iterations spent on the pending optimization so far; it ends after
    /// `pose_graph.max_iterations` like a one-shot [`Self::optimize`].
    optimization_iterations: usize,
    /// Nodes whose loop candidates still await verification (deferred mode).
    loop_queue: std::collections::VecDeque<LoopJob>,
    /// Distance-weighted weak directions `Σ dₖ wₖ vₖ vₖᵀ` (front-end world
    /// frame) travelled since the last node without scan constraints.
    unobserved_translation: Matrix2<f64>,
    /// Distance travelled since the last node without any accepted match.
    unobserved_yaw_distance: f64,
    wide_matches: Vec<WideMatch>,
    /// Maps of the wide search's targets, built when first needed.
    coarse_maps: HashMap<usize, CoarseMap>,
    /// Where nodes are by something else than the scans: node, pose and information in
    /// the frame of that pose.
    known: Vec<(usize, Pose2D, Matrix3<f64>)>,
}

impl LidarGraphSlam {
    /// Creates a SLAM instance whose graph frame starts at `initial_pose`.
    pub fn new(config: LidarGraphSlamConfig, initial_pose: Pose2D) -> Self {
        Self {
            config,
            front_end: ScanToMapMatcher::new(config.front_end, initial_pose),
            nodes: Vec::new(),
            edges: Vec::new(),
            loop_closures: Vec::new(),
            ambiguous_loop_rejections: 0,
            optimization_pending: false,
            damping: INITIAL_DAMPING,
            optimization_iterations: 0,
            loop_queue: std::collections::VecDeque::new(),
            unobserved_translation: Matrix2::zeros(),
            unobserved_yaw_distance: 0.0,
            wide_matches: Vec::new(),
            coarse_maps: HashMap::new(),
            known: Vec::new(),
        }
    }

    /// Configuration.
    pub fn config(&self) -> &LidarGraphSlamConfig {
        &self.config
    }

    /// Best current pose estimate: last optimized node plus front-end motion since.
    pub fn pose(&self) -> Pose2D {
        match self.nodes.last() {
            Some(node) => compose_pose(
                node.pose,
                relative_pose(node.front_end_pose, self.front_end.pose()),
            ),
            None => self.front_end.pose(),
        }
    }

    /// Front-end (odometry-only) pose, without loop closure.
    pub fn front_end_pose(&self) -> Pose2D {
        self.front_end.pose()
    }

    /// Optimized pose-graph node poses.
    pub fn node_poses(&self) -> Vec<Pose2D> {
        self.nodes.iter().map(|node| node.pose).collect()
    }

    /// Front-end poses recorded when each node was created.
    pub fn node_front_end_poses(&self) -> Vec<Pose2D> {
        self.nodes.iter().map(|node| node.front_end_pose).collect()
    }

    /// Body-frame scan stored with node `index`, if it exists.
    pub fn node_scan(&self, index: usize) -> Option<&[Vector2<f64>]> {
        self.nodes.get(index).map(|node| node.scan.as_slice())
    }

    /// Accepted loop closures, oldest first.
    pub fn loop_closures(&self) -> &[LoopClosure] {
        &self.loop_closures
    }

    /// Number of loop matches rejected as ambiguous (perceptual aliasing).
    pub fn ambiguous_loop_rejections(&self) -> usize {
        self.ambiguous_loop_rejections
    }

    /// Pose-graph edges (odometry and loop) in insertion order.
    pub fn edges(&self) -> &[Edge2D] {
        &self.edges
    }

    /// All node scans rendered at their optimized poses.
    pub fn map_points(&self) -> Vec<Vector2<f64>> {
        self.nodes
            .iter()
            .flat_map(|node| transform_scan_to_world(&node.scan, node.pose))
            .collect()
    }

    /// Moves the graph as a whole: what was the origin of its frame is then at `by`.
    pub fn move_by(&mut self, by: Pose2D) {
        for node in &mut self.nodes {
            node.pose = compose_pose(by, node.pose);
        }
        for (_, pose, _) in &mut self.known {
            *pose = compose_pose(by, *pose);
        }
    }

    /// Something else than the scans, such as an earlier map, tells where node `index`
    /// is in the graph frame. `information` is that of x, y and yaw along the axes of the
    /// graph frame. The graph is optimized if the node is off by more than `most`
    /// `(xy [m], yaw [rad])`. From the first such pose on no node is fixed any more.
    /// Nothing happens if there is no such node, or a number is not finite.
    pub fn know_pose(
        &mut self,
        index: usize,
        pose: Pose2D,
        information: Matrix3<f64>,
        most: (f64, f64),
    ) {
        let numbers = [pose.x, pose.y, pose.yaw];
        let sound = numbers.iter().chain(information.iter());
        if index >= self.nodes.len() || !sound.into_iter().all(|v| v.is_finite()) {
            return;
        }
        let (sin, cos) = pose.yaw.sin_cos();
        let turn = Matrix3::new(cos, -sin, 0.0, sin, cos, 0.0, 0.0, 0.0, 1.0);
        let information = turn.transpose() * information * turn;
        self.known.push((index, pose, information));
        let off = relative_pose(self.nodes[index].pose, pose);
        if off.x.hypot(off.y) > most.0 || off.yaw.abs() > most.1 {
            self.ask_for_optimization();
        }
    }

    /// Forget all that [`know_pose`](Self::know_pose) was told.
    pub fn forget_known_poses(&mut self) {
        self.known.clear();
    }

    /// Integrates one odometry step and the beam-ordered body-frame scan at its end.
    pub fn update(
        &mut self,
        odom_delta: Pose2D,
        scan_body: &[Vector2<f64>],
    ) -> LidarGraphSlamUpdate {
        let front_end = self.front_end.update(odom_delta, scan_body);
        self.accumulate_unobservable_motion(odom_delta, &front_end);
        let mut new_node = None;
        let mut loop_closure = None;
        let mut optimized = false;

        if self.is_new_node() {
            let index = self.add_node(scan_body);
            new_node = Some(index);
            if self.config.deferred_optimization {
                // Verified a little per frame by `background_step`.
                let candidates = self.loop_candidates(index);
                if !candidates.is_empty() {
                    self.loop_queue.push_back(LoopJob {
                        index,
                        candidates,
                        next_candidate: 0,
                        check: None,
                    });
                }
            } else {
                loop_closure = self.detect_loop(index);
                if let Some(closure) = loop_closure {
                    optimized = self.accept_loop(closure);
                } else if let Some(closure) = self.detect_wide_loop(index) {
                    loop_closure = Some(closure);
                    optimized = true;
                }
            }
        }

        LidarGraphSlamUpdate {
            front_end,
            pose: self.pose(),
            new_node,
            optimized,
            loop_closure,
        }
    }

    fn is_new_node(&self) -> bool {
        let Some(last) = self.nodes.last() else {
            return true;
        };
        let delta = relative_pose(last.front_end_pose, self.front_end.pose());
        delta.x.hypot(delta.y) >= self.config.node_translation
            || delta.yaw.abs() >= self.config.node_yaw
    }

    fn add_node(&mut self, scan_body: &[Vector2<f64>]) -> usize {
        let front_end_pose = self.front_end.pose();
        let pose = self.pose();
        let index = self.nodes.len();
        let travelled = self.nodes.last().map_or(0.0, |last| {
            let step = relative_pose(last.front_end_pose, front_end_pose);
            last.travelled + step.x.hypot(step.y)
        });
        self.nodes.push(Node {
            travelled,
            pose,
            front_end_pose,
            scan: scan_body.to_vec(),
        });
        if index > 0 {
            let odometry = relative_pose(self.nodes[index - 1].front_end_pose, front_end_pose);
            let information = self.odometry_information(front_end_pose.yaw);
            self.add_edge(index - 1, index, odometry, information);
        }
        self.unobserved_translation = Matrix2::zeros();
        self.unobserved_yaw_distance = 0.0;
        index
    }

    /// Inflates the pending edge covariance along directions the front end
    /// could not observe during this step.
    fn accumulate_unobservable_motion(&mut self, odom_delta: Pose2D, update: &ScanToMapUpdate) {
        let step = odom_delta.x.hypot(odom_delta.y);
        if step == 0.0 {
            return;
        }
        if !update.status.is_accepted() {
            self.unobserved_translation += Matrix2::identity() * step;
            self.unobserved_yaw_distance += step;
            return;
        }
        let (ratio, direction) = translational_observability(&update.hessian);
        let weakness = (1.0 - ratio / self.config.degeneracy_ratio.max(1.0e-12)).clamp(0.0, 1.0);
        self.unobserved_translation += direction * direction.transpose() * (step * weakness);
    }

    /// Information of the odometry edge ending at a node whose front-end yaw
    /// is `to_yaw`.
    ///
    /// Odometry scale and heading errors are systematic, so unobserved motion
    /// grows the standard deviation linearly with distance:
    /// `Σ_xy = σ_xy² I + κ² M Mᵀ` with `M = Σ dₖ wₖ vₖ vₖᵀ` over the weak
    /// directions `vₖ`. [`optimize_pose_graph`] expresses the translational
    /// error in the `to` frame, so `Σ_xy` is rotated into it.
    fn odometry_information(&self, to_yaw: f64) -> Matrix3<f64> {
        let (xy, yaw) = self.config.odometry_sigma;
        let (sin, cos) = to_yaw.sin_cos();
        let rotation = Matrix2::new(cos, -sin, sin, cos);
        let spread = self.unobserved_translation * self.config.odometry_scale_sigma;
        let covariance = Matrix2::identity() * (xy * xy)
            + rotation.transpose() * spread * spread.transpose() * rotation;
        let translational = covariance
            .try_inverse()
            .unwrap_or_else(|| Matrix2::identity() / (xy * xy));
        let yaw_sigma = yaw + self.config.odometry_yaw_sigma * self.unobserved_yaw_distance;
        let mut information = Matrix3::zeros();
        information
            .fixed_view_mut::<2, 2>(0, 0)
            .copy_from(&translational);
        information[(2, 2)] = 1.0 / (yaw_sigma * yaw_sigma);
        information
    }

    fn add_edge(&mut self, from: usize, to: usize, relative: Pose2D, information: Matrix3<f64>) {
        self.edges.push(Edge2D {
            from,
            to,
            measurement: Pose2DNode::new(relative.x, relative.y, relative.yaw),
            information,
        });
    }

    fn detect_loop(&mut self, index: usize) -> Option<LoopClosure> {
        for candidate in self.loop_candidates(index) {
            match self.verify_loop(candidate, index) {
                LoopVerification::Accepted(closure) => return Some(closure),
                LoopVerification::Ambiguous => self.ambiguous_loop_rejections += 1,
                LoopVerification::Rejected => {}
            }
        }
        None
    }

    /// Older nodes near node `index`, closest first.
    fn loop_candidates(&self, index: usize) -> Vec<usize> {
        // A node is never its own loop candidate (gap 0 would also break
        // `register_candidate`'s `index - 1` on the first node).
        let gap = self.config.loop_min_node_gap.max(1);
        if index < gap {
            return Vec::new();
        }
        let current = self.nodes[index].pose;
        let radius_sq = self.config.loop_search_radius * self.config.loop_search_radius;
        let mut candidates: Vec<(f64, usize)> = self.nodes[..=index - gap]
            .iter()
            .enumerate()
            .filter_map(|(candidate, node)| {
                let distance_sq =
                    (node.pose.x - current.x).powi(2) + (node.pose.y - current.y).powi(2);
                (distance_sq <= radius_sq).then_some((distance_sq, candidate))
            })
            .collect();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        candidates
            .into_iter()
            .take(self.config.loop_max_candidates)
            .map(|(_, candidate)| candidate)
            .collect()
    }

    /// Distance to every node over the graph, where loop edges are free: a
    /// measure of how far two estimates can have drifted apart \[m\].
    fn drift_distances(&self, index: usize) -> Vec<f64> {
        let mut distance = vec![f64::INFINITY; self.nodes.len()];
        let mut loops: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for closure in &self.loop_closures {
            loops[closure.from].push(closure.to);
            loops[closure.to].push(closure.from);
        }
        distance[index] = 0.0;
        // Bellman-Ford along the chain; a few sweeps settle it.
        let mut changed = true;
        while changed {
            changed = false;
            let mut relax = |distance: &mut Vec<f64>, from: usize, to: usize| {
                let step = (self.nodes[from].travelled - self.nodes[to].travelled).abs();
                if distance[from] + step < distance[to] {
                    distance[to] = distance[from] + step;
                    changed = true;
                }
            };
            for i in (1..self.nodes.len()).rev() {
                relax(&mut distance, i, i - 1);
            }
            for i in 1..self.nodes.len() {
                relax(&mut distance, i - 1, i);
            }
            for (i, others) in loops.iter().enumerate() {
                for &j in others {
                    if distance[i] < distance[j] {
                        distance[j] = distance[i];
                        changed = true;
                    }
                }
            }
        }
        distance
    }

    /// Points (and normals) of nodes `first..=last` in the frame of node
    /// `center`, placed by the front end, which is accurate over this range.
    fn local_map(
        &self,
        first: usize,
        last: usize,
        center: usize,
    ) -> (Vec<Vector2<f64>>, Vec<Vector2<f64>>) {
        let front = &self.config.front_end;
        let (mut points, mut normals) = (Vec::new(), Vec::new());
        for node in &self.nodes[first..=last] {
            let pose = relative_pose(self.nodes[center].front_end_pose, node.front_end_pose);
            let (p, n) = scan_points_with_normals(
                &node.scan,
                pose,
                front.normal_neighbor_distance,
                0.1f64.max(front.voxel_size),
            );
            for (point, normal) in p.into_iter().zip(n) {
                if point.norm_squared() <= WIDE_RANGE * WIDE_RANGE {
                    points.push(point);
                    normals.push(normal);
                }
            }
        }
        (points, normals)
    }

    /// Looks for loops beyond the reach of [`Self::detect_loop`]. Closes
    /// them, and returns the last, once enough matches agree.
    fn detect_wide_loop(&mut self, index: usize) -> Option<LoopClosure> {
        let config = self.config;
        let gap = config.loop_min_node_gap.max(WIDE_NEIGHBORS + 1);
        if config.loop_drift_rate <= 0.0 || index < gap + WIDE_NEIGHBORS {
            return None;
        }
        let current = self.nodes[index].pose;
        let drift = self.drift_distances(index);
        let targets: Vec<usize> = (0..=index - gap)
            .step_by(WIDE_STRIDE)
            .filter(|&t| {
                let radius = (config.loop_drift_rate * drift[t]).min(config.loop_wide_radius);
                let pose = self.nodes[t].pose;
                // Less drift is the business of the local search.
                radius > 0.5 * config.loop_search_radius
                    && (pose.x - current.x).hypot(pose.y - current.y) <= radius + WIDE_REACH
            })
            .collect();
        if targets.is_empty() {
            return None;
        }

        let (source, _) = self.local_map(index - WIDE_NEIGHBORS, index, index);
        let coarse_source = thin_out(&source, 0.3);
        let mut matches = Vec::new();
        for t in targets {
            if !self.coarse_maps.contains_key(&t) {
                let first = t.saturating_sub(WIDE_NEIGHBORS);
                let map = CoarseMap::new(&self.local_map(first, t + WIDE_NEIGHBORS, t).0);
                self.coarse_maps.insert(t, map);
            }
            let yaw = relative_pose(self.nodes[t].pose, current).yaw;
            let tolerance = 0.1 + config.loop_yaw_drift_rate * drift[t];
            if let Some(found) = self.coarse_maps[&t].search(
                &coarse_source,
                yaw,
                tolerance,
                WIDE_REACH,
                config.loop_wide_min_score,
            ) {
                matches.push((found, t));
            }
        }
        matches.sort_by(|a, b| b.0.score.total_cmp(&a.0.score));

        let travelled = self.nodes[index].travelled;
        self.wide_matches
            .retain(|m| travelled - m.travelled <= WIDE_MEMORY);
        let mut agreed = None;
        for (found, t) in matches.into_iter().take(WIDE_REFINED) {
            let closure = match self.verify_wide_match(t, index, found.pose, &source) {
                LoopVerification::Accepted(closure) => closure,
                LoopVerification::Ambiguous => {
                    self.ambiguous_loop_rejections += 1;
                    continue;
                }
                LoopVerification::Rejected => continue,
            };
            let new = WideMatch { closure, travelled };
            let mut group: Vec<WideMatch> = self
                .wide_matches
                .iter()
                .filter(|old| old.closure.to != index && self.agree(old, &new))
                .copied()
                .collect();
            self.wide_matches.push(new);
            group.push(new);
            let mut from_nodes: Vec<usize> = group.iter().map(|m| m.closure.to).collect();
            from_nodes.dedup();
            if agreed.is_none() && from_nodes.len() >= config.loop_wide_agreement {
                agreed = Some(group);
            }
        }
        let group = agreed?;
        for m in &group {
            let information = diagonal_information(config.loop_sigma);
            self.add_edge(
                m.closure.from,
                m.closure.to,
                m.closure.relative,
                information,
            );
            self.loop_closures.push(m.closure);
        }
        self.wide_matches.clear();
        self.optimize();
        group.last().map(|m| m.closure)
    }

    /// Whether two matches describe the same loop: going from one old node to
    /// the other directly or by way of the new nodes ends at the same pose.
    fn agree(&self, a: &WideMatch, b: &WideMatch) -> bool {
        let node = |i: usize| self.nodes[i].front_end_pose;
        let old = relative_pose(node(a.closure.from), node(b.closure.from));
        let new = relative_pose(node(a.closure.to), node(b.closure.to));
        let error = relative_pose(
            compose_pose(old, b.closure.relative),
            compose_pose(a.closure.relative, new),
        );
        let old_travel =
            (self.nodes[a.closure.from].travelled - self.nodes[b.closure.from].travelled).abs();
        let travel = old_travel + (a.travelled - b.travelled).abs();
        old_travel <= 2.0 * WIDE_MEMORY
            && error.x.hypot(error.y) <= 0.2 + 0.01 * travel
            && error.yaw.abs() <= 0.03 + 0.002 * travel
    }

    /// Registers a coarse match precisely and applies the loop gates and the
    /// ambiguity check.
    fn verify_wide_match(
        &self,
        target: usize,
        index: usize,
        seed: Pose2D,
        source: &[Vector2<f64>],
    ) -> LoopVerification {
        let first = target.saturating_sub(WIDE_NEIGHBORS);
        let (points, normals) = self.local_map(first, target + WIDE_NEIGHBORS, target);
        let registration = self.register_loop(source, &points, &normals, seed);
        let inlier_ratio = registration.correspondences as f64 / source.len().max(1) as f64;
        let (observability, _) = translational_observability(&registration.hessian);
        if inlier_ratio < self.config.loop_min_inlier_ratio
            || registration.mean_residual > self.config.loop_wide_max_mean_residual
            || observability < self.config.degeneracy_ratio
        {
            return LoopVerification::Rejected;
        }
        if self.config.loop_ambiguity_check
            && self.is_ambiguous(
                &registration,
                source,
                (&points, &normals),
                &self.ambiguity_seeds(&registration),
            )
        {
            return LoopVerification::Ambiguous;
        }
        LoopVerification::Accepted(LoopClosure {
            from: target,
            to: index,
            relative: registration.pose,
            inlier_ratio,
            mean_residual: registration.mean_residual,
        })
    }

    /// Coarse-to-fine point-to-line registration for loop verification.
    fn register_loop(
        &self,
        source: &[Vector2<f64>],
        target: &[Vector2<f64>],
        normals: &[Vector2<f64>],
        seed: Pose2D,
    ) -> ScanRegistration {
        let front = &self.config.front_end;
        let mut pose = seed;
        let mut registration = None;
        for radius in self.config.loop_correspondence_schedule {
            let config = ScanToMapConfig {
                max_correspondence_distance: radius,
                max_iterations: front.max_iterations.max(30),
                ..*front
            };
            let result = register_seen(source, target, normals, pose, &config, 0.0);
            pose = result.pose;
            registration = Some(result);
        }
        registration.expect("correspondence schedule is non-empty")
    }

    /// Seeds around the accepted alignment for the ambiguity check.
    fn ambiguity_seeds(&self, best: &ScanRegistration) -> Vec<Pose2D> {
        self.config
            .loop_ambiguity_shifts
            .iter()
            .flat_map(|shift| [(*shift, 0.0), (-shift, 0.0), (0.0, *shift), (0.0, -shift)])
            .map(|(dx, dy)| Pose2D::new(best.pose.x + dx, best.pose.y + dy, best.pose.yaw))
            .collect()
    }

    /// Whether re-registering from any of `seeds` finds a distinct
    /// alternative alignment that scores nearly as well as the accepted one.
    fn is_ambiguous(
        &self,
        best: &ScanRegistration,
        source: &[Vector2<f64>],
        (target, normals): (&[Vector2<f64>], &[Vector2<f64>]),
        seeds: &[Pose2D],
    ) -> bool {
        let best_inliers = best.correspondences as f64;
        seeds.iter().any(|seed| {
            let alternative = self.register_loop(source, target, normals, *seed);
            let separation =
                (alternative.pose.x - best.pose.x).hypot(alternative.pose.y - best.pose.y);
            separation > self.config.loop_ambiguity_separation
                && alternative.mean_residual <= self.config.loop_max_mean_residual
                && alternative.correspondences as f64
                    >= self.config.loop_ambiguity_ratio * best_inliers
        })
    }

    fn is_check_ambiguous(&self, check: &LoopCheck, seeds: &[Pose2D]) -> bool {
        let target = (check.target.as_slice(), check.normals.as_slice());
        self.is_ambiguous(&check.registration, &check.source, target, seeds)
    }

    fn verify_loop(&self, candidate: usize, index: usize) -> LoopVerification {
        let Some(check) = self.register_candidate(candidate, index) else {
            return LoopVerification::Rejected;
        };
        if self.config.loop_ambiguity_check
            && self.is_check_ambiguous(&check, &self.ambiguity_seeds(&check.registration))
        {
            return LoopVerification::Ambiguous;
        }
        LoopVerification::Accepted(self.closure(&check))
    }

    /// Registers node `index` against the submap around `candidate`;
    /// `None` when there is too little data or the match fails the gates.
    fn register_candidate(&self, candidate: usize, index: usize) -> Option<LoopCheck> {
        let front = &self.config.front_end;
        let first = candidate.saturating_sub(self.config.loop_map_neighbors);
        let last = (candidate + self.config.loop_map_neighbors).min(index - 1);
        let mut target = Vec::new();
        let mut normals = Vec::new();
        for node in &self.nodes[first..=last] {
            let (points, node_normals) = scan_points_with_normals(
                &node.scan,
                node.pose,
                front.normal_neighbor_distance,
                front.voxel_size,
            );
            target.extend(points);
            normals.extend(node_normals);
        }
        let source = scan_points_with_normals(
            &self.nodes[index].scan,
            Pose2D::origin(),
            front.normal_neighbor_distance,
            front.voxel_size,
        )
        .0;
        if source.len() < front.min_correspondences || target.len() < front.min_correspondences {
            return None;
        }

        let seed = self.nodes[index].pose;
        let registration = self.register_loop(&source, &target, &normals, seed);
        let inlier_ratio = registration.correspondences as f64 / source.len() as f64;
        let correction = relative_pose(seed, registration.pose);
        let accepted = inlier_ratio >= self.config.loop_min_inlier_ratio
            && registration.mean_residual <= self.config.loop_max_mean_residual
            && correction.x.hypot(correction.y) <= self.config.loop_max_correction_translation
            && correction.yaw.abs() <= self.config.loop_max_correction_yaw
            && self.may_have_drifted(candidate, index, correction.x.hypot(correction.y));
        accepted.then_some(LoopCheck {
            candidate,
            index,
            source,
            target,
            normals,
            registration,
            inlier_ratio,
            next_seed: 0,
        })
    }

    /// Whether the estimate can be so far off between two nodes, by the way driven
    /// between them. Where it cannot, a match is of another place that looks alike.
    fn may_have_drifted(&self, from: usize, to: usize, correction: f64) -> bool {
        let rate = self.config.loop_drift_rate;
        rate <= 0.0
            || correction <= DRIFT_MARGIN
            || correction <= DRIFT_MARGIN + rate * self.drift_distances(to)[from]
    }

    fn closure(&self, check: &LoopCheck) -> LoopClosure {
        LoopClosure {
            from: check.candidate,
            to: check.index,
            relative: relative_pose(self.nodes[check.candidate].pose, check.registration.pose),
            inlier_ratio: check.inlier_ratio,
            mean_residual: check.registration.mean_residual,
        }
    }

    /// Adds an accepted loop edge and re-optimizes (now, or later when
    /// deferred) if it disagrees with the graph. Returns whether it
    /// optimized now.
    fn accept_loop(&mut self, closure: LoopClosure) -> bool {
        let current = relative_pose(self.nodes[closure.from].pose, self.nodes[closure.to].pose);
        let innovation = relative_pose(current, closure.relative);
        let information = diagonal_information(self.config.loop_sigma);
        self.add_edge(closure.from, closure.to, closure.relative, information);
        self.loop_closures.push(closure);
        let (xy, yaw) = self.config.reoptimize_threshold;
        if innovation.x.hypot(innovation.y) <= xy && innovation.yaw.abs() <= yaw {
            return false;
        }
        self.ask_for_optimization()
    }

    /// Now, or later when deferred. Returns whether it was done now.
    fn ask_for_optimization(&mut self) -> bool {
        if self.config.deferred_optimization {
            if !self.optimization_pending {
                self.damping = INITIAL_DAMPING;
            }
            // Something new restarts the iteration budget.
            self.optimization_iterations = 0;
            self.optimization_pending = true;
            false
        } else {
            self.optimize();
            true
        }
    }

    /// Runs one bounded unit of queued loop-detection work: one candidate
    /// registration, or one batch of ambiguity re-registrations.
    fn loop_step(&mut self) {
        let Some(mut job) = self.loop_queue.pop_front() else {
            return;
        };
        if let Some(mut check) = job.check.take() {
            let seeds = self.ambiguity_seeds(&check.registration);
            let end = (check.next_seed + AMBIGUITY_SEEDS_PER_STEP).min(seeds.len());
            if self.is_check_ambiguous(&check, &seeds[check.next_seed..end]) {
                self.ambiguous_loop_rejections += 1;
            } else if end == seeds.len() {
                let closure = self.closure(&check);
                self.accept_loop(closure);
                return; // This node is done: one closure per node.
            } else {
                check.next_seed = end;
                job.check = Some(check);
            }
            self.loop_queue.push_front(job);
            return;
        }
        let Some(&candidate) = job.candidates.get(job.next_candidate) else {
            return; // No candidate left for this node.
        };
        job.next_candidate += 1;
        if let Some(check) = self.register_candidate(candidate, job.index) {
            if self.config.loop_ambiguity_check {
                job.check = Some(check);
            } else {
                let closure = self.closure(&check);
                self.accept_loop(closure);
                return;
            }
        }
        self.loop_queue.push_front(job);
    }

    /// Spreads deferred work over frames: each call either takes one small
    /// step of queued loop verification (one registration, or two ambiguity
    /// re-registrations) or, once no loop check is queued, runs at most
    /// `max_iterations` optimizer iterations if a loop edge left the graph
    /// inconsistent. Call once per frame; returns whether work remains.
    pub fn background_step(&mut self, max_iterations: usize) -> bool {
        // One kind of work per call keeps every call short; loop checks go
        // first so new edges join the next optimization.
        if self.loop_queue.is_empty() {
            self.optimize_step(max_iterations);
        } else {
            self.loop_step();
        }
        self.background_pending()
    }

    /// Whether [`Self::background_step`] still has queued loop checks or a
    /// pending optimization.
    pub fn background_pending(&self) -> bool {
        !self.loop_queue.is_empty() || self.optimization_pending
    }

    /// Re-optimizes the pose graph over all odometry and loop edges.
    ///
    /// [`Self::update`] calls this when a loop closure disagrees with the
    /// graph; call it explicitly to fold in consistent loop edges, e.g.
    /// before reading the final trajectory.
    pub fn optimize(&mut self) {
        let config = self.config.pose_graph;
        self.run_optimizer(&config, INITIAL_DAMPING);
        self.optimization_pending = false;
    }

    /// Whether a disagreeing loop edge is waiting for (more) optimization.
    /// Only set when [`LidarGraphSlamConfig::deferred_optimization`] is on.
    pub fn optimization_pending(&self) -> bool {
        self.optimization_pending
    }

    /// Runs at most `max_iterations` optimizer iterations if optimization is
    /// pending, warm-started from the current node poses, and returns whether
    /// it is still pending. Call once per frame to bound the work per frame.
    pub fn optimize_step(&mut self, max_iterations: usize) -> bool {
        if self.optimization_pending {
            let config = PoseGraphConfig {
                max_iterations: max_iterations.max(1),
                ..self.config.pose_graph
            };
            let (converged, damping) = self.run_optimizer(&config, self.damping);
            self.damping = damping;
            self.optimization_iterations += config.max_iterations;
            // Inexact inner solves may never meet the convergence test;
            // stop after the same budget a one-shot optimization gets.
            self.optimization_pending =
                !converged && self.optimization_iterations < self.config.pose_graph.max_iterations;
        }
        self.optimization_pending
    }

    /// Optimizes the node poses in place from `damping`; returns whether it
    /// converged and the damping it ended with.
    fn run_optimizer(&mut self, config: &PoseGraphConfig, damping: f64) -> (bool, f64) {
        let as_node = |p: Pose2D| Pose2DNode::new(p.x, p.y, p.yaw);
        let mut initial: Vec<Pose2DNode> =
            self.nodes.iter().map(|node| as_node(node.pose)).collect();
        // The first is fixed. If poses are known, that is the origin and they hang on it.
        let first = usize::from(!self.known.is_empty());
        let (result, damping) = if first == 0 {
            optimize_pose_graph_warm(&initial, &self.edges, config, damping)
        } else {
            initial.insert(0, as_node(Pose2D::origin()));
            let known = self.known.iter().map(|(to, pose, information)| Edge2D {
                from: 0,
                to: to + 1,
                measurement: as_node(*pose),
                information: *information,
            });
            let edges = self.edges.iter().map(|e| Edge2D {
                from: e.from + 1,
                to: e.to + 1,
                ..e.clone()
            });
            let edges: Vec<Edge2D> = known.chain(edges).collect();
            optimize_pose_graph_warm(&initial, &edges, config, damping)
        };
        for (node, pose) in self
            .nodes
            .iter_mut()
            .zip(result.poses.into_iter().skip(first))
        {
            node.pose = Pose2D::new(pose.x, pose.y, pose.yaw);
        }
        (result.converged, damping)
    }
}

/// One point per square cell of side `cell`.
fn thin_out(points: &[Vector2<f64>], cell: f64) -> Vec<Vector2<f64>> {
    let mut seen = crate::cells::Cells::default();
    points
        .iter()
        .filter(|p| seen.is_first(p, cell))
        .copied()
        .collect()
}

fn diagonal_information((xy, yaw): (f64, f64)) -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(
        1.0 / (xy * xy),
        1.0 / (xy * xy),
        1.0 / (yaw * yaw),
    ))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::scan_to_map::{ranges_to_points, ray_cast_ranges, LineSegment};

    fn polygon(corners: &[(f64, f64)]) -> Vec<LineSegment> {
        (0..corners.len())
            .map(|i| {
                let (ax, ay) = corners[i];
                let (bx, by) = corners[(i + 1) % corners.len()];
                LineSegment::new(Vector2::new(ax, ay), Vector2::new(bx, by))
            })
            .collect()
    }

    fn world() -> Vec<LineSegment> {
        let mut walls = polygon(&[(-6.0, -4.0), (6.0, -4.0), (6.0, 4.0), (-6.0, 4.0)]);
        walls.extend(polygon(&[(1.0, 1.0), (2.0, 1.4), (1.6, 2.4), (0.6, 2.0)]));
        walls.extend(polygon(&[(-4.5, -3.0), (-3.7, -3.0), (-3.7, -2.2)]));
        walls
    }

    fn scan_at(pose: Pose2D) -> Vec<Vector2<f64>> {
        ranges_to_points(&ray_cast_ranges(pose, &world(), 360, 15.0))
    }

    #[test]
    fn known_poses_pull_the_graph_and_free_its_first_node() {
        let step = |slam: &mut LidarGraphSlam, count| {
            for _ in 0..count {
                slam.update(Pose2D::new(1.0, 0.0, 0.0), &[]);
            }
        };
        let mut slam = LidarGraphSlam::new(LidarGraphSlamConfig::default(), Pose2D::origin());
        step(&mut slam, 6);
        let by = Pose2D::new(2.0, 1.0, 0.5 * PI);
        slam.move_by(by);
        let last = slam.node_poses().len() - 1;
        let moved = compose_pose(by, slam.front_end_pose());
        let pose = slam.pose();
        assert!((pose.x - moved.x).hypot(pose.y - moved.y) < 1e-9);

        // All of it was laid 0.3 m too far to the right.
        let firm = diagonal_information((0.01, 0.001));
        let most = (0.05, 0.01);
        for index in [0, last] {
            let p = slam.node_poses()[index];
            slam.know_pose(index, Pose2D::new(moved.x - 0.3, p.y, p.yaw), firm, most);
        }
        for p in slam.node_poses() {
            assert!((p.x - moved.x + 0.3).abs() < 0.02, "{p:?}");
        }
        // Nonsense is ignored, and what is forgotten no longer holds it.
        slam.know_pose(99, Pose2D::origin(), firm, most);
        slam.know_pose(0, Pose2D::new(f64::NAN, 0.0, 0.0), firm, most);
        slam.optimize();
        assert!(slam.node_poses().iter().all(|p| p.x.is_finite()));
        slam.forget_known_poses();
        let before = slam.node_poses()[0];
        slam.optimize();
        assert_eq!(slam.node_poses()[0], before);
    }

    #[test]
    fn creates_nodes_and_odometry_edges() {
        let config = LidarGraphSlamConfig {
            node_translation: 0.5,
            ..LidarGraphSlamConfig::default()
        };
        let mut slam = LidarGraphSlam::new(config, Pose2D::origin());
        let mut truth = Pose2D::origin();
        let step = Pose2D::new(0.1, 0.0, 0.0);
        for _ in 0..=20 {
            slam.update(step, &scan_at(truth));
            truth = compose_pose(truth, step);
        }
        let nodes = slam.node_poses();
        assert!(nodes.len() >= 4, "nodes: {}", nodes.len());
        assert_eq!(slam.edges().len(), nodes.len() - 1);
        assert!(slam.loop_closures().is_empty());
    }

    #[test]
    fn a_loop_may_not_correct_more_than_can_have_drifted() {
        let mut slam = LidarGraphSlam::new(LidarGraphSlamConfig::default(), Pose2D::origin());
        let step = Pose2D::new(0.1, 0.0, 0.0);
        let mut truth = Pose2D::origin();
        for _ in 0..=40 {
            slam.update(step, &scan_at(truth));
            truth = compose_pose(truth, step);
        }
        let last = slam.node_poses().len() - 1;
        // 0.3 m, and a tenth of the way of about 4 m.
        assert!(slam.may_have_drifted(0, last, 0.6));
        assert!(!slam.may_have_drifted(0, last, 1.0));
        assert!(!slam.may_have_drifted(last - 1, last, 0.5));
        slam.config.loop_drift_rate = 0.0;
        assert!(slam.may_have_drifted(last - 1, last, 2.5));
    }

    #[test]
    fn a_zero_loop_gap_does_not_match_a_node_with_itself() {
        let config = LidarGraphSlamConfig {
            node_translation: 0.5,
            loop_min_node_gap: 0,
            ..LidarGraphSlamConfig::default()
        };
        let mut slam = LidarGraphSlam::new(config, Pose2D::origin());
        let mut truth = Pose2D::origin();
        let step = Pose2D::new(0.1, 0.0, 0.0);
        for _ in 0..=20 {
            slam.update(step, &scan_at(truth));
            truth = compose_pose(truth, step);
        }
        assert!(slam.node_poses().len() >= 4);
    }

    /// Drives a closed circle with a LiDAR-blind stretch of biased odometry,
    /// calling `each_frame` after every update. Returns the truth and the
    /// number of accepted loop closures.
    fn blind_loop(
        slam: &mut LidarGraphSlam,
        start: Pose2D,
        mut each_frame: impl FnMut(&mut LidarGraphSlam, &LidarGraphSlamUpdate),
    ) -> (Pose2D, usize) {
        // Drive a closed circle of radius 2 m back to the start.
        let steps = 126;
        let blind = 40..55;
        let step = Pose2D::new(0.1, 0.0, 0.1 / 2.0);
        let mut truth = start;
        slam.update(Pose2D::origin(), &scan_at(truth));
        let mut closures = 0;
        for i in 0..steps {
            truth = compose_pose(truth, step);
            if blind.contains(&i) {
                // LiDAR blind: biased odometry alone carries the front end.
                let odom = Pose2D::new(step.x * 1.15, 0.0, step.yaw + 0.003);
                let update = slam.update(odom, &[]);
                each_frame(slam, &update);
                if i + 1 == blind.end {
                    // The front end lost its map, so it cannot snap back.
                    slam.front_end.reset(slam.front_end.pose());
                }
                continue;
            }
            let update = slam.update(step, &scan_at(truth));
            closures += usize::from(update.loop_closure.is_some());
            each_frame(slam, &update);
        }
        (truth, closures)
    }

    fn loop_config() -> LidarGraphSlamConfig {
        LidarGraphSlamConfig {
            node_translation: 0.5,
            loop_min_node_gap: 6,
            ..LidarGraphSlamConfig::default()
        }
    }

    #[test]
    fn closes_a_loop_after_a_blind_odometry_stretch() {
        let start = Pose2D::new(-1.0, -2.5, 0.0);
        let mut slam = LidarGraphSlam::new(loop_config(), start);
        let (truth, closures) = blind_loop(&mut slam, start, |_, _| {});

        let drifted = relative_pose(truth, slam.front_end_pose());
        let corrected = relative_pose(truth, slam.pose());
        assert!(closures >= 1, "no loop closure accepted");
        assert!(
            drifted.x.hypot(drifted.y) > 0.05 && drifted.yaw.abs() > 0.03,
            "front end did not drift: {drifted:?}"
        );
        assert!(
            corrected.x.hypot(corrected.y) < 0.05,
            "loop closure left {:.3} m error",
            corrected.x.hypot(corrected.y)
        );
        assert!(corrected.yaw.abs() < 0.01, "yaw error {}", corrected.yaw);
    }

    /// Drives a ring corridor of 20 m by 12 m once around and 8 m further,
    /// with odometry alone, and wrong, on one stretch. Returns the error of
    /// the final pose \[m\].
    fn ring_corridor(loop_drift_rate: f64) -> f64 {
        let mut walls = polygon(&[(-1.5, -1.5), (21.5, -1.5), (21.5, 13.5), (-1.5, 13.5)]);
        walls.extend(polygon(&[
            (1.5, 1.5),
            (18.5, 1.5),
            (18.5, 10.5),
            (1.5, 10.5),
        ]));
        // Irregular clutter along the walls.
        for i in 0..18 {
            let s = f64::from(i);
            let (x, size) = (0.5 + 1.1 * s + 0.4 * (2.3 * s).sin(), 0.3 + 0.2 * s.sin());
            let y = if i % 3 == 0 { 1.2 } else { -1.3 };
            for y in [y, 12.0 - y] {
                let x = if y > 6.0 { 20.0 - 0.9 * x } else { x };
                walls.extend(polygon(&[(x, y), (x + size, y), (x + size / 2.0, y + 0.3)]));
            }
        }
        let scan = |pose| ranges_to_points(&ray_cast_ranges(pose, &walls, 180, 12.0));

        let config = LidarGraphSlamConfig {
            loop_drift_rate,
            ..LidarGraphSlamConfig::default()
        };
        let mut truth = Pose2D::new(2.0, 0.0, 0.0);
        let mut slam = LidarGraphSlam::new(config, truth);
        slam.update(Pose2D::origin(), &scan(truth));
        let drive = Pose2D::new(0.2, 0.0, 0.0);
        let turn = Pose2D::new(0.0, 0.0, PI / 20.0);
        let legs = [(90, true), (60, true), (100, true), (60, true), (50, false)];
        for (leg, (steps, turns)) in legs.into_iter().enumerate() {
            let turns = if turns { 10 } else { 0 };
            for i in 0..steps + turns {
                let step = if i < steps { drive } else { turn };
                truth = compose_pose(truth, step);
                if leg == 2 && (20..60).contains(&i) {
                    // 8 m driven, 13 m reported.
                    slam.update(Pose2D::new(0.325, 0.0, 0.0), &[]);
                    slam.front_end.reset(slam.front_end.pose());
                } else {
                    slam.update(step, &scan(truth));
                }
            }
        }
        let error = relative_pose(truth, slam.pose());
        error.x.hypot(error.y)
    }

    #[test]
    fn wide_search_closes_a_loop_the_local_search_cannot_reach() {
        let without = ring_corridor(0.0);
        assert!(without > 4.0, "only {without:.2} m of drift");
        let with = ring_corridor(LidarGraphSlamConfig::default().loop_drift_rate);
        assert!(with < 0.1, "{with:.3} m of error left");
    }

    #[test]
    fn deferred_mode_spreads_loop_checks_and_optimization_over_frames() {
        let config = LidarGraphSlamConfig {
            deferred_optimization: true,
            ..loop_config()
        };
        let start = Pose2D::new(-1.0, -2.5, 0.0);
        let mut slam = LidarGraphSlam::new(config, start);
        let (mut busy_frames, mut optimized_in_update, mut closures_in_update) = (0, false, 0);
        let (truth, _) = blind_loop(&mut slam, start, |slam, update| {
            optimized_in_update |= update.optimized;
            closures_in_update += usize::from(update.loop_closure.is_some());
            busy_frames += usize::from(slam.background_step(2));
        });
        while slam.background_step(2) {}

        assert!(!optimized_in_update, "update optimized despite deferral");
        assert_eq!(
            closures_in_update, 0,
            "update verified loops despite deferral"
        );
        assert!(!slam.loop_closures().is_empty(), "no loop closure accepted");
        assert!(busy_frames >= 2, "the work did not spread over frames");
        let corrected = relative_pose(truth, slam.pose());
        assert!(
            corrected.x.hypot(corrected.y) < 0.05,
            "deferred optimization left {:.3} m error",
            corrected.x.hypot(corrected.y)
        );
        assert!(corrected.yaw.abs() < 0.01, "yaw error {}", corrected.yaw);
    }
}
