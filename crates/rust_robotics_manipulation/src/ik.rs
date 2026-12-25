//! Inverse kinematics: Levenberg-Marquardt damped least squares with
//! random restarts.
//!
//! Each attempt runs damped least squares from a seed, adapting the damping
//! like Levenberg-Marquardt (shrink after an improving step, grow and retry
//! after a worsening one) and clamping to joint limits. If an attempt stalls
//! in a local minimum, the next one starts from a random configuration
//! within the limits; this restart strategy is what lets TRAC-IK solve far
//! more targets than plain KDL Newton-Raphson.

use nalgebra::{DMatrix, Isometry3, Matrix6, Vector3, Vector6};
use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::robot_model::{Frame, KinematicChain};

/// Parameters of [`solve_ik`].
#[derive(Debug, Clone, PartialEq)]
pub struct IkConfig {
    /// Accept when the position error is below this \[m\].
    pub position_tolerance: f64,
    /// Accept when the orientation error is below this \[rad\].
    pub orientation_tolerance: f64,
    /// Ignore orientation (position-only IK).
    pub position_only: bool,
    /// Iterations per attempt.
    pub max_iterations: usize,
    /// Attempts from random seeds after the first one fails.
    pub max_restarts: usize,
    /// Largest joint step per iteration (norm) \[rad\].
    pub max_step: f64,
    /// Seed of the restart sampler, so results are reproducible.
    pub seed: u64,
}

/// An attempt ends as stuck when this many iterations have not brought the
/// squared error down to this fraction. Those that succeed take some 20 in
/// all, while one held up by the joint limits would creep on to the last.
const STUCK: (usize, f64) = (10, 0.9);

impl Default for IkConfig {
    fn default() -> Self {
        Self {
            position_tolerance: 1e-5,
            orientation_tolerance: 1e-4,
            position_only: false,
            max_iterations: 150,
            max_restarts: 30,
            max_step: 0.5,
            seed: 0,
        }
    }
}

/// Result of a successful [`solve_ik`].
#[derive(Debug, Clone, PartialEq)]
pub struct IkSolution {
    pub q: Vec<f64>,
    pub position_error: f64,
    pub orientation_error: f64,
    /// Iterations summed over all attempts.
    pub iterations: usize,
    /// Random restarts used (0 when the seed converged).
    pub restarts: usize,
}

/// Pose error `[dp; dw]` from `current` to `target`, in the base frame.
pub fn pose_error(current: &Isometry3<f64>, target: &Isometry3<f64>) -> Vector6<f64> {
    let dp = target.translation.vector - current.translation.vector;
    let dw = (target.rotation * current.rotation.inverse()).scaled_axis();
    Vector6::new(dp.x, dp.y, dp.z, dw.x, dw.y, dw.z)
}

/// Solve for joint values placing the tool at `target`, starting from
/// `seed`, while honouring joint limits. `accept` can reject solutions
/// (e.g. in collision), in which case the search continues with restarts.
pub fn solve_ik_filtered(
    chain: &KinematicChain,
    target: &Isometry3<f64>,
    seed: &[f64],
    config: &IkConfig,
    mut accept: impl FnMut(&[f64]) -> bool,
) -> RoboticsResult<IkSolution> {
    if seed.len() != chain.dof() {
        return Err(RoboticsError::InvalidParameter(format!(
            "seed has {} values for a {}-DOF chain",
            seed.len(),
            chain.dof()
        )));
    }
    let mut rng = StdRng::seed_from_u64(config.seed);
    let mut start = seed.to_vec();
    chain.clamp_to_limits(&mut start);
    let mut iterations = 0;
    let mut best_error = f64::INFINITY;
    for attempt in 0..=config.max_restarts {
        if attempt > 0 {
            start = chain.random_state(&mut rng);
        }
        let (q, used, pos_err, rot_err) = descend(chain, target, start.clone(), config);
        iterations += used;
        best_error = best_error.min(pos_err + rot_err);
        let rot_ok = config.position_only || rot_err <= config.orientation_tolerance;
        if pos_err <= config.position_tolerance && rot_ok && accept(&q) {
            return Ok(IkSolution {
                q,
                position_error: pos_err,
                orientation_error: rot_err,
                iterations,
                restarts: attempt,
            });
        }
    }
    Err(RoboticsError::PlanningError(format!(
        "IK failed after {} attempts (best error {best_error:.2e})",
        config.max_restarts + 1
    )))
}

/// The state whose tool pose is nearest to `target` among those that descending
/// from several states leads to, even if that is far from it.
pub(crate) fn nearest_state(
    chain: &KinematicChain,
    target: &Isometry3<f64>,
    seed: &[f64],
    config: &IkConfig,
) -> Vec<f64> {
    let mut rng = StdRng::seed_from_u64(config.seed);
    let mut start = seed.to_vec();
    chain.clamp_to_limits(&mut start);
    let mut best = (start.clone(), f64::INFINITY);
    for _ in 0..=config.max_restarts {
        // At the edge of what can be reached it only creeps on.
        let (mut q, mut before) = (start, f64::INFINITY);
        for _ in 0..50 {
            let (next, _, position, rotation) = descend(chain, target, q, config);
            q = next;
            let error = position + if config.position_only { 0.0 } else { rotation };
            if error < best.1 {
                best = (q.clone(), error);
            }
            if error > before - 1e-7 {
                break;
            }
            before = error;
        }
        start = chain.random_state(&mut rng);
    }
    best.0
}

/// [`solve_ik_filtered`] accepting any solution.
pub fn solve_ik(
    chain: &KinematicChain,
    target: &Isometry3<f64>,
    seed: &[f64],
    config: &IkConfig,
) -> RoboticsResult<IkSolution> {
    solve_ik_filtered(chain, target, seed, config, |_| true)
}

/// The error at `q`, and where the tool centre point is. Leaves the frames of
/// the links in `frames`.
fn weighted_error(
    chain: &KinematicChain,
    q: &[f64],
    target: &Isometry3<f64>,
    position_only: bool,
    frames: &mut Vec<Frame>,
) -> (Vector6<f64>, Vector3<f64>) {
    chain.frames(q, frames);
    let pose = chain.tool_pose(frames);
    let mut e = pose_error(&pose, target);
    if position_only {
        e.fixed_rows_mut::<3>(3).fill(0.0);
    }
    (e, pose.translation.vector)
}

/// One damped-least-squares descent. Returns the final configuration,
/// iterations used, and position / orientation errors.
fn descend(
    chain: &KinematicChain,
    target: &Isometry3<f64>,
    mut q: Vec<f64>,
    config: &IkConfig,
) -> (Vec<f64>, usize, f64, f64) {
    let links = chain.link_names().len();
    let (mut frames, mut frames_new) = (Vec::with_capacity(links), Vec::with_capacity(links));
    let mut columns: Vec<Vector6<f64>> = Vec::with_capacity(q.len());
    let mut candidate = q.clone();
    let mut dq = q.clone();
    let (mut e, mut tip) = weighted_error(chain, &q, target, config.position_only, &mut frames);
    let mut cost = e.norm_squared();
    let mut lambda = 1e-2;
    let mut used = 0;
    let mut before = cost;
    for _ in 0..config.max_iterations {
        used += 1;
        let pos = e.fixed_rows::<3>(0).norm();
        let rot = e.fixed_rows::<3>(3).norm();
        if pos <= config.position_tolerance
            && (config.position_only || rot <= config.orientation_tolerance)
        {
            break;
        }
        if used % STUCK.0 == 0 {
            if cost > STUCK.1 * before {
                break;
            }
            before = cost;
        }
        columns.clear();
        columns.extend(chain.jacobian_columns(&frames, tip));
        if config.position_only {
            for column in &mut columns {
                column.fixed_rows_mut::<3>(3).fill(0.0);
            }
        }
        let mut jjt = Matrix6::zeros();
        for column in &columns {
            jjt.ger(1.0, column, column, 1.0);
        }
        let mut improved = false;
        for _ in 0..8 {
            let damped = jjt + Matrix6::identity() * (lambda * lambda);
            let Some(solved) = damped.cholesky().map(|c| c.solve(&e)) else {
                lambda *= 10.0;
                continue;
            };
            for (d, column) in dq.iter_mut().zip(&columns) {
                *d = column.dot(&solved);
            }
            let norm = dq.iter().map(|d| d * d).sum::<f64>().sqrt();
            let shorter = if norm > config.max_step {
                config.max_step / norm
            } else {
                1.0
            };
            for ((c, v), d) in candidate.iter_mut().zip(&q).zip(&dq) {
                *c = v + d * shorter;
            }
            chain.clamp_to_limits(&mut candidate);
            let (e_new, tip_new) = weighted_error(
                chain,
                &candidate,
                target,
                config.position_only,
                &mut frames_new,
            );
            let cost_new = e_new.norm_squared();
            if cost_new < cost {
                std::mem::swap(&mut q, &mut candidate);
                std::mem::swap(&mut frames, &mut frames_new);
                (e, tip) = (e_new, tip_new);
                cost = cost_new;
                lambda = (lambda * 0.3).max(1e-9);
                improved = true;
                break;
            }
            lambda = (lambda * 10.0).min(1e3);
        }
        if !improved {
            break;
        }
    }
    let pos = e.fixed_rows::<3>(0).norm();
    let rot = if config.position_only {
        pose_error(&chain.forward_kinematics(&q), target)
            .fixed_rows::<3>(3)
            .norm()
    } else {
        e.fixed_rows::<3>(3).norm()
    };
    (q, used, pos, rot)
}

/// Manipulability `sqrt(det(J J^T))` of the position rows (Yoshikawa).
/// Near zero at singular configurations.
pub fn manipulability(chain: &KinematicChain, q: &[f64]) -> f64 {
    let jacobian = chain.jacobian(q);
    let linear: DMatrix<f64> =
        DMatrix::from_iterator(3, chain.dof(), jacobian.fixed_rows::<3>(0).iter().copied());
    let jjt = &linear * linear.transpose();
    jjt.determinant().max(0.0).sqrt()
}

/// Rotate `pose` about its own z axis by `angle` (to try symmetric grasps).
pub fn rotate_about_z(pose: &Isometry3<f64>, angle: f64) -> Isometry3<f64> {
    pose * Isometry3::rotation(Vector3::z() * angle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robot_model::tests::PLANAR_2R;
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF as ARM6;
    use nalgebra::{Translation3, UnitQuaternion};
    use rand::Rng;

    #[test]
    fn planar_position_only() {
        let chain = RobotModel::from_urdf_str(PLANAR_2R)
            .unwrap()
            .chain("world", "tool")
            .unwrap();
        let target = Isometry3::translation(0.5, 1.0, 0.0);
        let config = IkConfig {
            position_only: true,
            ..IkConfig::default()
        };
        let solution = solve_ik(&chain, &target, &[0.1, 0.1], &config).unwrap();
        let p = chain.forward_kinematics(&solution.q).translation.vector;
        assert!((p - target.translation.vector).norm() < 1e-5);
    }

    #[test]
    fn unreachable_target_fails() {
        let chain = RobotModel::from_urdf_str(PLANAR_2R)
            .unwrap()
            .chain("world", "tool")
            .unwrap();
        let config = IkConfig {
            position_only: true,
            max_restarts: 3,
            ..IkConfig::default()
        };
        assert!(solve_ik(
            &chain,
            &Isometry3::translation(3.0, 0.0, 0.0),
            &[0.0, 0.0],
            &config
        )
        .is_err());
    }

    #[test]
    fn six_dof_round_trip_on_random_targets() {
        let chain = RobotModel::from_urdf_str(ARM6)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        let mut rng = StdRng::seed_from_u64(7);
        let mut solved = 0;
        let trials = 40;
        for k in 0..trials {
            let q_true: Vec<f64> = chain
                .joints()
                .iter()
                .map(|j| rng.random_range(j.lower * 0.8..j.upper * 0.8))
                .collect();
            let target = chain.forward_kinematics(&q_true);
            let config = IkConfig {
                seed: k,
                ..IkConfig::default()
            };
            if let Ok(solution) = solve_ik(&chain, &target, &[0.0; 6], &config) {
                let reached = chain.forward_kinematics(&solution.q);
                let e = pose_error(&reached, &target);
                assert!(e.fixed_rows::<3>(0).norm() < 1e-5);
                assert!(e.fixed_rows::<3>(3).norm() < 1e-4);
                assert!(chain.within_limits(&solution.q));
                solved += 1;
            }
        }
        assert_eq!(solved, trials, "every reachable target should be solved");
    }

    #[test]
    fn filter_forces_other_branch() {
        let chain = RobotModel::from_urdf_str(PLANAR_2R)
            .unwrap()
            .chain("world", "tool")
            .unwrap();
        let target =
            Isometry3::from_parts(Translation3::new(0.8, 0.6, 0.0), UnitQuaternion::identity());
        let config = IkConfig {
            position_only: true,
            ..IkConfig::default()
        };
        // Elbow-down only (q2 < 0).
        let solution =
            solve_ik_filtered(&chain, &target, &[0.0, 0.5], &config, |q| q[1] < 0.0).unwrap();
        assert!(solution.q[1] < 0.0);
        let p = chain.forward_kinematics(&solution.q).translation.vector;
        assert!((p - target.translation.vector).norm() < 1e-5);
    }

    #[test]
    fn manipulability_vanishes_when_stretched() {
        let chain = RobotModel::from_urdf_str(ARM6)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        let stretched = manipulability(&chain, &[0.0; 6]);
        let bent = manipulability(&chain, &[0.0, 0.5, 1.0, 0.0, 0.5, 0.0]);
        assert!(stretched < 1e-9, "{stretched}");
        assert!(bent > 1e-3, "{bent}");
    }
}
