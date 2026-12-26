//! Straight-line tool motions, like MoveIt's `computeCartesianPath`.
//!
//! The tool pose is interpolated from the current pose through each
//! waypoint (linear in position, spherical-linear in orientation) in steps
//! of at most `eef_step`. Each step is solved with IK seeded by the previous
//! solution. The path is cut short at the first step that fails IK, is in
//! collision, or jumps in joint space, and the fraction achieved is
//! reported.

use nalgebra::Isometry3;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::PlanningScene;
use crate::ik::{solve_ik, IkConfig};

/// Parameters of [`compute_cartesian_path`].
#[derive(Debug, Clone, PartialEq)]
pub struct CartesianConfig {
    /// Largest tool translation between consecutive states \[m\].
    pub eef_step: f64,
    /// Largest tool rotation between consecutive states \[rad\].
    pub max_rotation_step: f64,
    /// Reject a step whose largest joint change exceeds this \[rad\]
    /// (absolute jump threshold). Zero disables the check.
    pub jump_threshold: f64,
    /// Also reject steps whose joint change exceeds this multiple of the
    /// mean step so far (MoveIt's relative jump threshold). Zero disables.
    pub relative_jump_threshold: f64,
    pub ik: IkConfig,
}

impl Default for CartesianConfig {
    fn default() -> Self {
        Self {
            eef_step: 0.005,
            max_rotation_step: 0.02,
            jump_threshold: 0.2,
            relative_jump_threshold: 10.0,
            ik: IkConfig {
                // Seeded from the neighbour: no restarts, so the solution
                // stays on the same IK branch.
                max_restarts: 0,
                ..IkConfig::default()
            },
        }
    }
}

/// Result of [`compute_cartesian_path`].
#[derive(Debug, Clone, PartialEq)]
pub struct CartesianPath {
    /// Joint states, starting with `start`.
    pub states: Vec<Vec<f64>>,
    /// Fraction of the requested path achieved, in `[0, 1]`.
    pub fraction: f64,
    /// Why the path stopped early, if it did.
    pub stopped_because: Option<String>,
}

/// Follow straight tool-space segments from `start` through `waypoints`.
pub fn compute_cartesian_path(
    scene: &PlanningScene,
    start: &[f64],
    waypoints: &[Isometry3<f64>],
    config: &CartesianConfig,
) -> RoboticsResult<CartesianPath> {
    let chain = scene.chain();
    if start.len() != chain.dof() {
        return Err(RoboticsError::InvalidParameter(format!(
            "start has {} values for a {}-DOF chain",
            start.len(),
            chain.dof()
        )));
    }
    if !(config.eef_step > 0.0 && config.max_rotation_step > 0.0) {
        return Err(RoboticsError::InvalidParameter(
            "eef_step and max_rotation_step must be positive".to_string(),
        ));
    }
    if !scene.is_state_valid(start) {
        return Err(RoboticsError::PlanningError(
            "start state is invalid".to_string(),
        ));
    }

    // Interpolated tool poses.
    let mut poses = Vec::new();
    let mut from = chain.forward_kinematics(start);
    for target in waypoints {
        let distance = (target.translation.vector - from.translation.vector).norm();
        let angle = from.rotation.angle_to(&target.rotation);
        let steps = (distance / config.eef_step)
            .max(angle / config.max_rotation_step)
            .ceil()
            .max(1.0) as usize;
        for k in 1..=steps {
            poses.push(from.lerp_slerp(target, k as f64 / steps as f64));
        }
        from = *target;
    }

    let mut states = vec![start.to_vec()];
    let mut total_jump = 0.0;
    let mut stopped_because = None;
    for (i, pose) in poses.iter().enumerate() {
        let previous = states.last().expect("states start non-empty");
        let solution = match solve_ik(chain, pose, previous, &config.ik) {
            Ok(solution) => solution.q,
            Err(_) => {
                stopped_because = Some(format!("IK failed at step {}", i + 1));
                break;
            }
        };
        let jump = solution
            .iter()
            .zip(previous)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        if config.jump_threshold > 0.0 && jump > config.jump_threshold {
            stopped_because = Some(format!("joint jump of {jump:.3} rad at step {}", i + 1));
            break;
        }
        let mean = if i > 0 { total_jump / i as f64 } else { 0.0 };
        if config.relative_jump_threshold > 0.0
            && i >= 5
            && mean > 0.0
            && jump > config.relative_jump_threshold * mean
        {
            stopped_because = Some(format!(
                "joint jump of {jump:.3} rad ({:.1}x the mean) at step {}",
                jump / mean,
                i + 1
            ));
            break;
        }
        if !scene.is_state_valid(&solution) {
            stopped_because = Some(format!("collision at step {}", i + 1));
            break;
        }
        total_jump += jump;
        states.push(solution);
    }
    let fraction = if poses.is_empty() {
        1.0
    } else {
        (states.len() - 1) as f64 / poses.len() as f64
    };
    Ok(CartesianPath {
        states,
        fraction,
        stopped_because,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;
    use nalgebra::{Translation3, Vector3};

    fn scene() -> PlanningScene {
        let chain = RobotModel::from_urdf_str(ARM6_URDF)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        PlanningScene::new(chain)
    }

    const READY: [f64; 6] = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];

    #[test]
    fn straight_descent_keeps_orientation() {
        let scene = scene();
        let start_pose = scene.chain().forward_kinematics(&READY);
        let goal = Translation3::new(0.0, 0.0, -0.15) * start_pose;
        let path =
            compute_cartesian_path(&scene, &READY, &[goal], &CartesianConfig::default()).unwrap();
        assert_eq!(path.fraction, 1.0, "{:?}", path.stopped_because);
        for q in &path.states {
            let pose = scene.chain().forward_kinematics(q);
            let p = pose.translation.vector;
            let s = start_pose.translation.vector;
            // On the vertical line through the start.
            assert!((p.x - s.x).abs() < 1e-4 && (p.y - s.y).abs() < 1e-4);
            assert!(pose.rotation.angle_to(&start_pose.rotation) < 1e-3);
        }
        let end = scene
            .chain()
            .forward_kinematics(path.states.last().unwrap());
        assert!((end.translation.vector - goal.translation.vector).norm() < 1e-4);
    }

    #[test]
    fn stops_at_obstacle() {
        let mut scene = scene();
        let start_pose = scene.chain().forward_kinematics(&READY);
        let below = start_pose.translation.vector - Vector3::new(0.0, 0.0, 0.2);
        scene.add_object(WorldObject::new(
            "block",
            Shape::Box {
                half_extents: Vector3::new(0.1, 0.1, 0.02),
            },
            Isometry3::translation(below.x, below.y, below.z),
        ));
        let goal = Translation3::new(0.0, 0.0, -0.3) * start_pose;
        let path =
            compute_cartesian_path(&scene, &READY, &[goal], &CartesianConfig::default()).unwrap();
        assert!(
            path.fraction > 0.2 && path.fraction < 0.8,
            "{}",
            path.fraction
        );
        assert!(path.stopped_because.unwrap().contains("collision"));
    }

    #[test]
    fn unreachable_waypoint_gives_partial_fraction() {
        let scene = scene();
        let start_pose = scene.chain().forward_kinematics(&READY);
        let far = Translation3::new(2.0, 0.0, 0.0) * start_pose;
        let path =
            compute_cartesian_path(&scene, &READY, &[far], &CartesianConfig::default()).unwrap();
        assert!(path.fraction < 1.0);
        assert!(path.stopped_because.is_some());
    }
}
