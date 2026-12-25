#![forbid(unsafe_code)]
//! Manipulator motion planning for the RustRobotics workspace.
//!
//! The pieces follow the MoveIt pipeline for one planning group:
//!
//! | MoveIt | here |
//! |---|---|
//! | `RobotModel` from URDF | [`robot_model::RobotModel`] |
//! | `JointModelGroup` (chain) | [`robot_model::KinematicChain`] |
//! | KDL / TRAC-IK kinematics plugin | [`ik::solve_ik`] |
//! | `PlanningScene`, ACM, Setup Assistant collision matrix | [`collision::PlanningScene`] |
//! | Mesh collision (FCL) | [`mesh::Mesh`] |
//! | Octomap and its updater for point clouds | [`voxels::VoxelMap`] |
//! | OMPL RRTConnect + path simplification | [`planner::RrtConnect`] |
//! | Path constraints (orientation, position) | [`constrained::ConstrainedRrtConnect`] |
//! | Time-optimal trajectory generation | [`time_parameterization::parameterize`] |
//! | Ruckig jerk-limited smoothing | [`time_parameterization::parameterize_smooth`] |
//! | `computeCartesianPath` | [`cartesian::compute_cartesian_path`] |
//! | MoveIt Servo | [`servo::Servo`] |
//! | Task Constructor | [`task::Task`], and [`pick_place::PickPlace`] |

pub mod cartesian;
pub mod collision;
pub mod constrained;
mod convex;
pub mod ik;
pub mod mesh;
pub mod pick_place;
pub mod planner;
pub mod robot_model;
pub mod sample_robots;
pub mod servo;
pub mod task;
pub mod time_parameterization;
pub mod voxels;

pub use collision::{PlanningScene, Shape, WorldObject};
pub use constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
pub use ik::{solve_ik, IkConfig, IkSolution};
pub use mesh::Mesh;
pub use pick_place::{box_grasps, PickPlace, PickPlaceConfig, PickPlacePlan};
pub use planner::{RrtConnect, RrtConnectConfig};
pub use robot_model::{KinematicChain, RobotModel};
pub use servo::{Servo, ServoCommand, ServoConfig, ServoStatus, ServoStep};
pub use task::{
    pick, put, Action, Direction, Gripper, Step, Straight, Target, Task, TaskConfig, TaskPlan,
};
pub use time_parameterization::{
    parameterize, parameterize_smooth, JointTrajectory, TimeParameterizationConfig,
};
pub use voxels::{VoxelMap, VoxelMapConfig, Voxels};
