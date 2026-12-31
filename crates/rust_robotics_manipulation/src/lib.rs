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
//! | Setup Assistant | [`setup::ArmSetup`] |
//! | The program `xacro` | [`xacro`] |
//! | `*_moveit_config` packages | [`moveit`] |
//! | Mesh collision (FCL) | [`mesh::Mesh`] |
//! | Octomap and its updater for point clouds | [`voxels::VoxelMap`] |
//! | OMPL RRTConnect + path simplification | [`planner::RrtConnect`] |
//! | Path constraints (orientation, position) | [`constrained::ConstrainedRrtConnect`] |
//! | Time-optimal trajectory generation | [`time_parameterization::parameterize`] |
//! | Ruckig jerk-limited smoothing | [`time_parameterization::parameterize_smooth`] |
//! | No counterpart: loads that slip or spill | [`load::Load`] |
//! | `computeCartesianPath` | [`cartesian::compute_cartesian_path`] |
//! | MoveIt Servo | [`servo::Servo`], and [`detour::PoseServo`], which plans a way around |
//! | Task Constructor | [`task::Task`], and [`pick_place::PickPlace`] |
//!
//! When a plan fails, [`explain`](explain::explain) says why and what helps,
//! which MoveIt leaves to the user. A [`record::PlanRecord`] keeps such a plan
//! in a file, to look into it elsewhere. [`Task::explain`] and
//! [`record::TaskRecord`] do the same for tasks.

pub mod cartesian;
pub mod collision;
pub mod constrained;
mod convex;
mod dae;
pub mod detour;
pub mod explain;
mod files;
#[doc(hidden)]
pub use files::real_path;
pub mod find;
pub mod ik;
pub mod load;
pub mod mesh;
pub mod mobile;
pub mod moveit;
pub mod moveit_check;
pub mod pick_place;
pub mod planner;
pub mod record;
pub mod robot_model;
pub mod sample_robots;
pub mod servo;
pub mod setup;
mod srdf_fix;
pub mod task;
pub mod task_explain;
pub mod time_parameterization;
pub mod voxels;
pub mod xacro;

pub use collision::{PlanningScene, Shape, WorldObject};
pub use constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
pub use detour::{DetourConfig, PoseServo, Progress};
pub use explain::{
    explain, BrokenConstraint, ExplainConfig, Explanation, Fix, Goal, Problem, Reason,
};
pub use ik::{solve_ik, IkConfig, IkSolution};
pub use load::Load;
pub use mesh::Mesh;
pub use pick_place::{box_grasps, PickPlace, PickPlaceConfig, PickPlacePlan};
pub use planner::{RrtConnect, RrtConnectConfig};
pub use record::{PlanRecord, RecordedGoal, TaskRecord};
pub use robot_model::{KinematicChain, RobotModel};
pub use servo::{Servo, ServoCommand, ServoConfig, ServoStatus, ServoStep};
pub use setup::{ArmSetup, Files, SetupConfig};
pub use task::{
    pick, put, Action, Direction, Gripper, Step, Straight, Target, Task, TaskConfig, TaskPlan,
};
pub use task_explain::{
    Cause, Change, Obstacle, Seen, Sight, TaskExplanation, TaskFix, TaskProblem,
};
pub use time_parameterization::{
    parameterize, parameterize_smooth, JointTrajectory, TimeParameterizationConfig,
};
pub use voxels::{VoxelMap, VoxelMapConfig, Voxels};
