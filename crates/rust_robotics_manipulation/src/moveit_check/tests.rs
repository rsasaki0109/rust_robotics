use super::*;
use crate::sample_robots::arm6_with_fingers;

const SRDF: &str = r#"<robot name="a">
  <group name="arm"><chain base_link="base_link" tip_link="tool0"/></group>
</robot>"#;
const KINEMATICS: &str = "\
# The solver.
arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.05  # s
";
const OMPL: &str = "\
planning_plugins:
  - ompl_interface/OMPLPlanner
request_adapters:
  - default_planning_request_adapters/ValidateWorkspaceBounds
response_adapters:
  - default_planning_response_adapters/AddTimeOptimalParameterization
planner_configs:
  Quick:
    type: geometric::RRTConnect
    range: 0.0
arm:
  planner_configs:
    - Quick
";
const NAMES: [&str; 6] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow",
    "wrist_1",
    "wrist_2",
    "wrist_3",
];

fn listed() -> String {
    NAMES.map(|name| format!("      - {name}\n")).concat()
}

fn limits() -> String {
    let each = NAMES.map(|name| {
        format!(
            "  {name}:\n    has_velocity_limits: true\n    max_velocity: 1.5\n    has_acceleration_limits: true\n    max_acceleration: 3.0\n"
        )
    });
    format!("joint_limits:\n{}", each.concat())
}

fn moveit() -> String {
    format!(
        "moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager
trajectory_execution:
  allowed_start_tolerance: 0.01
moveit_simple_controller_manager:
  controller_names: [arm_controller]
  arm_controller:
    action_ns: follow_joint_trajectory
    type: FollowJointTrajectory
    default: true
    joints:
{}",
        listed()
    )
}

fn ros2() -> String {
    format!(
        "controller_manager:
  ros__parameters:
    update_rate: 100
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController
arm_controller:
  ros__parameters:
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    constraints:
      goal_time: 0.5
    joints:
{}",
        listed()
    )
}

/// All files, with one text replaced by another.
fn config(part: Part, from: &str, to: &str) -> Config {
    let all = [
        (Part::Kinematics, KINEMATICS.to_owned()),
        (Part::JointLimits, limits()),
        (Part::Ompl, OMPL.to_owned()),
        (Part::MoveItControllers, moveit()),
        (Part::Ros2Controllers, ros2()),
    ];
    let files = all.map(|(which, mut text)| {
        if which == part {
            assert!(text.contains(from), "{from} in {text}");
            text = text.replacen(from, to, 1);
        }
        ConfigFile {
            part: which,
            path: which.name().into(),
            in_package: which.name().into(),
            text,
        }
    });
    Config {
        files: ConfigFiles::new(files.to_vec()),
        model: RobotModel::from_urdf_str(&arm6_with_fingers()).unwrap(),
        srdf: Srdf::parse(SRDF).unwrap(),
    }
}

/// That it is found, and that the file is as it was with its fix.
fn is_put_right(part: Part, right: &str, wrong: &str, severity: Severity, what: &str) {
    let config = config(part, right, wrong);
    let found = config.check().findings;
    let one = found.iter().find(|f| f.to_string().contains(what));
    let one = one.unwrap_or_else(|| panic!("{found:?} with {wrong}"));
    assert_eq!((one.part, one.severity), (part, severity), "{one}");
    let corrected = config.correct();
    assert_eq!(corrected.check.findings, [], "{wrong}");
    let good = self::config(part, "", "");
    let text = |files: &ConfigFiles| files.get(part).unwrap().text.clone();
    assert_eq!(text(&corrected.files), text(&good.files));
}

/// That it is found and left to be done by hand.
fn is_left(part: Part, right: &str, wrong: &str, severity: Severity, what: &str) {
    let config = config(part, right, wrong);
    let found = config.check().findings;
    let one = found.iter().find(|f| f.to_string().contains(what));
    let one = one.unwrap_or_else(|| panic!("{found:?} with {wrong}"));
    assert_eq!(one.severity, severity, "{one}");
    assert_eq!(config.correct().files, config.files, "{wrong}");
}

use Part::*;
use Severity::{Error, Warning};

#[test]
fn nothing_is_wrong_with_good_files() {
    assert_eq!(config(Kinematics, "", "").check().findings, []);
}

#[test]
fn what_leaves_no_doubt_is_put_right() {
    for (part, right, wrong, severity, what) in [
        (
            Kinematics,
            "\narm:",
            "\narn:",
            Error,
            "no group of this name",
        ),
        (
            Kinematics,
            "KDLKinematicsPlugin",
            "KDLKinematicPlugin",
            Error,
            "no plugin",
        ),
        (Kinematics, "timeout", "timout", Warning, "nothing reads"),
        (
            Kinematics,
            "0.05 ",
            "\"0.05\" ",
            Error,
            "a number with a point",
        ),
        (JointLimits, "elbow", "elbw", Warning, "no such joint"),
        (
            JointLimits,
            "max_velocity",
            "max_velocty",
            Warning,
            "nothing reads",
        ),
        (JointLimits, "1.5", "\"1.5\"", Error, "move_group ends"),
        (
            JointLimits,
            "has_velocity_limits: true",
            "has_velocity_limits: 1",
            Error,
            "true or false",
        ),
        (
            JointLimits,
            "    has_velocity_limits: true\n",
            "",
            Warning,
            "no effect without",
        ),
        (
            JointLimits,
            "joint_limits:",
            "joint_limit:",
            Error,
            "is missing",
        ),
        (Ompl, "OMPLPlanner", "OMPLPlaner", Error, "no plugin"),
        (
            Ompl,
            "ValidateWorkspaceBounds",
            "ValidateWorkspaceBound",
            Error,
            "no plugin",
        ),
        (
            Ompl,
            "response_adapters",
            "response_adapter",
            Error,
            "is missing",
        ),
        (Ompl, "RRTConnect", "RRTConect", Warning, "no planner"),
        (Ompl, "range", "rnge", Warning, "nothing reads this name"),
        (
            Ompl,
            "    - Quick",
            "    - Quik",
            Warning,
            "there is no Quik",
        ),
        (Ompl, "\narm:", "\narmm:", Warning, "no group of this name"),
        (
            MoveItControllers,
            "controller_names",
            "controler_names",
            Error,
            "moves nothing",
        ),
        (
            MoveItControllers,
            "[arm_controller]",
            "[arm_controler]",
            Error,
            "nothing is said",
        ),
        (
            MoveItControllers,
            ": follow_joint_trajectory",
            ": follow_joint_trajectories",
            Error,
            "calls it",
        ),
        (
            MoveItControllers,
            "FollowJointTrajectory",
            "FollowJointTrajectry",
            Error,
            "takes a",
        ),
        (
            MoveItControllers,
            "default: true",
            "default: \"true\"",
            Error,
            "does not use",
        ),
        (
            MoveItControllers,
            "- wrist_3",
            "- wrist3",
            Error,
            "no joint wrist3",
        ),
        (
            MoveItControllers,
            "start_tolerance: 0.01",
            "start_tolerence: 0.01",
            Warning,
            "nothing reads",
        ),
        (
            Ros2Controllers,
            "update_rate: 100",
            "update_rate: 100.0",
            Error,
            "without a point",
        ),
        (
            Ros2Controllers,
            "\narm_controller:",
            "\narm_controler:",
            Error,
            "no joints of its own",
        ),
        (
            Ros2Controllers,
            "    arm_controller:",
            "    arm_dontroller:",
            Error,
            "no joints of its own",
        ),
        (
            Ros2Controllers,
            "ros__parameters",
            "ros_parameters",
            Error,
            "cannot read",
        ),
        (
            Ros2Controllers,
            "JointTrajectoryController",
            "JointTrajectoryControler",
            Error,
            "no plugin",
        ),
        (
            Ros2Controllers,
            "[position]",
            "[positon]",
            Error,
            "no interface",
        ),
        (
            Ros2Controllers,
            "goal_time",
            "goal_tme",
            Warning,
            "no such setting",
        ),
        (
            Ros2Controllers,
            "command_interfaces",
            "command_interface",
            Error,
            "is missing",
        ),
        (Ros2Controllers, "- elbow", "- elbo", Error, "no joint elbo"),
    ] {
        is_put_right(part, right, wrong, severity, what);
    }
}

#[test]
fn whole_numbers_get_a_point() {
    let config = config(JointLimits, "1.5", "2");
    let corrected = config.correct();
    let text = &corrected.files.get(JointLimits).unwrap().text;
    assert!(text.contains("max_velocity: 2.0\n"), "{text}");
    assert_eq!(
        corrected.changes[0].to_string(),
        "joint_limits.shoulder_pan.max_velocity: 2 -> 2.0"
    );
    assert_eq!(corrected.changes[0].line, 4);
}

#[test]
fn a_misspelt_name_with_a_whole_number_is_put_right_at_once() {
    let corrected = config(JointLimits, "max_velocity: 1.5", "max_velocty: 2").correct();
    let text = &corrected.files.get(JointLimits).unwrap().text;
    assert!(text.contains("max_velocity: 2.0\n"), "{text}");
    assert_eq!(corrected.check.findings, []);
}

#[test]
fn what_leaves_a_doubt_is_left() {
    for (part, right, wrong, severity, what) in [
        (JointLimits, "has_acceleration_limits: true", "has_acceleration_limits: false", Error, "no limit on the acceleration for shoulder_pan"),
        (JointLimits, "max_acceleration: 3.0", "max_acceleration: 0.0", Error, "above 0"),
        (JointLimits, "1.5", "fast", Error, "a number with a point"),
        (JointLimits, "1.5", "", Error, "has no value"),
        (JointLimits, "joint_limits:", "joint_limits:\n\tx: 1", Error, "no YAML"),
        (MoveItControllers, "      - wrist_3\n", "", Error, "no controller moves wrist_3"),
        (MoveItControllers, "      - wrist_3\n", "", Error, "refuses motions without it"),
        (Ros2Controllers, "      - wrist_3\n", "", Error, "does not have wrist_3"),
        (Ros2Controllers, "    arm_controller:\n      type: joint_trajectory_controller/JointTrajectoryController\n", "", Error, "does not have it with a type"),
        (Kinematics, "  kinematics_solver_t", "  kinematics_solver_attempts: 3\n  kinematics_solver_t", Warning, "any more"),
        (Ompl, "planning_plugins:\n  - ompl_interface/OMPLPlanner\n", "", Error, "no planning_plugins"),
        (Ompl, "\narm:", "\nleft:\n  planner_configs: [Quick]\narm:", Warning, "only arm"),
    ] {
        is_left(part, right, wrong, severity, what);
    }
}

#[test]
fn a_number_that_does_harm_is_not_put_in_force() {
    for share in ["1", "1.0"] {
        let line = format!("\narm:\n  longest_valid_segment_fraction: {share}");
        is_left(Ompl, "\narm:", &line, Warning, "far below 1");
    }
}

#[test]
fn which_of_two_names_is_right_is_not_guessed() {
    let mut config = config(Ros2Controllers, "\narm_controller:", "\narm_controler:");
    config.files.files.retain(|f| f.part != MoveItControllers);
    assert_eq!(config.check().count(Error), 1);
    assert_eq!(config.correct().files, config.files);
}

#[test]
fn settings_from_before_jazzy_are_renewed() {
    let old = "\
planning_plugin: ompl_interface/OMPLPlanner
request_adapters: >-
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/FixWorkspaceBounds
  default_planner_request_adapters/FixStartStatePathConstraints

# As fast as it goes.
";
    let (head, _) = OMPL.split_once("planner_configs:").unwrap();
    let config = config(Ompl, head, old);
    assert_eq!(config.check().count(Error), 2);
    let corrected = config.correct();
    let text = &corrected.files.get(Ompl).unwrap().text;
    let new = "\
planning_plugins: [ompl_interface/OMPLPlanner]
request_adapters:
  - default_planning_request_adapters/ValidateWorkspaceBounds
response_adapters:
  - default_planning_response_adapters/AddTimeOptimalParameterization
  - default_planning_response_adapters/ValidateSolution
  - default_planning_response_adapters/DisplayMotionPath

# As fast as it goes.
planner_configs:
";
    assert!(text.starts_with(new), "{text}");
    assert_eq!(corrected.check.findings, []);
}

#[test]
fn a_launch_file_can_have_the_rest() {
    let part = "planning_plugins:\n  - ompl_interface/OMPLPlanner\n";
    let mut config = config(Ompl, part, "");
    config.files.launch = "'planning_plugins': ['ompl_interface/OMPLPlanner']".into();
    assert_eq!(config.check().findings, []);
    config.files.launch = "'planning_plugin': 'ompl_interface/OMPLPlanner'".into();
    let found = config.check().findings;
    assert!(found[0].what.contains("before ROS 2 Jazzy"), "{found:?}");
}

#[test]
fn letters_of_all_kinds_stay_in_their_place() {
    let config = config(Kinematics, "# The solver.", "# Löser für den Arm: 腕");
    assert_eq!(config.check().findings, []);
    let mut wrong = config.clone();
    let text = &mut wrong.files.files[0].text;
    *text = text.replace("timeout", "timout");
    assert_eq!(wrong.correct().files, config.files);
}

#[test]
fn settings_can_be_written_in_one_line() {
    let line = "elbow: {has_velocity_limits: true, max_velocity: 1, has_acceleration_limits: true, max_acceleration: 3.0}";
    let block = "elbow:\n    has_velocity_limits: true\n    max_velocity: 1.5\n    has_acceleration_limits: true\n    max_acceleration: 3.0";
    let config = config(JointLimits, block, line);
    let corrected = config.correct();
    let text = &corrected.files.get(JointLimits).unwrap().text;
    assert!(
        text.contains(&line.replace("velocity: 1,", "velocity: 1.0,")),
        "{text}"
    );
    let missing = line.replace("has_velocity_limits: true, ", "");
    let config = self::config(JointLimits, block, &missing);
    let corrected = config.correct();
    let text = &corrected.files.get(JointLimits).unwrap().text;
    let wanted = "elbow: {has_velocity_limits: true, max_velocity: 1.0, ";
    assert!(text.contains(wanted), "{text}");
}

#[test]
fn broken_files_do_no_harm() {
    // Whatever is cut off or in the wrong place.
    for part in [
        Kinematics,
        JointLimits,
        Ompl,
        MoveItControllers,
        Ros2Controllers,
    ] {
        let whole = config(part, "", "").files.get(part).unwrap().text.clone();
        for end in 0..whole.len() {
            let mut config = config(part, "", "");
            let file = config
                .files
                .files
                .iter_mut()
                .find(|f| f.part == part)
                .unwrap();
            file.text.truncate(end);
            let before = config.check();
            let after = config.correct();
            assert!(after.check.count(Error) <= before.count(Error));
        }
    }
}
