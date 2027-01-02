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
    Config::new(
        ConfigFiles::new(files.to_vec()),
        RobotModel::from_urdf_str(&arm6_with_fingers()).unwrap(),
        Srdf::parse(SRDF).unwrap(),
    )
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

const OLD_OMPL: &str = "\
planning_plugin: ompl_interface/OMPLPlanner
request_adapters: >-
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/FixWorkspaceBounds
";
const GRIPPER: &str = "position_controllers/GripperActionController";
const PARALLEL: &str = "parallel_gripper_action_controller/GripperActionController";

/// The good files, with a gripper of its time.
fn files_for(distro: Distro) -> Config {
    let (ompl, _) = OMPL.split_once("planner_configs:").unwrap();
    let mut all = match distro {
        Distro::Humble => config(Ompl, ompl, OLD_OMPL),
        _ => config(Ompl, "planner_configs:", "planner_configs:"),
    };
    all.distro = distro;
    let (kind, name) = match distro {
        Distro::Humble | Distro::Jazzy => (GRIPPER, "GripperCommand"),
        _ => (PARALLEL, "ParallelGripperCommand"),
    };
    for file in &mut all.files.files {
        if file.part == Ros2Controllers {
            let text = file.text.replacen(
                "    arm_controller:\n",
                &format!("    hand_controller:\n      type: {kind}\n    arm_controller:\n"),
                1,
            );
            file.text = text + "hand_controller:\n  ros__parameters:\n    joint: finger\n";
        }
        if file.part == MoveItControllers {
            let text = file
                .text
                .replace("[arm_controller]", "[arm_controller, hand_controller]");
            file.text = text
                + &format!("  hand_controller:\n    action_ns: gripper_cmd\n    type: {name}\n    joints: [finger]\n");
        }
    }
    all
}

#[test]
fn every_version_has_good_files() {
    for distro in Distro::ALL {
        assert_eq!(files_for(distro).check().findings, [], "{distro}");
        assert_eq!(distro.name().parse(), Ok(distro));
    }
    assert!("foxy".parse::<Distro>().unwrap_err().contains("humble"));
}

#[test]
fn files_are_renewed_for_every_version() {
    for from in Distro::ALL {
        for to in Distro::ALL {
            let mut config = files_for(from);
            config.distro = to;
            let found = config.upgrade(from);
            // Only Jazzy has both grippers.
            let adapters = (from == Distro::Humble) != (to == Distro::Humble);
            let gripper = match from {
                Distro::Humble | Distro::Jazzy => to > Distro::Jazzy,
                _ => to == Distro::Humble,
            };
            let wanted = adapters || gripper;
            assert_eq!(found.count(Error) > 0, wanted, "{from} {to}");
            let corrected = config.correct_from(from);
            assert_eq!(corrected.check.findings, [], "{from} {to}");
            let mut now = config.clone();
            now.files = corrected.files;
            assert_eq!(now.check().findings, [], "{from} {to}");
        }
    }
}

#[test]
fn an_upgrade_leaves_older_mistakes_alone() {
    let mut config = files_for(Distro::Jazzy);
    let file = &mut config.files.files[0];
    file.text = file.text.replace("timeout", "timout");
    let old = file.text.clone();
    config.distro = Distro::Kilted;
    assert_eq!(config.check().count(Warning), 1);
    assert_eq!(config.upgrade(Distro::Jazzy).count(Warning), 0);
    let corrected = config.correct_from(Distro::Jazzy);
    assert_eq!(corrected.files.files[0].text, old);
    assert_eq!(corrected.changes.len(), 2);
}

/// What `text` at the end of a file is told with a version.
fn told(distro: Distro, part: Part, text: &str) -> Vec<Finding> {
    let mut config = files_for(distro);
    let mut files = config.files.files.iter_mut();
    files.find(|f| f.part == part).unwrap().text += text;
    config.check().findings
}

#[test]
fn settings_of_other_versions_are_known() {
    use Distro::*;
    let one = |distro, part, text: &str, severity, what: &str| {
        let found = told(distro, part, text);
        assert!(
            found.len() == 1 && found[0].severity == severity && found[0].what.contains(what),
            "{distro} {text}: {found:?}"
        );
        found[0].fix.clone().map(|fix| fix.to)
    };
    let fix = one(
        Lyrical,
        Ompl,
        "path_tolerance: 0.2\n",
        Warning,
        "totg.path_tolerance",
    );
    assert_eq!(fix.as_deref(), Some("totg.path_tolerance"));
    assert_eq!(told(Humble, Ompl, "path_tolerance: 0.2\n"), []);
    assert_eq!(told(Jazzy, Ompl, "totg:\n  path_tolerance: 0.2\n"), []);
    one(
        Humble,
        Ompl,
        "totg:\n  path_tolerance: 0.2\n",
        Warning,
        "since ROS 2 Jazzy",
    );
    let what = "a number with a point";
    let fix = one(
        Humble,
        Ompl,
        "start_state_max_bounds_error: 1\n",
        Error,
        what,
    );
    assert_eq!(fix.as_deref(), Some("1.0"));
    // Of the gripper, which is the last one in its files.
    let text = "    state_publish_rate: 5.0\n";
    let arm = |distro| {
        let mut config = files_for(distro);
        let file = config.files.files.last_mut().unwrap();
        file.text = file.text.replacen(
            "arm_controller:\n  ros__parameters:\n",
            &format!("arm_controller:\n  ros__parameters:\n{text}"),
            1,
        );
        config.check().findings
    };
    assert_eq!(arm(Humble), []);
    for distro in [Jazzy, Kilted, Lyrical] {
        let found = arm(distro);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].what.contains("only in Humble"), "{found:?}");
    }
    one(
        Humble,
        MoveItControllers,
        "    parallel: true\n",
        Warning,
        "beside controller_names",
    );
    assert_eq!(told(Jazzy, MoveItControllers, "    parallel: true\n"), []);
    one(
        Kilted,
        MoveItControllers,
        "    parallel: true\n",
        Warning,
        "for a GripperCommand",
    );
    assert_eq!(
        told(Kilted, MoveItControllers, "    max_velocity: 0.1\n"),
        []
    );
}

#[test]
fn a_solver_of_another_version_is_not_there() {
    let mut config = files_for(Distro::Humble);
    let file = &mut config.files.files[0];
    let lma = "lma_kinematics_plugin/LMAKinematicsPlugin";
    file.text = file
        .text
        .replace("kdl_kinematics_plugin/KDLKinematicsPlugin", lma);
    assert_eq!(config.check().findings, []);
    config.distro = Distro::Jazzy;
    let found = config.upgrade(Distro::Humble).findings;
    assert_eq!(found[0].severity, Error);
    assert!(found[0].what.contains("only in Humble") && found[0].fix.is_none());
}

#[test]
fn humble_plans_without_limits_on_the_acceleration() {
    let mut config = files_for(Distro::Humble);
    for file in &mut config.files.files {
        file.text = file.text.replace(
            "has_acceleration_limits: true",
            "has_acceleration_limits: false",
        );
    }
    assert_eq!(
        (config.check().count(Error), config.check().count(Warning)),
        (0, 1)
    );
    config.distro = Distro::Jazzy;
    let found = config.upgrade(Distro::Humble).findings;
    assert!(found
        .iter()
        .any(|f| f.severity == Error && f.what.contains("acceleration")));
}

#[test]
fn a_spawner_without_the_file_starts_nothing_since_lyrical() {
    let mut config = files_for(Distro::Kilted);
    config.files.launch = "\
Node(package='controller_manager', executable='ros2_control_node', parameters=[file])
Node(package='controller_manager', executable='spawner', arguments=['arm_controller'])
"
    .into();
    assert_eq!(config.check().findings, []);
    config.distro = Distro::Lyrical;
    let found = config.upgrade(Distro::Kilted).findings;
    assert!(found[0].severity == Error && found[0].what.contains("--param-file"));
    config.files.launch = config.files.launch.replace(
        "['arm_controller'",
        "['arm_controller', '--param-file', file",
    );
    assert_eq!(config.check().findings, []);
}

#[test]
fn interfaces_have_to_go_together() {
    let with = |distro, name: &str, all: &str| {
        let mut config = files_for(distro);
        let file = config.files.files.last_mut().unwrap();
        let (head, rest) = file.text.split_once(&format!("    {name}:")).unwrap();
        let rest = rest.trim_start_matches(|c| c != '\n');
        let mut rest = rest.trim_start_matches('\n');
        while let Some(more) = rest.strip_prefix("      - ") {
            rest = more.split_once('\n').map_or("", |(_, more)| more);
        }
        file.text = format!("{head}    {name}: {all}\n{rest}");
        config.check().findings
    };
    const COMMANDS: &str = "command_interfaces";
    const STATES: &str = "state_interfaces";
    for distro in Distro::ALL {
        for (name, good, wrong) in [
            (COMMANDS, "[velocity]", "[velocity, effort]"),
            (COMMANDS, "[position, acceleration]", "[acceleration]"),
            (STATES, "[position]", "[velocity]"),
            (STATES, "[position, velocity]", "[position, acceleration]"),
        ] {
            assert_eq!(with(distro, name, good), [], "{distro} {name}");
            let found = with(distro, name, wrong);
            assert!(!found.is_empty(), "{distro} {name} {wrong}");
            assert!(found
                .iter()
                .all(|f| f.severity == Error && f.what.contains("goes")));
        }
        let both = with(distro, COMMANDS, "[position, effort]");
        assert_eq!(both.is_empty(), distro != Distro::Humble, "{both:?}");
    }
}

#[test]
fn motions_need_times() {
    let times = "  - default_planning_response_adapters/AddTimeOptimalParameterization";
    let other = "  - default_planning_response_adapters/ValidateSolution";
    is_left(Ompl, times, other, Error, "motions have no times");
    // It may give them.
    let config = config(Ompl, times, "  - my_adapters/WithTimes");
    assert_eq!(config.check().findings, []);
    let mut config = files_for(Distro::Humble);
    let ompl = config.files.files.iter_mut().find(|f| f.part == Ompl);
    let ompl = ompl.unwrap();
    ompl.text = ompl.text.replace("AddTimeOptimal", "AddTimOptimal");
    let good = files_for(Distro::Humble).files;
    assert_eq!(config.check().count(Error), 1);
    assert_eq!(config.correct().files, good);
}

#[test]
fn a_value_that_is_not_there_stops_ros2_control() {
    let found = told(Distro::Jazzy, Ros2Controllers, "    max_effort:\n");
    assert_eq!((found.len(), found[0].severity), (1, Error));
    assert!(found[0].what.contains("ros2_control_node cannot read"));
}

#[test]
fn without_plugins_nothing_starts() {
    is_put_right(
        Ompl,
        "planning_plugins",
        "planing_plugins",
        Error,
        "is missing",
    );
}

fn advised(config: &Config, setting: &str) -> Option<Advice> {
    let all = config.check().advice;
    all.into_iter().find(|a| a.setting.contains(setting))
}

fn ompl_of(config: &Config) -> String {
    let now = config.take_advice();
    now.files.get(Part::Ompl).unwrap().text.clone()
}

#[test]
fn the_planner_is_to_look_more_often() {
    const NAME: &str = "longest_valid_segment_fraction";
    let config = self::config(Part::Ompl, "", "");
    let one = advised(&config, NAME).unwrap();
    assert!(one.better().unwrap().contains(NAME), "{one}");
    // It is no mistake, and is only set if asked for.
    assert_eq!(config.check().findings, []);
    assert_eq!(config.correct().changes, []);
    let to = one.changes[0].1.clone();
    let text = ompl_of(&config);
    let expected = OMPL.replace("arm:\n", &format!("arm:\n  {NAME}: {to}\n"));
    assert_eq!(text, expected);

    // As it is now, nothing more is said of it.
    let now = Config::new(
        config.take_advice().files,
        config.model.clone(),
        config.srdf.clone(),
    );
    assert_eq!(advised(&now, NAME), None);

    // In place of another value.
    let given = self::config(
        Part::Ompl,
        "arm:\n",
        &format!("arm:\n  {NAME}: 0.01  # so\n"),
    );
    let expected = OMPL.replace("arm:\n", &format!("arm:\n  {NAME}: {to}  # so\n"));
    assert_eq!(ompl_of(&given), expected);

    // A group that is not there yet.
    let none = self::config(Part::Ompl, "arm:\n  planner_configs:\n    - Quick\n", "");
    assert!(ompl_of(&none).ends_with(&format!("arm:\n  {NAME}: {to}\n")));

    // Said in another way.
    let most = "arm:\n  maximum_waypoint_distance: 0.05\n";
    let other = self::config(Part::Ompl, "arm:\n", most);
    assert_eq!(advised(&other, NAME), None);
}

#[test]
fn planners_that_cannot_plan_or_never_stop_are_named() {
    let chosen = |kind: &str, more: &str| {
        let mut config = self::config(Part::Ompl, "", "");
        let file = config.files.files.iter_mut();
        let file = file.into_iter().find(|f| f.part == Part::Ompl).unwrap();
        let other = format!("planner_configs:\n  Other:\n    type: geometric::{kind}\n{more}");
        file.text = (file.text.replacen("planner_configs:\n", &other, 1))
            + "    - Other\n  default_planner_config: Other\n";
        config
    };
    const NAME: &str = "default_planner_config";
    let config = chosen("KPIECE", "");
    let one = advised(&config, NAME).unwrap();
    assert!(one.what.contains("projection_evaluator"), "{one}");
    let text = ompl_of(&config);
    let joints = "  projection_evaluator: joints(shoulder_pan,shoulder_lift)\n";
    assert!(text.contains(joints), "{text}");

    let config = chosen("RRTstar", "");
    let one = advised(&config, NAME).unwrap();
    assert_eq!(one.changes, [(format!("arm.{NAME}"), "Quick".to_owned())]);
    assert!(ompl_of(&config).contains("default_planner_config: Quick\n"));
    let stops = chosen("RRTstar", "    termination_condition: Iteration[10]\n");
    assert_eq!(advised(&stops, NAME), None);
    assert_eq!(advised(&chosen("RRTConnect", ""), NAME), None);
}

#[test]
fn a_tenth_of_the_speed_is_told_and_left() {
    const NAMES: [&str; 2] = [
        "default_velocity_scaling_factor",
        "default_acceleration_scaling_factor",
    ];
    let missing = config(Part::JointLimits, "", "");
    let one = advised(&missing, "scaling_factor").unwrap();
    assert_eq!((one.line, one.better()), (1, None), "{one}");
    let with = |value: &str| {
        let both = NAMES.map(|name| format!("{name}: {value}\n")).concat();
        config(
            Part::JointLimits,
            "joint_limits:\n",
            &format!("{both}joint_limits:\n"),
        )
    };
    assert!(advised(&with("0.1"), "scaling_factor").is_some());
    assert_eq!(advised(&with("0.5"), "scaling_factor"), None);
    assert_eq!(
        with("0.1").take_advice().files.get(Part::JointLimits),
        with("0.1").files.get(Part::JointLimits)
    );

    // Another version is no reason for advice.
    assert_eq!(missing.upgrade(Distro::Humble).advice, []);
}

#[test]
fn joints_that_turn_round_and_round_are_told() {
    let mut config = config(Part::JointLimits, "", "");
    for joint in &mut config.model.joints {
        if let (true, Some(limits)) = (joint.name.starts_with("wrist"), &mut joint.limits) {
            (limits.lower, limits.upper) = (-6.2, 6.2);
        }
    }
    let one = advised(&config, "joint_limits").unwrap();
    assert!(
        one.what.starts_with("wrist_1, wrist_2 and wrist_3"),
        "{one}"
    );
    for file in &mut config.files.files {
        let less = "    min_position: -3.1\n    max_position: 3.1\n";
        if file.part == Part::JointLimits {
            file.text = file
                .text
                .replace("    max_acc", &format!("{less}    max_acc"));
        }
    }
    assert_eq!(
        config
            .check()
            .advice
            .iter()
            .filter(|a| a.setting == "joint_limits")
            .count(),
        0
    );
}
