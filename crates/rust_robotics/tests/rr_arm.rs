//! Runs the command `rr-arm` as a user would.
#![cfg(feature = "manipulation")]

use std::path::{Path, PathBuf};
use std::process::Command;

use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::PlanRecord;

fn folder(name: &str) -> PathBuf {
    let folder = std::env::temp_dir().join(format!("rr_arm_{name}_{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    std::fs::write(folder.join("robot.urdf"), ARM6_URDF).unwrap();
    folder
}

fn run(folder: &Path, arguments: &[&str]) -> (Option<i32>, String) {
    let mut command = Command::new(env!("CARGO_BIN_EXE_rr-arm"));
    let command = command.current_dir(folder).args(arguments);
    let output = command.args(["--tries", "5"]).output().unwrap();
    let said = [output.stdout, output.stderr].concat();
    (output.status.code(), String::from_utf8(said).unwrap())
}

#[test]
fn plans_with_nothing_but_a_urdf() {
    let folder = folder("plans");
    let goal = ["robot.urdf", "--to", "0.4,0.2,0.4", "--save", "out"];
    let (code, said) = run(&folder, &goal);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("6 joints") && said.contains("Planned in"),
        "{said}"
    );
    let read = |name: &str| std::fs::read(folder.join("out").join(name)).unwrap();
    assert!(PlanRecord::read(&read("plan.rrarm")[..]).is_ok());
    assert!(String::from_utf8(read("robot.srdf"))
        .unwrap()
        .contains("<chain "));
    assert!(String::from_utf8(read("main.rs"))
        .unwrap()
        .contains("ArmSetup::from_urdf_file"));

    // Too far away, which it says.
    let (code, said) = run(&folder, &["robot.urdf", "--to", "4,0,0.4"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("out of reach"), "{said}");
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn keeps_the_tool_upright() {
    let folder = folder("upright");
    let to = |place, more: &[&str]| {
        let all = ["robot.urdf", "--upright", "5", "--to", place];
        run(&folder, &[&all[..], more].concat())
    };
    let (code, said) = to("0.4,0.3,0.4", &["--save", "out"]);
    assert_eq!(code, Some(0), "{said}");
    let tilt = said.split("the tool tilts by ").nth(1).unwrap();
    let tilt: f64 = tilt.split(' ').next().unwrap().parse().unwrap();
    assert!(tilt <= 5.1, "{said}");
    let record = std::fs::read(folder.join("out/plan.rrarm")).unwrap();
    let record = PlanRecord::read(&record[..]).unwrap();
    assert_eq!(record.config.constraints.len(), 1);
    assert!(record.plan().is_ok());
    let program = std::fs::read_to_string(folder.join("out/main.rs")).unwrap();
    assert!(
        program.contains("ToolConstraint::keep_upright"),
        "{program}"
    );

    // From one place to another, with the tool pointing down.
    let from = ["--from", "0.4,-0.3,0.4,3.14159,0,0", "--save", "down"];
    let (code, said) = to("0.4,0.3,0.4,3.14159,0,1", &from);
    assert_eq!(code, Some(0), "{said}");
    let program = std::fs::read_to_string(folder.join("down/main.rs")).unwrap();
    assert!(program.contains("let start = vec!["), "{program}");
    let (code, said) = to("0.4,0.3,0.4", &["--from", "4,0,0"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("where it should start") && said.contains("out of reach"));

    // Tilted at the end, which it says, and by how much.
    let (code, said) = to("0.4,0.3,0.4,1.0,0,0", &[]);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("The goal breaks a constraint"), "{said}");
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn says_what_is_wrong_with_the_call() {
    let folder = folder("call");
    for (arguments, wanted) in [
        (&["nothing.urdf"][..], "cannot read"),
        (&["robot.urdf", "--to", "1,2"], "three or six"),
        (&["robot.urdf", "--box", "0,0,0,1,1,0"], "positive"),
        (&["robot.urdf", "--tip", "nowhere"], "nowhere"),
        (&["robot.urdf", "--frob"], "--frob"),
        (&["robot.urdf", "--upright", "0"], "an angle in degrees"),
    ] {
        let (code, said) = run(&folder, arguments);
        assert_eq!(code, Some(2), "{said}");
        assert!(said.contains(wanted), "{said}");
    }
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn makes_the_urdf_from_xacro_itself() {
    let folder = folder("xacro");
    let head = r#"<robot xmlns:xacro="http://www.ros.org/wiki/xacro""#;
    let arm = ARM6_URDF.replacen("<robot", head, 1);
    let (start, rest) = arm.split_at(arm.find("<link").unwrap());
    let ask = r#"<xacro:arg name="size" default="none"/>
        <xacro:property name="of" value="${xacro.load_yaml('sizes/$(arg size).yaml')}"/>"#;
    let rest = rest.replace(r#"radius="0.05""#, r#"radius="${of.radius / 2}""#);
    std::fs::write(folder.join("arm.xacro"), format!("{start}{ask}{rest}")).unwrap();
    std::fs::create_dir_all(folder.join("sizes")).unwrap();
    for (size, radius) in [("small", 0.08), ("large", 0.12)] {
        let file = folder.join("sizes").join(format!("{size}.yaml"));
        std::fs::write(file, format!("radius: {radius}")).unwrap();
    }

    let (code, said) = run(&folder, &["arm.xacro"]);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("Set size:=, one of large, small"), "{said}");
    let (code, said) = run(&folder, &["arm.xacro", "size:=large", "--urdf", "-"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains(r#"radius="0.06""#) && !said.contains("xacro:"));
    let save = ["arm.xacro", "size:=small", "--save", "out"];
    let (code, said) = run(&folder, &save);
    assert_eq!(code, Some(0), "{said}");
    let program = std::fs::read_to_string(folder.join("out/main.rs")).unwrap();
    assert!(
        program.contains(r#"("size".into(), "small".into())"#),
        "{program}"
    );
    assert!(folder.join("out/robot.urdf").is_file());
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn takes_the_settings_made_for_moveit() {
    let folder = folder("moveit");
    let write = |path: &str, text: &str| {
        let path = folder.join(path);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, text).unwrap();
    };
    let joints = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow",
        "wrist_1",
        "wrist_2",
        "wrist_3",
    ];
    let pose = |name: &str, q: f64| {
        let joints = joints.map(|j| format!("<joint name='{j}' value='{q}'/>"));
        let joints = joints.concat();
        format!("<group_state name='{name}' group='six'>{joints}</group_state>")
    };
    write("arm_description/urdf/arm.urdf", ARM6_URDF);
    write(
        "arm_moveit_config/package.xml",
        "<package><name>arm_moveit_config</name><exec_depend>arm_description</exec_depend></package>",
    );
    write(
        "arm_moveit_config/config/arm.srdf",
        &format!(
            "<robot name='arm'><group name='six'><chain base_link='base_link' tip_link='tool0'/></group>{}{}</robot>",
            pose("home", 0.1),
            pose("bent", 0.3)
        ),
    );
    write(
        "arm_moveit_config/config/joint_limits.yaml",
        "default_velocity_scaling_factor: 0.1\ndefault_acceleration_scaling_factor: 0.1",
    );
    let (code, said) = run(
        &folder,
        &["arm_moveit_config", "--to", "bent", "--save", "out"],
    );
    assert_eq!(code, Some(0), "{said}");
    for text in [
        "group  six",
        "poses  home, bent",
        "moves at 10 %",
        "Planned in",
    ] {
        assert!(said.contains(text), "{text}: {said}");
    }
    let program = std::fs::read_to_string(folder.join("out/main.rs")).unwrap();
    assert!(program.contains("arm.srdf") && program.contains(r#"group: Some("six".into())"#));
    let given = ["arm_description/urdf/arm.urdf", "--moveit"];
    let (code, said) = run(&folder, &[given[0], given[1], "arm_moveit_config"]);
    assert_eq!(code, Some(0), "{said}");
    let (code, said) = run(&folder, &["arm_moveit_config", "--to", "nowhere"]);
    assert_eq!(code, Some(2));
    assert!(said.contains("only home, bent"), "{said}");

    // Its links fold onto each other, whatever the SRDF says.
    let srdf = "arm_moveit_config/config/arm.srdf";
    let text = std::fs::read_to_string(folder.join(srdf)).unwrap();
    let links = ["link1", "link2", "link3", "link4", "link5", "link6"];
    let mut never = String::new();
    for (k, a) in links.iter().enumerate() {
        for b in links.iter().skip(k + 2) {
            never += &format!("<disable_collisions link1='{a}' link2='{b}' reason='Never'/>\n");
        }
    }
    let text = text.replace("</robot>", &format!("{never}</robot>"));
    write(srdf, &text);
    let (code, said) = run(&folder, &["arm_moveit_config", "--fix-srdf", "fixed"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("Looked at the 10 pairs"), "{said}");
    let fixed = std::fs::read_to_string(folder.join("fixed").join(srdf)).unwrap();
    assert!(fixed.contains("<!-- They do touch: <disable_collisions"));
    let as_before = fixed
        .replace("<!-- They do touch: ", "")
        .replace(" -->", "");
    assert_eq!(as_before, text);
    // Not in place of what was there.
    let (code, said) = run(&folder, &["arm_moveit_config", "--fix-srdf", "."]);
    assert_eq!(code, Some(2));
    assert!(said.contains("would be written over"), "{said}");
    let same = std::fs::read_to_string(folder.join(srdf)).unwrap();
    assert_eq!(same, text);
    let robot = "arm_description/urdf/arm.urdf";
    assert_eq!(run(&folder, &[robot, "--fix-srdf", "fixed"]).0, Some(2));
    std::fs::remove_dir_all(folder).unwrap();
}

/// The program with the example of the action, once as on a computer and once as on
/// GitHub.
#[test]
fn checks_as_the_action_does() {
    let folder = folder("check");
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../actions/check-moveit/example");
    let srdf = "arm_moveit_config/config/arm.srdf";
    for file in [
        srdf,
        "arm_moveit_config/config/joint_limits.yaml",
        "arm_moveit_config/package.xml",
        "arm_description/package.xml",
        "arm_description/urdf/arm.urdf",
    ] {
        let to = folder.join(file);
        std::fs::create_dir_all(to.parent().unwrap()).unwrap();
        std::fs::copy(example.join(file), to).unwrap();
    }
    let check = |arguments: &[&str], github: bool| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_rr-arm"));
        command.args(arguments).current_dir(&folder);
        for name in ["GITHUB_ACTIONS", "GITHUB_WORKSPACE", "GITHUB_STEP_SUMMARY"] {
            command.env_remove(name);
        }
        if github {
            command.env("GITHUB_ACTIONS", "true");
            command.env("GITHUB_WORKSPACE", &folder);
            command.env("GITHUB_STEP_SUMMARY", folder.join("summary.md"));
        }
        let output = command.output().unwrap();
        let said = [output.stdout, output.stderr].concat();
        (output.status.code(), String::from_utf8(said).unwrap())
    };
    let config = "arm_moveit_config";
    let (code, said) = check(&[config, "--check", "--fix-srdf", "fixed"], false);
    assert_eq!(code, Some(1), "{said}");
    let place = format!("{srdf}:14: error: The SRDF says never, but shoulder and wrist do touch");
    assert!(said.contains(&place), "{said}");
    assert!(!said.contains("::error"), "{said}");
    let (code, said) = check(&[config, "--check"], true);
    assert_eq!(code, Some(1), "{said}");
    let mark = format!("\n::error file={srdf},line=14,title=rr-arm::The SRDF says never");
    assert!(said.contains(&mark), "{said}");
    let summary = std::fs::read_to_string(folder.join("summary.md")).unwrap();
    assert!(
        summary.contains(&format!("| error | `{srdf}:14` | ")),
        "{summary}"
    );

    // Whoever knows better can say so.
    let text = std::fs::read_to_string(folder.join(srdf)).unwrap();
    let write = |text: &str| std::fs::write(folder.join(srdf), text).unwrap();
    write(&text.replace("Never", "User"));
    assert_eq!(check(&[config, "--check"], false).0, Some(0));
    let fixed = std::fs::read_to_string(folder.join("fixed").join(srdf)).unwrap();
    write(&fixed);
    assert_eq!(check(&[config, "--strict"], false).0, Some(0));

    // Folded up, which MoveIt refuses.
    let folded = fixed.replace(r#"joint2" value="0""#, r#"joint2" value="2.9181""#);
    write(&folded.replace(r#"joint3" value="0""#, r#"joint3" value="1.9797""#));
    let (code, said) = check(&[config, "--check"], false);
    assert_eq!(code, Some(0), "{said}");
    let place = format!("{srdf}:6: warning: the pose 'straight'");
    assert!(said.contains(&place), "{said}");
    assert_eq!(check(&[config, "--strict"], false).0, Some(1));

    // Another for a robot that is not there.
    let other = fixed.replace("shoulder", "a").replace("elbow", "b");
    let other = other.replace("wrist", "c").replace("base", "d");
    std::fs::write(folder.join("arm_moveit_config/config/b.srdf"), other).unwrap();
    let (code, said) = check(&[config, "--check"], false);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("Not looked at") && said.contains("config/b.srdf"),
        "{said}"
    );

    std::fs::remove_dir_all(folder.join("arm_description")).unwrap();
    let (code, said) = check(&[config, "--check"], true);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("::error file=arm_moveit_config,title=rr-arm::could not be checked"));
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn checks_and_corrects_the_files_for_moveit() {
    let folder = folder("config");
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../actions/check-moveit/example");
    let config = "arm_moveit_config/config";
    let names = [
        "kinematics",
        "joint_limits",
        "moveit_controllers",
        "ros2_controllers",
    ];
    let names = names.map(|name| format!("{config}/{name}.yaml"));
    let others = [
        "arm_moveit_config/config/arm.srdf",
        "arm_moveit_config/package.xml",
    ];
    let robot = [
        "arm_description/package.xml",
        "arm_description/urdf/arm.urdf",
    ];
    let all = names.iter().map(|n| &n[..]).chain(others).chain(robot);
    for file in all {
        let to = folder.join(file);
        std::fs::create_dir_all(to.parent().unwrap()).unwrap();
        std::fs::copy(example.join(file), to).unwrap();
    }
    let check = |arguments: &[&str]| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_rr-arm"));
        command.args(arguments).current_dir(&folder);
        for name in ["GITHUB_ACTIONS", "GITHUB_WORKSPACE", "GITHUB_STEP_SUMMARY"] {
            command.env_remove(name);
        }
        let output = command.output().unwrap();
        let said = [output.stdout, output.stderr].concat();
        (output.status.code(), String::from_utf8(said).unwrap())
    };
    let package = "arm_moveit_config";
    let (code, said) = check(&[package, "--check", "--fix", "fixed", "--fix-srdf", "fixed"]);
    assert_eq!(code, Some(1), "{said}");
    for place in [
        "kinematics.yaml:5: error: arm.kinematics_solver_timeout: has to be a number with a point",
        "moveit_controllers.yaml:13: error: ",
        "ros2_controllers.yaml:16: warning: arm_controller.constraints.goal_tme: ",
    ] {
        assert!(said.contains(&format!("{config}/{place}")), "{said}");
    }
    let untouched = folder.join("fixed").join(&names[1]);
    assert!(!untouched.exists(), "nothing is wrong with it");
    for file in [&names[0], &names[2], &names[3], others[0]] {
        std::fs::copy(folder.join("fixed").join(file), folder.join(file)).unwrap();
    }
    let kinematics = std::fs::read_to_string(folder.join(&names[0])).unwrap();
    assert!(kinematics.contains("# Wrong: without a point"));
    assert!(kinematics.contains("kinematics_solver_timeout: 1.0\n"));
    let (code, said) = check(&[package, "--strict"]);
    assert_eq!(code, Some(0), "{said}");

    // As it was for Humble. With --upgrade-from, only that is told and put right.
    let ompl = folder.join(config).join("ompl_planning.yaml");
    let old = "\
planning_plugin: ompl_interface/OMPLPlanner
request_adapters: >-
  default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/FixStartStateBounds
# Ours.
";
    std::fs::write(&ompl, old).unwrap();
    let wrong = kinematics.replace("solver_timeout: 1.0", "solver_timout: 1.0");
    std::fs::write(folder.join(&names[0]), wrong).unwrap();
    let (code, said) = check(&[package, "--check", "--ros", "humble"]);
    assert_eq!(code, Some(0), "{said}");
    let to = ["--ros", "lyrical", "--upgrade-from", "humble"];
    let all = [&[package, "--fix", "renewed"], &to[..]].concat();
    let (code, said) = check(&all);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("from ROS 2 Humble to Lyrical"), "{said}");
    assert!(said.contains("ompl_planning.yaml:1: error: ") && !said.contains("timout: "));
    let renewed = folder.join("renewed").join(config);
    assert!(!renewed.join("kinematics.yaml").exists());
    let new = std::fs::read_to_string(renewed.join("ompl_planning.yaml")).unwrap();
    assert!(new.starts_with("planning_plugins: [ompl") && new.ends_with("# Ours.\n"));
    std::fs::write(&ompl, new).unwrap();
    let (code, said) = check(&[&[package], &to[..]].concat());
    assert_eq!(code, Some(0), "{said}");
    for bad in [
        &["--ros", "iron"][..],
        &["--upgrade-from", "jazzy"],
        &["--ros"],
    ] {
        assert_eq!(check(&[&[package], bad].concat()).0, Some(2));
    }

    // Not even YAML any more.
    std::fs::write(folder.join(&names[1]), "joint_limits:\n\tjoint1: {}\n").unwrap();
    let (code, said) = check(&[package, "--check"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(
        said.contains(&format!("{}:2: error: is no YAML", names[1])),
        "{said}"
    );
    std::fs::remove_dir_all(folder).unwrap();
}

/// Nothing is wrong with the files, and the planner looks too seldom for collisions.
#[test]
fn sets_otherwise_what_makes_trouble_once_the_arm_moves() {
    let folder = std::env::temp_dir().join(format!("rr_arm_tune_{}", std::process::id()));
    let config = folder.join("six_moveit_config/config");
    std::fs::create_dir_all(&config).unwrap();
    let link = |k: usize| {
        format!("<link name=\"l{k}\"><collision><origin xyz=\"0 0 0.1\"/><geometry><box size=\"0.04 0.04 0.1\"/></geometry></collision></link>")
    };
    let joint = |k: usize| {
        let axis = if k % 2 == 0 { "0 0 1" } else { "0 1 0" };
        format!("<joint name=\"j{k}\" type=\"revolute\"><parent link=\"l{k}\"/><child link=\"l{}\"/><origin xyz=\"0 0 0.2\"/><axis xyz=\"{axis}\"/><limit lower=\"-2.5\" upper=\"2.5\" velocity=\"1.5\" effort=\"9\"/></joint>", k + 1)
    };
    let links: String = (0..7).map(link).collect();
    let joints: String = (0..6).map(joint).collect();
    let limits: String = (0..6)
        .map(|k| format!("  j{k}:\n    has_acceleration_limits: true\n    max_acceleration: 3.0\n"))
        .collect();
    let scale = "default_velocity_scaling_factor: 0.1\ndefault_acceleration_scaling_factor: 0.1\n";
    let ompl = "\
planning_plugins: [ompl_interface/OMPLPlanner]
response_adapters: [default_planning_response_adapters/AddTimeOptimalParameterization]
planner_configs:
  Best:
    type: geometric::RRTstar
  Quick:
    type: geometric::RRTConnect
arm:  # ours
  planner_configs: [Best, Quick]
  default_planner_config: Best
";
    let srdf = r#"<robot name="six"><group name="arm"><chain base_link="l0" tip_link="l6"/></group></robot>"#;
    for (name, text) in [
        (
            "../six.urdf",
            &format!("<robot name=\"six\">{links}{joints}</robot>")[..],
        ),
        ("six.srdf", srdf),
        (
            "joint_limits.yaml",
            &format!("{scale}joint_limits:\n{limits}"),
        ),
        ("ompl_planning.yaml", ompl),
    ] {
        std::fs::write(config.join(name), text).unwrap();
    }
    let check = |arguments: &[&str]| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_rr-arm"));
        let all = [
            "six_moveit_config/six.urdf",
            "--moveit",
            "six_moveit_config",
        ];
        command.args(all).args(arguments).current_dir(&folder);
        for name in ["GITHUB_ACTIONS", "GITHUB_WORKSPACE", "GITHUB_STEP_SUMMARY"] {
            command.env_remove(name);
        }
        let output = command.output().unwrap();
        let said = [output.stdout, output.stderr].concat();
        (output.status.code(), String::from_utf8(said).unwrap())
    };
    let (code, said) = check(&["--strict", "--fix", "same"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("trouble once it moves: 3"), "{said}");
    assert!(!folder.join("same").exists(), "{said}");
    let (code, said) = check(&["--check", "--tune", "tuned"]);
    assert_eq!(code, Some(0), "{said}");
    let tuned = folder.join("tuned");
    let now = std::fs::read_to_string(tuned.join("ompl_planning.yaml")).unwrap();
    let wanted = ompl
        .replace(
            "# ours\n",
            "# ours\n  longest_valid_segment_fraction: 0.001\n",
        )
        .replace(
            "default_planner_config: Best",
            "default_planner_config: Quick",
        );
    assert_eq!(now, wanted, "{said}");
    // How fast it is to be is for somebody who knows the arm.
    assert!(!tuned.join("joint_limits.yaml").exists(), "{said}");
    for wrong in [
        &["--tune", "a", "--fix", "b"][..],
        &["--tune", "a", "--ros", "kilted", "--upgrade-from", "jazzy"],
    ] {
        assert_eq!(check(wrong).0, Some(2));
    }
    std::fs::remove_dir_all(&folder).unwrap();
}

/// Two robots of one package have the same file for OMPL: what is written has to be good for both.
#[test]
fn robots_that_share_a_file_are_tuned_together() {
    let folder = std::env::temp_dir().join(format!("rr_arm_shared_{}", std::process::id()));
    let write = |name: &str, text: &str| {
        let file = folder.join(name);
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(file, text).unwrap();
    };
    write(
        "arms_description/package.xml",
        "<package><name>arms_description</name></package>",
    );
    write(
        "arms_moveit_config/package.xml",
        "<package><name>arms_moveit_config</name><exec_depend>arms_description</exec_depend></package>",
    );
    // The one that needs the finer value comes first.
    for (name, most) in [("a_wide", 2.5), ("b_narrow", 1.0)] {
        let links: String = (0..7).map(|k| format!("<link name=\"l{k}\"/>")).collect();
        let joints: String = (0..6)
            .map(|k| {
                let axis = if k % 2 == 0 { "0 0 1" } else { "0 1 0" };
                format!("<joint name=\"j{k}\" type=\"revolute\"><parent link=\"l{k}\"/><child link=\"l{}\"/><origin xyz=\"0 0 0.2\"/><axis xyz=\"{axis}\"/><limit lower=\"-{most}\" upper=\"{most}\" velocity=\"1.5\" effort=\"9\"/></joint>", k + 1)
            })
            .collect();
        write(
            &format!("arms_description/urdf/{name}.urdf"),
            &format!("<robot name=\"{name}\">{links}{joints}</robot>"),
        );
        write(
            &format!("arms_moveit_config/config/{name}.srdf"),
            &format!("<robot name=\"{name}\"><group name=\"arm\"><chain base_link=\"l0\" tip_link=\"l6\"/></group></robot>"),
        );
    }
    write(
        "arms_moveit_config/config/ompl_planning.yaml",
        "planning_plugins: [ompl_interface/OMPLPlanner]\nresponse_adapters: [default_planning_response_adapters/AddTimeOptimalParameterization]\n",
    );
    let mut command = Command::new(env!("CARGO_BIN_EXE_rr-arm"));
    command.args(["arms_moveit_config", "--check", "--tune", "tuned"]);
    for name in ["GITHUB_ACTIONS", "GITHUB_WORKSPACE", "GITHUB_STEP_SUMMARY"] {
        command.env_remove(name);
    }
    let output = command.current_dir(&folder).output().unwrap();
    let said = String::from_utf8([output.stdout, output.stderr].concat()).unwrap();
    for value in ["0.001", "0.002"] {
        let better = format!("better: arm.longest_valid_segment_fraction: {value}");
        assert!(said.contains(&better), "{said}");
    }
    let tuned = folder.join("tuned/arms_moveit_config/config/ompl_planning.yaml");
    let tuned = std::fs::read_to_string(tuned).unwrap();
    assert!(
        tuned.ends_with("arm:\n  longest_valid_segment_fraction: 0.001\n"),
        "{tuned}"
    );
    std::fs::remove_dir_all(&folder).unwrap();
}
