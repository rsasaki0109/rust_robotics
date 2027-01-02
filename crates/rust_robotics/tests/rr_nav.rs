//! Runs the command `rr-nav` as a user would.
#![cfg(all(feature = "planning", feature = "control"))]

use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::Command;

use rust_robotics::navigation::record::Replay;

const PARAMS: &str = "\
controller_server:
  ros__parameters:
    controller_plugins: [FollowPath]
    FollowPath:
      plugin: nav2_mppi_controller::MPPIController
      vx_max: 0.4
      wz_maxx: 1.0
local_costmap:
  local_costmap:
    ros__parameters:
      robot_radius: 0.2
";

/// With the parameters and a map of 6 m x 3 m, a wall across at 3 m.
fn folder(name: &str, door: bool) -> PathBuf {
    let folder = std::env::temp_dir().join(format!("rr_nav_{name}_{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    std::fs::write(folder.join("nav2_params.yaml"), PARAMS).unwrap();
    let mut image = "P2 60 30 255\n".to_string();
    for y in 0..30 {
        for x in 0..60 {
            let edge = x == 0 || y == 0 || x == 59 || y == 29;
            let wall = x == 30 && !(door && (3..15).contains(&y));
            image += if edge || wall { "0 " } else { "255 " };
        }
        image += "\n";
    }
    std::fs::write(folder.join("map.pgm"), image).unwrap();
    let yaml = "image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
    std::fs::write(folder.join("map.yaml"), yaml).unwrap();
    folder
}

fn run(folder: &Path, arguments: &[&str]) -> (Option<i32>, String) {
    let mut command = Command::new(env!("CARGO_BIN_EXE_rr-nav"));
    let output = command.current_dir(folder).args(arguments).output();
    let output = output.unwrap();
    let said = [output.stdout, output.stderr].concat();
    (output.status.code(), String::from_utf8(said).unwrap())
}

const DRIVE: [&str; 7] = [
    "nav2_params.yaml",
    "--map",
    "map.yaml",
    "--from",
    "1,1",
    "--to",
    "5,1,1.5",
];

#[test]
fn drives_with_the_parameters_of_nav2() {
    let folder = folder("drives", true);
    let (code, said) = run(&folder, &[&DRIVE[..], &["--save", "drive.rr"]].concat());
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("vx_max: 0.4 -> controller.vx_max"), "{said}");
    assert!(said.contains("wz_max misspelt"), "{said}");
    assert!(said.contains("Arrived at"), "{said}");
    let replay = Replay::new(File::open(folder.join("drive.rr")).unwrap()).unwrap();
    assert_eq!(replay.navigator().config().controller.vx_max, 0.4);
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn says_what_is_wrong() {
    let folder = folder("wrong", false);
    let (code, said) = run(&folder, &DRIVE);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("Did not arrive"), "{said}");

    for (arguments, what) in [
        (&["map.yaml"][..], "no parameters of Nav2"),
        (&["nowhere.yaml"], "nowhere.yaml"),
        (&["nav2_params.yaml", "--map", "map.yaml"], "needs all of"),
        (&["nav2_params.yaml", "--turbo"], "no option --turbo"),
    ] {
        let (code, said) = run(&folder, arguments);
        assert_eq!(code, Some(2), "{said}");
        assert!(said.contains(what), "{said}");
    }
    let (code, said) = run(&folder, &["--help"]);
    assert!(code == Some(0) && said.contains("Usage: rr-nav"), "{said}");
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn looks_whether_a_tree_goes_with_the_parameters() {
    let folder = folder("pair", false);
    let yaml = "planner_server:\n  ros__parameters:\n    planner_plugins: [GridBased]\n";
    std::fs::write(folder.join("robot.yaml"), yaml).unwrap();
    let tree = |planner: &str| {
        format!("<root BTCPP_format=\"4\"><BehaviorTree ID=\"MainTree\">\n<ComputePathToPose goal=\"{{goal}}\" path=\"{{path}}\" planner_id=\"{planner}\"/>\n</BehaviorTree></root>\n")
    };
    std::fs::write(folder.join("tree.xml"), tree("GridBase")).unwrap();
    let what = "line 2, ComputePathToPose planner_id: planner_server has no planner GridBase, only GridBased (robot.yaml line 3)";

    let (code, said) = run(&folder, &["tree.xml", "--check"]);
    assert!(code == Some(0) && !said.contains(what), "{said}");
    let (code, said) = run(&folder, &["robot.yaml", "tree.xml", "--check"]);
    assert!(code == Some(1) && said.contains(what), "{said}");
    let (code, said) = run(&folder, &["tree.xml", "--with", "nowhere.yaml"]);
    assert!(code == Some(2) && said.contains("nowhere.yaml"), "{said}");
    // It is no news when changing over.
    let newer = ["--upgrade-from", "jazzy", "--nav2", "lyrical"];
    let arguments = ["tree.xml", "--with", "robot.yaml"];
    let (code, said) = run(&folder, &[&arguments[..], &newer].concat());
    assert!(code == Some(0) && !said.contains(what), "{said}");

    let (code, said) = run(&folder, &[&arguments[..], &["--fix", "right.xml"]].concat());
    assert!(code == Some(0) && said.contains("GridBased"), "{said}");
    let right = std::fs::read_to_string(folder.join("right.xml")).unwrap();
    assert_eq!(right, tree("GridBased"));
    std::fs::remove_dir_all(folder).unwrap();
}

#[test]
fn sets_otherwise_what_makes_trouble_on_the_way() {
    let folder = folder("tune", false);
    let yaml = "controller_server:\n  ros__parameters:\n    controller_plugins: [Go]\n    Go:\n      plugin: \"nav2_mppi_controller::MPPIController\" # mine\n      critics: [GoalCritic]\n      vx_maxx: 0.4\n";
    std::fs::write(folder.join("robot.yaml"), yaml).unwrap();
    // It is said, and no reason to fail.
    let right = yaml.replace("vx_maxx", "vx_max");
    std::fs::write(folder.join("right.yaml"), &right).unwrap();
    let (code, said) = run(&folder, &["right.yaml", "--strict"]);
    assert!(
        code == Some(0) && said.contains("trouble on the way: 1"),
        "{said}"
    );
    // With the corrections, and not only them.
    let (code, said) = run(&folder, &["robot.yaml", "--fix", "fixed.yaml"]);
    assert_eq!(code, Some(0), "{said}");
    let read = |name: &str| std::fs::read_to_string(folder.join(name)).unwrap();
    assert_eq!(read("fixed.yaml"), right);
    let (code, said) = run(&folder, &["robot.yaml", "--tune", "tuned.yaml"]);
    assert!(code == Some(0) && said.contains("changed line 5"), "{said}");
    let add = "# mine\n      enforce_path_inversion: true\n";
    assert_eq!(read("tuned.yaml"), right.replace("# mine\n", add));
    let newer = ["--nav2", "lyrical", "--upgrade-from", "jazzy"];
    let (code, said) = run(
        &folder,
        &[&["robot.yaml", "--tune", "t.yaml"][..], &newer].concat(),
    );
    assert!(
        code == Some(2) && said.contains("--tune is not for"),
        "{said}"
    );
    std::fs::remove_dir_all(folder).unwrap();
}
