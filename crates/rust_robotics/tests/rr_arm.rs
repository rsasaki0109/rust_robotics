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
fn says_what_is_wrong_with_the_call() {
    let folder = folder("call");
    for (arguments, wanted) in [
        (&["nothing.urdf"][..], "cannot read"),
        (&["robot.urdf", "--to", "1,2"], "three or six"),
        (&["robot.urdf", "--box", "0,0,0,1,1,0"], "positive"),
        (&["robot.urdf", "--tip", "nowhere"], "nowhere"),
        (&["robot.urdf", "--frob"], "--frob"),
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
