//! Works out the motions in the film at the top of README.md and prints them as JSON:
//! a drive with `nav2_params.yaml` as it is, where the speed is misspelt, one with the
//! file as `rr-nav --fix` writes it, and an arm that goes round pillars.
//!
//! ```bash
//! cargo run --release --manifest-path scripts/readme_film/motion/Cargo.toml -- \
//!     nav2_params.yaml corrected.yaml PANDA_MOVEIT_CONFIG PACKAGES > motion.json
//! ```

use std::error::Error;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::manipulation::setup::{ArmSetup, SetupConfig};
use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;
use rust_robotics::manipulation::{IkConfig, RrtConnect, RrtConnectConfig, Shape, WorldObject};
use rust_robotics::navigation::nav2::Nav2Params;
use rust_robotics::navigation::{
    Goal, NavigationStatus, Navigator, OccupancyMap, RobotState, Scan,
};

const RES: f64 = 0.05;
const WIDTH: usize = 280; // 14 m
const HEIGHT: usize = 160; // 8 m
const RANGE: f64 = 6.0;
const PERSON_RADIUS: f64 = 0.25;
const RAYS: usize = 180;

/// On the map: outer walls, a dividing wall with a doorway, and shelves.
const WALLS: [[f64; 4]; 9] = [
    [0.0, 0.0, 14.0, 0.15],
    [0.0, 7.85, 14.0, 8.0],
    [0.0, 0.0, 0.15, 8.0],
    [13.85, 0.0, 14.0, 8.0],
    [6.4, 0.0, 6.6, 3.0],
    [6.4, 4.8, 6.6, 8.0],
    [2.6, 3.2, 4.4, 4.0],
    [2.6, 6.0, 4.4, 6.8],
    [9.2, 1.6, 11.4, 2.4],
];
/// Not on the map.
const BOXES: [[f64; 4]; 2] = [[4.9, 1.7, 5.6, 2.6], [8.0, 4.3, 8.7, 5.0]];

fn inside(r: &[f64; 4], x: f64, y: f64) -> bool {
    x >= r[0] && y >= r[1] && x < r[2] && y < r[3]
}

fn person(time: f64) -> Point2D {
    Point2D::new(10.4, 4.6 + 1.6 * (0.35 * time + 0.6).sin())
}

fn ranges(pose: Pose2D, time: f64) -> Vec<f64> {
    let person = person(time);
    (0..RAYS)
        .map(|i| {
            let (sin, cos) = (pose.yaw + i as f64 * std::f64::consts::TAU / RAYS as f64).sin_cos();
            let blocked = |r: &f64| {
                let (x, y) = (pose.x + r * cos, pose.y + r * sin);
                WALLS.iter().chain(&BOXES).any(|b| inside(b, x, y))
                    || (x - person.x).hypot(y - person.y) < PERSON_RADIUS
            };
            let mut hit = (1..(RANGE / 0.01) as usize).map(|n| 0.01 * n as f64);
            hit.find(blocked).unwrap_or(f64::INFINITY)
        })
        .collect()
}

fn list(values: impl IntoIterator<Item = f64>, digits: usize) -> String {
    let all: Vec<String> = values
        .into_iter()
        .map(|v| format!("{v:.digits$}"))
        .collect();
    format!("[{}]", all.join(","))
}

/// One frame for each 0.1 s: `[x, y, yaw, v, person x, person y]`, the ranges and the path.
fn drive(file: &str) -> Result<String, Box<dyn Error>> {
    let params = Nav2Params::read(file)?;
    let cells: Vec<i8> = (0..WIDTH * HEIGHT)
        .map(|i| {
            let x = ((i % WIDTH) as f64 + 0.5) * RES;
            let y = ((i / WIDTH) as f64 + 0.5) * RES;
            100 * i8::from(WALLS.iter().any(|w| inside(w, x, y)))
        })
        .collect();
    let map = OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let mut navigator = Navigator::new(params.config, &map)?;
    navigator.set_goal(Goal::position(12.6, 1.2))?;
    let dt = navigator.period();
    let limits = (
        navigator.config().controller.ax_max * dt,
        navigator.config().controller.az_max * dt,
    );
    let step = std::f64::consts::TAU / RAYS as f64;
    let (mut pose, mut v, mut w) = (Pose2D::new(1.2, 1.2, 0.4), 0.0f64, 0.0f64);
    let mut frames = Vec::new();
    for k in 0..(120.0 / dt) as usize {
        let time = k as f64 * dt;
        let seen = ranges(pose, time);
        if k % 4 == 0 {
            let scan = Scan::from_ranges(pose, time, 0.0, step, &seen, (0.02, RANGE));
            navigator.observe_scan(&scan);
        }
        let update = navigator.update(&RobotState {
            pose,
            linear: v,
            angular: w,
            time,
        });
        if k % ((0.1 / dt).round() as usize) == 0 {
            let person = person(time);
            let path = navigator.path().iter().flat_map(|p| [p.x, p.y]);
            frames.push(format!(
                "{{\"at\":{},\"scan\":{},\"path\":{}}}",
                list([pose.x, pose.y, pose.yaw, v, person.x, person.y], 3),
                list(seen.iter().map(|r| if r.is_finite() { *r } else { 0.0 }), 2),
                list(path, 2)
            ));
        }
        match update.status {
            NavigationStatus::Reached => break,
            NavigationStatus::Failed => return Err("the drive failed".into()),
            _ => {}
        }
        v += (update.linear - v).clamp(-limits.0, limits.0);
        w += (update.angular - w).clamp(-limits.1, limits.1);
        pose = unicycle_step(pose, v, w, dt);
    }
    eprintln!("{file}: {:.1} s", frames.len() as f64 / 10.0);
    Ok(format!("[{}]", frames.join(",\n")))
}

/// Pillars around the arm: middle, half size.
const PILLARS: [[f64; 6]; 3] = [
    [0.42, 0.32, 0.36, 0.05, 0.05, 0.36],
    [0.42, -0.32, 0.30, 0.05, 0.05, 0.30],
    [-0.35, 0.45, 0.40, 0.05, 0.05, 0.40],
];
const PLACES: [[f64; 3]; 4] = [
    [0.62, 0.0, 0.25],
    [0.1, 0.62, 0.35],
    [0.1, -0.62, 0.3],
    [0.55, 0.0, 0.7],
];

/// One frame for each 0.02 s: `[x, y, z, qx, qy, qz, qw]` for each link.
fn arm(settings: &str, packages: &str) -> Result<String, Box<dyn Error>> {
    let config = SetupConfig {
        srdf: Some(format!("{settings}/config/panda_arm_hand.srdf.xacro").into()),
        joint_limits: Some(format!("{settings}/config/joint_limits.yaml").into()),
        package_dirs: vec![packages.into()],
        group: Some("panda_arm".into()),
        ..Default::default()
    };
    let urdf = format!("{packages}/moveit_resources_panda_description/urdf/panda.urdf");
    let mut setup = ArmSetup::from_urdf_file(&urdf, &config)?;
    for (k, p) in PILLARS.iter().enumerate() {
        setup.scene.add_object(WorldObject::new(
            format!("pillar{k}"),
            Shape::Box {
                half_extents: Vector3::new(p[3], p[4], p[5]),
            },
            Isometry3::translation(p[0], p[1], p[2]),
        ));
    }
    let ik = IkConfig {
        position_only: false,
        ..Default::default()
    };
    let down = UnitQuaternion::from_euler_angles(std::f64::consts::PI, 0.0, -0.785);
    let planner = RrtConnect::new(&setup.scene, RrtConnectConfig::default())?;
    let mut state = setup.home.clone();
    let start = state.clone();
    let mut frames = Vec::new();
    let mut legs = Vec::new();
    for k in 0..=PLACES.len() {
        let path = if let Some(p) = PLACES.get(k) {
            let goal = Isometry3::from_parts(Translation3::new(p[0], p[1], p[2]), down);
            planner.plan_to_pose(&state, &goal, &ik, 8)?.0
        } else {
            planner.plan(&state, &start)?.0
        };
        let (motion, _) = parameterize_collision_free(&setup.scene, &path, &setup.timing())?;
        legs.push(frames.len() as f64);
        let mut n = 0;
        while (n as f64) * 0.02 < motion.duration() {
            let time = n as f64 * 0.02;
            let k = motion
                .times
                .partition_point(|t| *t <= time)
                .clamp(1, motion.len() - 1);
            let (t0, t1) = (motion.times[k - 1], motion.times[k]);
            let part = (time - t0) / (t1 - t0);
            let (from, to) = (&motion.positions[k - 1], &motion.positions[k]);
            let q: Vec<f64> = from
                .iter()
                .zip(to)
                .map(|(a, b)| a + part * (b - a))
                .collect();
            let poses = setup.scene.chain().link_poses(&q);
            let all = poses.iter().flat_map(|p| {
                let (t, r) = (p.translation.vector, p.rotation.coords);
                [t.x, t.y, t.z, r.x, r.y, r.z, r.w]
            });
            frames.push(list(all, 4));
            n += 1;
        }
        state = path.last().ok_or("no path")?.clone();
    }
    eprintln!("arm: {:.1} s", frames.len() as f64 / 50.0);
    Ok(format!(
        "{{\"legs\":{},\"frames\":[{}]}}",
        list(legs, 0),
        frames.join(",\n")
    ))
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [wrong, right, settings, packages] = args.as_slice() else {
        return Err("usage: nav2_params.yaml corrected.yaml PANDA_MOVEIT_CONFIG PACKAGES".into());
    };
    let boxes = |all: &[[f64; 4]]| {
        let each: Vec<String> = all.iter().map(|b| list(*b, 2)).collect();
        format!("[{}]", each.join(","))
    };
    let pillars: Vec<String> = PILLARS.iter().map(|p| list(*p, 2)).collect();
    println!(
        "{{\"walls\":{},\n\"boxes\":{},\n\"wrong\":{},\n\"right\":{},\n\"pillars\":[{}],\n\"arm\":{}}}",
        boxes(&WALLS),
        boxes(&BOXES),
        drive(wrong)?,
        drive(right)?,
        pillars.join(","),
        arm(settings, packages)?
    );
    Ok(())
}
