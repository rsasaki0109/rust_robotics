//! Obstacles that nobody has described: two depth cameras watch a table, and
//! the arm moves around whatever stands there. Then it is replaced by one that
//! blocks the way planned before, and the arm finds another way.
//!
//! The cameras (640 x 480 pixels, 2 mm of noise) are simulated. They see the
//! arm and the table as well, which are known: what they hide from view is not
//! touched, and what is in front of them is free.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_point_cloud --features manipulation
//! ```

use std::time::Instant;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::{
    parameterize_collision_free, JointTrajectory,
};
use rust_robotics::manipulation::voxels::{VoxelMap, VoxelMapConfig};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// Middle and half extents.
type Block = (Vector3<f64>, Vector3<f64>);

const TABLE: ([f64; 3], [f64; 3]) = ([0.55, 0.0, 0.1], [0.25, 0.6, 0.1]);
const NOISE: f64 = 0.002;

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn add_block(scene: &mut PlanningScene, name: &str, (middle, half_extents): Block) {
    let at = Isometry3::from_parts(Translation3::from(middle), UnitQuaternion::identity());
    scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
}

/// What a camera sees of the blocks and of the arm, drawn as thick lines from
/// joint to joint.
fn look(
    eye: Point3<f64>,
    blocks: &[Block],
    arm: &[Point3<f64>],
    rng: &mut StdRng,
) -> Vec<Point3<f64>> {
    let ahead = (Point3::new(0.5, 0.0, 0.3) - eye).normalize();
    let right = ahead.cross(&Vector3::z()).normalize();
    let up = right.cross(&ahead);
    let mut points = Vec::with_capacity(640 * 480);
    for row in -240..240 {
        for column in -320..320 {
            let (u, v) = (f64::from(column) / 400.0, f64::from(row) / 400.0);
            let way = (ahead + right * u + up * v).normalize();
            let to_blocks = blocks.iter().filter_map(|(middle, half)| {
                let to = middle - eye.coords;
                let (a, b) = (
                    (to - half).component_div(&way),
                    (to + half).component_div(&way),
                );
                let (enter, leave) = (a.inf(&b).max(), a.sup(&b).min());
                (enter > 0.0 && enter <= leave).then_some(enter)
            });
            let to_arm = arm.iter().filter_map(|p| {
                let along = (p - eye).dot(&way);
                let aside = (p - eye).norm_squared() - along * along;
                let radius: f64 = 0.03;
                (aside < radius * radius).then(|| along - (radius * radius - aside).sqrt())
            });
            let far = to_blocks.chain(to_arm).fold(f64::INFINITY, f64::min);
            // Not a number where nothing is seen, as cameras report it.
            let far = if far.is_finite() { far } else { f64::NAN };
            points.push(eye + way * (far + rng.random_range(-NOISE..NOISE)));
        }
    }
    points
}

fn main() -> Result<()> {
    let chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    let mut scene = PlanningScene::new(chain.clone());
    let floor = (Vector3::new(0.0, 0.0, -0.01), Vector3::new(2.0, 2.0, 0.01));
    let table = (Vector3::from(TABLE.0), Vector3::from(TABLE.1));
    add_block(&mut scene, "floor", floor);
    add_block(&mut scene, "table", table);
    for link in &chain.link_names()[..1] {
        scene.allow_object_collision(link, "floor")?;
    }
    scene.generate_collision_matrix(10_000, 0.95, 1);

    let down = |x: f64, y: f64, z: f64| {
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        Isometry3::from_parts(Translation3::new(x, y, z), turn)
    };
    let ik = IkConfig::default();
    let plan = |scene: &PlanningScene, from: &[f64], to: &Isometry3<f64>| {
        let planner = RrtConnect::new(scene, RrtConnectConfig::default())?;
        planner.plan_to_pose(from, to, &ik, 8).map(|(path, _)| path)
    };
    let home = [0.0, -0.5, 1.2, 0.0, 0.8, 0.0];
    let path = plan(&scene, &home, &down(0.5, -0.35, 0.35))?;
    let start = path.last().ok_or("no path")?.clone();
    let goal = down(0.5, 0.35, 0.35);

    let mut rng = StdRng::seed_from_u64(1);
    let mut map = VoxelMap::new(VoxelMapConfig::default())?;
    let mut before: Option<JointTrajectory> = None;
    let places = [
        (
            "a box in the way",
            Vector3::new(0.55, 0.0, 0.35),
            Vector3::new(0.1, 0.05, 0.15),
        ),
        (
            "something tall where the arm passed",
            Vector3::new(0.4, 0.5, 0.55),
            Vector3::new(0.06, 0.06, 0.35),
        ),
    ];
    for (what, middle, half) in places {
        let blocks = [floor, table, (middle, half)];
        let mut truth = scene.clone();
        truth.remove_object("seen");
        add_block(&mut truth, "box", (middle, half));

        let joints: Vec<_> = chain
            .link_poses(&start)
            .iter()
            .map(|p| p.translation.vector)
            .collect();
        let arm: Vec<Point3<f64>> = joints
            .windows(2)
            .flat_map(|w| (0..8).map(|k| w[0].lerp(&w[1], f64::from(k) / 7.0).into()))
            .collect();
        let (mut seen, mut news, mut sorting, mut updating) = (0, 0, 0.0, 0.0);
        let scans = 5;
        for _ in 0..scans {
            for eye in [Point3::new(0.2, -1.1, 1.2), Point3::new(0.2, 1.1, 1.2)] {
                let points = look(eye, &blocks, &arm, &mut rng);
                let t = Instant::now();
                let (unknown, known) = scene.sort_points(&start, &points, 0.04);
                sorting += ms(t);
                let t = Instant::now();
                map.add_scan(&eye, &unknown, &known);
                updating += ms(t);
                seen = points.len();
                news = unknown.len();
            }
        }
        let t = Instant::now();
        let voxels = map.voxels();
        let count = voxels.len();
        let shape = Shape::Voxels(voxels.into());
        scene.add_object(WorldObject::new("seen", shape, Isometry3::identity()));
        let ready = ms(t);
        println!("{what}:");
        println!(
            "  scan of {seen} points, {news} of them unknown: {:.1} ms to sort out, {:.1} ms to take in",
            sorting / f64::from(2 * scans),
            updating / f64::from(2 * scans),
        );
        println!("  {count} voxels, ready for the planner in {ready:.2} ms");
        if let Some(old) = &before {
            let blocked = |scene: &PlanningScene| !scene.is_path_valid(&old.positions);
            println!("  way planned before: blocked {}", blocked(&scene));
            if !blocked(&truth) || !blocked(&scene) {
                return Err("the old way should be blocked now".into());
            }
        }
        let t = Instant::now();
        let path = plan(&scene, &start, &goal)?;
        let (motion, _) = parameterize_collision_free(&scene, &path, &Default::default())?;
        println!(
            "  planned in {:.1} ms, motion of {:.2} s",
            ms(t),
            motion.duration()
        );
        let least = motion.positions.iter().map(|q| truth.min_distance(q));
        let least = least.fold(f64::INFINITY, f64::min);
        println!(
            "  closest to anything, the real box included: {:.0} mm",
            least * 1e3
        );
        if !truth.is_path_valid(&motion.positions) {
            return Err("the arm touches something".into());
        }
        before = Some(motion);
    }
    Ok(())
}
