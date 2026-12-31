//! An arm on a base that moves: a robot on wheels that go any way, or on legs.
//!
//! [`RobotModel::on_moving_base`] puts the robot on three more joints, along x and y over
//! the ground and the heading. The scene is then in map coordinates, and all of this
//! library plans for the base and the arm together: where to stand comes out of it.
//!
//! [`open`] opens doors, flaps and drawers: it takes the handle and carries the door around
//! its hinges, and the robot steps out of the way.
//!
//! ```
//! use nalgebra::{Isometry3, Vector3};
//! use rust_robotics_manipulation::mobile::MovingBase;
//! use rust_robotics_manipulation::sample_robots::DOG_WITH_ARM_URDF;
//! use rust_robotics_manipulation::{PlanningScene, RobotModel, RrtConnect, RrtConnectConfig};
//!
//! # fn main() -> rust_robotics_core::RoboticsResult<()> {
//! let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF)?;
//! let model = model.on_moving_base(&MovingBase::within([-4.0, -4.0], [4.0, 4.0]))?;
//! let scene = PlanningScene::new(model.chain("map", "tool0")?);
//! // Three metres away, which no arm reaches.
//! let there = Isometry3::new(Vector3::new(3.0, 1.0, 0.8), Vector3::y() * 1.5);
//! let start = [0.0, 0.0, 0.0, 0.0, -1.3, 2.4, 0.0, 0.4, 0.0];
//! let planner = RrtConnect::new(&scene, RrtConnectConfig::default())?;
//! let (path, _) = planner.plan_to_pose(&start, &there, &Default::default(), 4)?;
//! let end = &path[path.len() - 1];
//! assert!((end[0] - 3.0).hypot(end[1] - 1.0) < 1.0);
//! # Ok(())
//! # }
//! ```

use std::f64::consts::TAU;

use nalgebra::{Isometry3, Point3, Translation3, Unit, UnitQuaternion, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::cartesian::{compute_cartesian_path, CartesianConfig};
use crate::collision::PlanningScene;
use crate::ik::{solve_ik_filtered, IkConfig};
use crate::planner::{path_length, RrtConnect, RrtConnectConfig};
use crate::robot_model::{Joint, JointLimits, JointType, Link, RobotModel};

/// Name of the link that stands for the map.
pub const MAP: &str = "map";
/// The joints that move the base, in this order.
pub const BASE: [&str; 3] = ["base_x", "base_y", "base_turn"];

/// How the base moves over even ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovingBase {
    /// Corners of the area that it stays in, in map coordinates \[m\].
    pub low: [f64; 2],
    pub high: [f64; 2],
    /// Height of the ground there \[m\].
    pub ground: f64,
    /// How fast it goes in each direction \[m/s\], and turns \[rad/s\].
    pub speed: f64,
    pub turning: f64,
}

impl MovingBase {
    /// Between these corners, at height 0 and no faster than a slow walk.
    pub fn within(low: [f64; 2], high: [f64; 2]) -> Self {
        Self {
            low,
            high,
            ground: 0.0,
            speed: 0.3,
            turning: 0.6,
        }
    }
}

impl RobotModel {
    /// This robot with its root on joints that move it over the ground, below a link
    /// [`MAP`]. They come first in each state, as [`BASE`] names them. The heading goes from
    /// -2π to 2π: with a start between -π and π there is room to turn either way.
    pub fn on_moving_base(&self, base: &MovingBase) -> RoboticsResult<Self> {
        let sizes = [base.speed, base.turning, base.high[0] - base.low[0]];
        let sizes = sizes.into_iter().chain([base.high[1] - base.low[1]]);
        if !sizes.clone().all(|v| v.is_finite() && v > 0.0) || !base.ground.is_finite() {
            return Err(invalid(
                "the area, speed and turning of a base must be positive and finite".into(),
            ));
        }
        let names = [MAP, "base_along_x", "base_along_y"];
        let taken = |name: &str| self.link(name).is_some() || self.joint(name).is_some();
        if let Some(name) = names.iter().chain(&BASE).find(|name| taken(name)) {
            return Err(invalid(format!("the robot has a '{name}' already")));
        }
        let root = self.root_link().to_string();
        let mut model = self.clone();
        for name in names {
            model.links.push(Link {
                name: name.into(),
                collisions: vec![],
            });
        }
        let joint = |k: usize, child: &str| {
            let turns = k == 2;
            let up = if k == 0 { base.ground } else { 0.0 };
            Joint {
                name: BASE[k].into(),
                joint_type: if turns {
                    JointType::Revolute
                } else {
                    JointType::Prismatic
                },
                parent: names[k].into(),
                child: child.into(),
                origin: Isometry3::translation(0.0, 0.0, up),
                axis: [Vector3::x_axis(), Vector3::y_axis(), Vector3::z_axis()][k],
                limits: Some(JointLimits {
                    lower: if turns { -TAU } else { base.low[k] },
                    upper: if turns { TAU } else { base.high[k] },
                    velocity: if turns { base.turning } else { base.speed },
                    effort: 0.0,
                }),
                mimic: None,
            }
        };
        let children = [names[1], names[2], root.as_str()];
        model
            .joints
            .extend(children.iter().enumerate().map(|(k, c)| joint(k, c)));
        Ok(model)
    }
}

/// Something that turns about hinges, or slides like a drawer.
#[derive(Debug, Clone, PartialEq)]
pub struct Opening {
    /// The objects of the scene that move together: the door and its handle.
    pub parts: Vec<String>,
    pub way: Way,
    /// Where the tool can hold the handle while it is shut, in the frame of the scene.
    pub grips: Vec<Isometry3<f64>>,
}

/// How a thing opens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Way {
    /// About an axis through a point, by an angle \[rad\], by the right hand rule.
    Turns {
        hinge: Point3<f64>,
        axis: Unit<Vector3<f64>>,
        angle: f64,
    },
    /// Along this \[m\].
    Slides(Vector3<f64>),
}

impl Way {
    /// Where something is that was at `pose` when it was shut, once this share of the
    /// way is done.
    pub fn at(&self, pose: &Isometry3<f64>, share: f64) -> Isometry3<f64> {
        match self {
            Self::Turns { hinge, axis, angle } => {
                let there = Translation3::from(hinge.coords);
                there
                    * UnitQuaternion::from_axis_angle(axis, share * angle)
                    * there.inverse()
                    * pose
            }
            Self::Slides(along) => Translation3::from(along * share) * pose,
        }
    }

    /// Between two poses this close it goes straight.
    fn pieces(&self) -> usize {
        match self {
            Self::Turns { angle, .. } => (angle.abs() / 0.03).ceil().max(1.0) as usize,
            Self::Slides(_) => 1,
        }
    }
}

/// Parameters of [`open`].
#[derive(Debug, Clone, PartialEq)]
pub struct OpenConfig {
    /// The tool comes to the handle along its z axis from this far \[m\], and leaves so.
    pub near: f64,
    /// So many ways to stand and hold the handle are tried.
    pub tries: usize,
    /// So many of those that work are compared, for the least motion.
    pub compare: usize,
    pub planner: RrtConnectConfig,
    pub ik: IkConfig,
    pub cartesian: CartesianConfig,
}

impl Default for OpenConfig {
    fn default() -> Self {
        Self {
            near: 0.1,
            tries: 200,
            compare: 5,
            planner: RrtConnectConfig::default(),
            ik: IkConfig {
                max_restarts: 0,
                ..Default::default()
            },
            cartesian: CartesianConfig {
                eef_step: 0.02,
                max_rotation_step: 0.03,
                ..Default::default()
            },
        }
    }
}

/// Joint states to open something, in this order. The fingers close after `reach`, and
/// open after `swing`.
#[derive(Debug, Clone)]
pub struct OpenPlan {
    /// To the front of the handle.
    pub approach: Vec<Vec<f64>>,
    /// Straight to the handle.
    pub reach: Vec<Vec<f64>>,
    /// Holding it, until it is open.
    pub swing: Vec<Vec<f64>>,
    /// Straight away from it.
    pub leave: Vec<Vec<f64>>,
    /// The scene with it open and let go of.
    pub scene: PlanningScene,
}

/// Open something. `hand` are the links that may touch it, such as the fingers. For robots
/// on a [`MovingBase`] this finds where to stand and how to step; others open what their
/// arm can reach. A latch that has to be turned first is not taken care of.
pub fn open(
    scene: &PlanningScene,
    hand: &[&str],
    start: &[f64],
    opening: &Opening,
    config: &OpenConfig,
) -> RoboticsResult<OpenPlan> {
    if opening.grips.is_empty() || opening.parts.is_empty() {
        return Err(invalid("there are no grips, or nothing to open".into()));
    }
    let chain = scene.chain();
    let tool = chain.link_names()[chain.link_names().len() - 1].clone();
    let mut touching = scene.clone();
    for part in &opening.parts {
        if !scene.objects().iter().any(|o| o.name == *part) {
            return Err(invalid(format!("there is no '{part}' in the scene")));
        }
        for link in hand {
            touching.allow_object_collision(link, part)?;
        }
    }
    for part in &opening.parts {
        for other in opening.parts.iter().filter(|o| *o != part) {
            touching.allow_objects_touching(part, other);
        }
    }

    let pieces = opening.way.pieces();
    let mut found: Vec<(f64, OpenPlan)> = Vec::new();
    let mut furthest = (0.0, "the robot cannot hold the handle anywhere".to_string());
    for k in 0..config.tries {
        if found.len() >= config.compare.max(1) {
            break;
        }
        let grip = &opening.grips[k % opening.grips.len()];
        // From where it is first, and then from anywhere.
        let mut ik = config.ik.clone();
        ik.seed = config.ik.seed.wrapping_add(k as u64);
        ik.max_restarts = if k < opening.grips.len() { 0 } else { 4 };
        let seed = if k < opening.grips.len() {
            start.to_vec()
        } else {
            around(chain, start, grip, k)
        };
        let holds = |q: &[f64]| touching.is_state_valid(q);
        let Ok(hold) = solve_ik_filtered(chain, grip, &seed, &ik, holds) else {
            continue;
        };
        let hold = hold.q;
        let back = |pose: &Isometry3<f64>| pose * Translation3::new(0.0, 0.0, -config.near);
        let straight = |scene: &PlanningScene, from: &[f64], to: &[Isometry3<f64>]| {
            compute_cartesian_path(scene, from, to, &config.cartesian)
        };
        let from = straight(&touching, &hold, &[back(grip)])?;
        if from.fraction < 1.0 {
            continue;
        }
        let mut held = touching.clone();
        for part in &opening.parts {
            held.attach_object(part, &tool, &hold)?;
        }
        let way: Vec<_> = (1..=pieces)
            .map(|k| opening.way.at(grip, k as f64 / pieces as f64))
            .collect();
        if !held.is_state_valid(&hold) {
            furthest = (0.0, "it touches something else while it is shut".into());
            continue;
        }
        let swing = straight(&held, &hold, &way)?;
        if swing.fraction < 1.0 {
            if swing.fraction > furthest.0 {
                let why = swing.stopped_because.unwrap_or_default();
                let share = 100.0 * swing.fraction;
                furthest = (
                    swing.fraction,
                    format!("it opens by {share:.0} %, then: {why}"),
                );
            }
            continue;
        }
        let open_at = &swing.states[swing.states.len() - 1];
        for part in &opening.parts {
            held.detach_object(part, open_at)?;
        }
        let leave = straight(&held, open_at, &[back(&way[way.len() - 1])])?;
        if leave.fraction < 1.0 {
            continue;
        }
        let mut reach = from.states;
        reach.reverse();
        let cost = path_length(&[start.to_vec(), reach[0].clone()])
            + path_length(&swing.states)
            + path_length(&leave.states);
        let mut after = scene.clone();
        for object in held.objects() {
            if opening.parts.contains(&object.name) {
                after.remove_object(&object.name);
                after.add_object(object.clone());
            }
        }
        let plan = OpenPlan {
            approach: vec![],
            reach,
            swing: swing.states,
            leave: leave.states,
            scene: after,
        };
        found.push((cost, plan));
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    let planner = RrtConnect::new(scene, config.planner.clone())?;
    let mut failed = None;
    for (_, mut plan) in found {
        match planner.plan(start, &plan.reach[0]) {
            Ok((approach, _)) => {
                plan.approach = approach;
                return Ok(plan);
            }
            Err(e) => failed = Some(e),
        }
    }
    Err(failed.unwrap_or_else(|| {
        RoboticsError::PlanningError(format!("no way to open it was found: {}", furthest.1))
    }))
}

/// Somewhere in front of the handle, with the arm as it is.
fn around(
    chain: &crate::robot_model::KinematicChain,
    start: &[f64],
    grip: &Isometry3<f64>,
    k: usize,
) -> Vec<f64> {
    let mut q = start.to_vec();
    let on_base = chain.joints().len() > 3
        && chain
            .joints()
            .iter()
            .zip(BASE)
            .all(|(j, name)| j.name == name);
    if on_base {
        // Evenly spread: the golden ratio and its square.
        let spread = |c: f64| (k as f64 * c).fract();
        let ahead = grip.rotation * Vector3::z();
        let towards = ahead.y.atan2(ahead.x) + 2.4 * (spread(0.618_034) - 0.5);
        let away = 0.45 + 0.45 * spread(0.381_966);
        let p = grip.translation.vector;
        q[0] = p.x - away * towards.cos();
        q[1] = p.y - away * towards.sin();
        q[2] = towards + 1.6 * (spread(0.236_068) - 0.5);
    }
    q
}

fn invalid(message: String) -> RoboticsError {
    RoboticsError::InvalidParameter(message)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::sample_robots::DOG_WITH_ARM_URDF;

    const HOME: [f64; 6] = [0.0, -1.3, 2.4, 0.0, 0.4, 0.0];
    const HAND: [&str; 3] = ["hand", "left_finger", "right_finger"];

    fn block(name: &str, low: [f64; 3], high: [f64; 3]) -> WorldObject {
        let (low, high) = (Vector3::from(low), Vector3::from(high));
        let half_extents = 0.5 * (high - low);
        let middle = 0.5 * (high + low);
        WorldObject::new(
            name,
            Shape::Box { half_extents },
            Isometry3::from_parts(middle.into(), UnitQuaternion::identity()),
        )
    }

    /// A door of 0.9 m in a wall at x = 0, hinged at y = 0.03, with a bar for a handle on
    /// the side where x is negative.
    fn scene() -> PlanningScene {
        let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF).unwrap();
        let base = MovingBase::within([-3.0, -2.5], [3.0, 3.5]);
        let chain = model.on_moving_base(&base).unwrap();
        let chain = chain.chain_with(MAP, "tool0", &[("finger", 0.03)]).unwrap();
        let mut scene = PlanningScene::new(chain);
        scene.add_object(block("door", [-0.02, 0.04, 0.01], [0.02, 0.89, 2.0]));
        scene.add_object(block("bar", [-0.08, 0.78, 0.75], [-0.06, 0.8, 1.05]));
        scene.add_object(block("left", [-0.05, 0.9, 0.0], [0.05, 3.5, 2.5]));
        scene.add_object(block("right", [-0.05, -2.5, 0.0], [0.05, 0.0, 2.5]));
        scene.generate_collision_matrix(5000, 0.95, 1);
        scene
    }

    fn door(angle: f64) -> Opening {
        // The hand level, its fingers left and right of the bar, from several sides.
        let grips = [0.0, 0.5, -0.5, 0.9, -0.9].map(|yaw: f64| {
            let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), FRAC_PI_2);
            let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
            let twist = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2);
            Isometry3::from_parts(Translation3::new(-0.07, 0.79, 0.9), turn * ahead * twist)
        });
        Opening {
            parts: vec!["door".into(), "bar".into()],
            way: Way::Turns {
                hinge: Point3::new(0.0, 0.03, 0.0),
                axis: Vector3::z_axis(),
                angle,
            },
            grips: grips.to_vec(),
        }
    }

    #[test]
    fn opens_a_door_towards_itself_and_away() {
        let scene = scene();
        let start: Vec<f64> = [-1.8, 0.6, 0.0].into_iter().chain(HOME).collect();
        assert!(scene.is_state_valid(&start));
        // About z, so that the free end goes to where the robot is, or away from it.
        for angle in [1.4, -1.4] {
            let t = std::time::Instant::now();
            let opening = door(angle);
            let plan = open(&scene, &HAND, &start, &opening, &OpenConfig::default()).unwrap();
            println!("{angle}: {:?}, {} states", t.elapsed(), plan.swing.len());
            // The tool stays on the bar all the way round.
            let chain = scene.chain();
            let n = plan.swing.len() - 1;
            let grip = chain.forward_kinematics(&plan.swing[0]);
            for (k, q) in plan.swing.iter().enumerate() {
                let away = |p: Vector3<f64>| p.x.hypot(p.y - 0.03);
                let tool = chain.forward_kinematics(q).translation.vector;
                assert!((away(tool) - away(grip.translation.vector)).abs() < 1e-3);
                assert!(k == 0 || path_length(&[plan.swing[k - 1].clone(), q.clone()]) < 0.3);
            }
            let end = chain.forward_kinematics(&plan.swing[n]);
            let turned = grip.rotation.angle_to(&end.rotation);
            assert!((turned - 1.4).abs() < 1e-3, "{turned}");
            // It is open, and there is a way through, which there was not before.
            let door = plan
                .scene
                .objects()
                .iter()
                .find(|o| o.name == "door")
                .unwrap();
            let middle = door.pose.translation.vector;
            assert!((middle.x - -0.435 * angle.sin()).abs() < 0.01, "{middle}");
            let through: Vec<f64> = [1.5, 0.45, 0.0].into_iter().chain(HOME).collect();
            let last = &plan.leave[plan.leave.len() - 1];
            let planner = RrtConnect::new(&plan.scene, RrtConnectConfig::default()).unwrap();
            planner.plan(last, &through).unwrap();
        }
    }

    #[test]
    fn says_how_far_it_opens() {
        let mut scene = scene();
        // A post in the way of the door.
        scene.add_object(block("post", [-0.6, 0.55, 0.0], [-0.5, 0.65, 2.0]));
        let start: Vec<f64> = [-1.8, -0.6, 0.0].into_iter().chain(HOME).collect();
        let config = OpenConfig {
            tries: 40,
            ..Default::default()
        };
        let error = open(&scene, &HAND, &start, &door(1.4), &config).unwrap_err();
        let error = error.to_string();
        assert!(
            error.contains("it opens by ") && error.contains("collision"),
            "{error}"
        );
    }

    #[test]
    fn pulls_out_a_drawer() {
        let mut scene = scene();
        scene.add_object(block("drawer", [-2.6, 1.5, 0.5], [-2.2, 2.0, 0.65]));
        scene.add_object(block("knob", [-2.16, 1.6, 0.57], [-2.14, 1.9, 0.59]));
        // The bar lies, so the fingers are above and below.
        let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -FRAC_PI_2);
        let grip = Isometry3::from_parts(Translation3::new(-2.15, 1.75, 0.58), ahead);
        let opening = Opening {
            parts: vec!["drawer".into(), "knob".into()],
            way: Way::Slides(Vector3::new(0.3, 0.0, 0.0)),
            grips: vec![grip],
        };
        let start: Vec<f64> = [-1.0, 1.0, 3.1].into_iter().chain(HOME).collect();
        let plan = open(&scene, &HAND, &start, &opening, &OpenConfig::default()).unwrap();
        let drawer = plan
            .scene
            .objects()
            .iter()
            .find(|o| o.name == "drawer")
            .unwrap();
        assert!((drawer.pose.translation.x - -2.1).abs() < 1e-3);
    }

    /// Doors of 0.75 m to 1.1 m, hinged left or right, that are pulled or pushed, with the
    /// handle at different heights, in a wall that ends in a corner on one side.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow without optimization")]
    fn opens_doors_of_many_kinds() {
        use rand::rngs::StdRng;
        use rand::{Rng, SeedableRng};
        let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF).unwrap();
        let base = MovingBase::within([-3.0, -3.0], [3.0, 3.0]);
        let model = model.on_moving_base(&base).unwrap();
        let chain = model.chain_with(MAP, "tool0", &[("finger", 0.03)]).unwrap();
        let mut rng = StdRng::seed_from_u64(5);
        let (mut opened, mut times) = ([0, 0], vec![]);
        for k in 0..100 {
            let pull = k % 2 == 0;
            let side: f64 = if rng.random_bool(0.5) { 1.0 } else { -1.0 };
            let wide = rng.random_range(0.75..1.1);
            let height = rng.random_range(0.75..1.1);
            // From the handle to the corner of the room.
            let corner = wide + rng.random_range(0.1..0.8);
            let from = |name: &str, x: [f64; 2], y: [f64; 2], z: [f64; 2]| {
                let (a, b) = (side * y[0], side * y[1]);
                block(name, [x[0], a.min(b), z[0]], [x[1], a.max(b), z[1]])
            };
            let bar = [wide - 0.12, wide - 0.1];
            let mut scene = PlanningScene::new(chain.clone());
            for object in [
                from("door", [-0.02, 0.02], [0.01, wide - 0.01], [0.01, 2.0]),
                from("bar", [-0.08, -0.06], bar, [height - 0.15, height + 0.15]),
                from("near", [-0.05, 0.05], [-3.0, -0.03], [0.0, 2.5]),
                from("far", [-0.05, 0.05], [wide + 0.03, 3.0], [0.0, 2.5]),
                from("corner", [-3.0, -0.05], [corner, corner + 0.1], [0.0, 2.5]),
            ] {
                scene.add_object(object);
            }
            scene.generate_collision_matrix(2000, 0.95, 1);
            let grips = [0.0, 0.5, -0.5, 0.9, -0.9].map(|yaw: f64| {
                let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), FRAC_PI_2);
                let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
                let twist = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2);
                let at = Translation3::new(-0.07, side * (wide - 0.11), height);
                Isometry3::from_parts(at, turn * ahead * twist)
            });
            let opening = Opening {
                parts: vec!["door".into(), "bar".into()],
                way: Way::Turns {
                    hinge: Point3::origin(),
                    axis: Vector3::z_axis(),
                    angle: side * if pull { 1.4 } else { -1.4 },
                },
                grips: grips.to_vec(),
            };
            let start = loop {
                let y = side * rng.random_range(-2.0..corner);
                let place = [rng.random_range(-2.4..-0.8), y, rng.random_range(-3.0..3.0)];
                let q: Vec<f64> = place.into_iter().chain(HOME).collect();
                if scene.is_state_valid(&q) {
                    break q;
                }
            };
            let t = std::time::Instant::now();
            let plan = open(&scene, &HAND, &start, &opening, &OpenConfig::default());
            times.push(t.elapsed().as_secs_f64());
            match plan {
                Ok(_) => opened[k % 2] += 1,
                Err(e) => println!("pull {pull}, {wide:.2} m, corner {corner:.2}: {e}"),
            }
        }
        times.sort_by(f64::total_cmp);
        println!("{opened:?}, {:.3} s, at most {:.2} s", times[50], times[99]);
        assert!(opened[0] >= 45 && opened[1] >= 45, "{opened:?}");
    }
}
