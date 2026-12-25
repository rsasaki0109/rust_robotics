//! Picking an object up and putting it down elsewhere, like the pick and
//! place task of the MoveIt Task Constructor.
//!
//! [`PickPlace`] is given ways to grasp the object and poses to put it in, and
//! finds a combination for which the whole task works out:
//!
//! | Stage | Motion | Object |
//! |---|---|---|
//! | [Reach](StageKind::Reach) | any, to a point before the grasp | in the world |
//! | [Approach](StageKind::Approach) | straight along the tool's z axis | may touch the hand |
//! | [Lift](StageKind::Lift) | straight up | held, may touch what it stood on |
//! | [Transfer](StageKind::Transfer) | any, upright if asked for | held |
//! | [Lower](StageKind::Lower) | straight down | held, may touch what it will stand on |
//! | [Retreat](StageKind::Retreat) | straight back along the tool's z axis | may touch the hand |
//!
//! The grasp decides how the object can be put down, so both ends are solved
//! before the long motions between them. The straight stages are worked out
//! from the grasp and the place outwards. The gripper closes before the lift
//! and opens before the retreat, while the arm stands still.
//!
//! This is a [`Task`] with a fixed order of steps. For another
//! order, or for fingers that move, see [`crate::task`].

use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::cartesian::CartesianConfig;
use crate::collision::PlanningScene;
use crate::constrained::ConstrainedRrtConnectConfig;
use crate::ik::IkConfig;
use crate::planner::RrtConnectConfig;
use crate::task::{pick, put, Action, Gripper, Step, Task, TaskConfig};
use crate::time_parameterization::{JointTrajectory, TimeParameterizationConfig};

/// Parameters of [`PickPlace`].
#[derive(Debug, Clone, PartialEq)]
pub struct PickPlaceConfig {
    /// Links that may touch the object while it is grasped. It is attached to
    /// the last link of the chain.
    pub touch_links: Vec<String>,
    /// Length of the straight motion to the grasp and away from the placed
    /// object, along the tool's z axis: at least, and if there is room
    /// \[m\].
    pub approach: (f64, f64),
    /// How far the object is lifted before it is moved, and lowered at the
    /// end, likewise \[m\].
    pub lift: (f64, f64),
    /// Keep the z axis of the object within this angle of straight up while
    /// it is moved \[rad\]. It has to be so at both ends then.
    pub keep_upright: Option<f64>,
    /// Attempts at the inverse kinematics of each grasp and place, which may
    /// lead to as many different arm postures.
    pub postures: usize,
    /// Combinations of a grasp and a place for which the long motions are
    /// tried.
    pub max_combinations: usize,
    pub ik: IkConfig,
    pub cartesian: CartesianConfig,
    /// For the long motions.
    pub rrt: RrtConnectConfig,
    /// The same with [`Self::keep_upright`].
    pub constrained: ConstrainedRrtConnectConfig,
    pub timing: TimeParameterizationConfig,
}

impl Default for PickPlaceConfig {
    fn default() -> Self {
        Self {
            touch_links: Vec::new(),
            approach: (0.03, 0.1),
            lift: (0.02, 0.05),
            keep_upright: None,
            postures: 6,
            max_combinations: 50,
            ik: IkConfig {
                max_restarts: 3,
                ..IkConfig::default()
            },
            cartesian: CartesianConfig::default(),
            rrt: RrtConnectConfig::default(),
            constrained: ConstrainedRrtConnectConfig::default(),
            timing: TimeParameterizationConfig::default(),
        }
    }
}

/// Parts of a pick and place task, in this order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StageKind {
    Reach,
    Approach,
    Lift,
    Transfer,
    Lower,
    Retreat,
}

/// One motion of a [`PickPlacePlan`], from rest to rest.
#[derive(Debug, Clone, PartialEq)]
pub struct Stage {
    pub kind: StageKind,
    pub trajectory: JointTrajectory,
}

impl Stage {
    /// Whether the arm holds the object.
    pub fn holding(&self) -> bool {
        use StageKind::{Lift, Lower, Transfer};
        matches!(self.kind, Lift | Transfer | Lower)
    }
}

/// Result of [`PickPlace::plan`].
#[derive(Debug, Clone, PartialEq)]
pub struct PickPlacePlan {
    /// Which of the grasps and places it uses.
    pub grasp: usize,
    pub place: usize,
    pub stages: Vec<Stage>,
}

impl PickPlacePlan {
    /// Time of all motions, without that for the gripper \[s\].
    pub fn duration(&self) -> f64 {
        self.stages.iter().map(|s| s.trajectory.duration()).sum()
    }
}

/// Planner for pick and place tasks in a planning scene.
pub struct PickPlace<'a> {
    scene: &'a PlanningScene,
    config: PickPlaceConfig,
}

impl<'a> PickPlace<'a> {
    pub fn new(scene: &'a PlanningScene, config: PickPlaceConfig) -> RoboticsResult<Self> {
        let lengths = [config.approach, config.lift];
        let fine = |(least, most): (f64, f64)| 0.0 < least && least <= most && most.is_finite();
        if !lengths.into_iter().all(fine) || config.postures == 0 {
            return Err(RoboticsError::InvalidParameter(
                "approach, lift and postures must be positive, the lengths in order".to_string(),
            ));
        }
        Ok(Self { scene, config })
    }

    /// Plan from `start`: pick up `object` in one of the `grasps`, poses of
    /// the tool relative to the object, and put it in one of the poses
    /// `places`.
    pub fn plan(
        &self,
        start: &[f64],
        object: &str,
        grasps: &[Isometry3<f64>],
        places: &[Isometry3<f64>],
    ) -> RoboticsResult<PickPlacePlan> {
        let config = &self.config;
        let mut steps = pick(object, grasps.to_vec(), config.approach, config.lift);
        steps.extend(put(places.to_vec(), None, config.lift, config.approach));
        if let Step::Move { keep_upright, .. } = &mut steps[TRANSFER] {
            *keep_upright = config.keep_upright;
        }
        let links: Vec<&str> = config.touch_links.iter().map(|l| &l[..]).collect();
        let settings = TaskConfig {
            postures: config.postures,
            max_combinations: config.max_combinations,
            ik: config.ik.clone(),
            cartesian: config.cartesian.clone(),
            rrt: config.rrt.clone(),
            constrained: config.constrained.clone(),
            timing: config.timing.clone(),
        };
        let task = Task::new(self.scene, Gripper::fixed(&links), steps, settings)?;
        let plan = task.plan(start)?;
        let choice = |step: usize| plan.choices.iter().find(|c| c.0 == step)?.1;
        let (grasp, place) = (choice(0), choice(TRANSFER));
        let stages = plan.actions.into_iter().filter_map(|(step, action)| {
            use StageKind::{Approach, Lift, Lower, Reach, Retreat, Transfer};
            let (kind, trajectory) = match action {
                Action::Free(way) if step < TRANSFER => (Reach, way),
                Action::Free(way) => (Transfer, way),
                Action::Straight(way) => match step {
                    0 => (Approach, way),
                    TRANSFER => (Lower, way),
                    step if step < TRANSFER => (Lift, way),
                    _ => (Retreat, way),
                },
                _ => return None,
            };
            Some(Stage { kind, trajectory })
        });
        Ok(PickPlacePlan {
            grasp: grasp.unwrap_or(0),
            place: place.unwrap_or(0),
            stages: stages.collect(),
        })
    }
}

/// The step in which the object is carried, after those of [`pick`].
const TRANSFER: usize = 3;

/// Grasps of a box for a gripper with two fingers that close along the
/// tool's x axis and point along its z axis, as poses of the tool relative to
/// the centre of the box: from each side, in each direction in which the box
/// is no wider than `opening` \[m\]. The tool reaches `depth` \[m\] into the
/// box, but no further than its centre.
pub fn box_grasps(half_extents: &Vector3<f64>, opening: f64, depth: f64) -> Vec<Isometry3<f64>> {
    let mut grasps = Vec::new();
    // From above first.
    for (k, side) in [
        (2, 1.0),
        (0, 1.0),
        (0, -1.0),
        (1, 1.0),
        (1, -1.0),
        (2, -1.0),
    ] {
        let away = Vector3::ith(k, side);
        for j in [(k + 1) % 3, (k + 2) % 3] {
            if 2.0 * half_extents[j] > opening {
                continue;
            }
            for way in [1.0, -1.0] {
                let (x, z) = (Vector3::ith(j, way), -away);
                let axes = Matrix3::from_columns(&[x, z.cross(&x), z]);
                let turn = Rotation3::from_matrix_unchecked(axes);
                let out = (half_extents[k] - depth).max(0.0);
                grasps.push(Isometry3::from_parts(
                    Translation3::from(away * out),
                    UnitQuaternion::from_rotation_matrix(&turn),
                ));
            }
        }
    }
    grasps
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::planner::max_norm;
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;

    const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    const PART: Vector3<f64> = Vector3::new(0.02, 0.03, 0.05);

    fn boxed(name: &str, half: [f64; 3], at: [f64; 3]) -> WorldObject {
        let half_extents = Vector3::from(half);
        let pose = Isometry3::translation(at[0], at[1], at[2]);
        WorldObject::new(name, Shape::Box { half_extents }, pose)
    }

    /// A part on a table, with a divider between it and where it is to go.
    fn scene() -> PlanningScene {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0").unwrap());
        scene.add_object(boxed("floor", [2.0, 2.0, 0.01], [0.0, 0.0, -0.01]));
        scene.add_object(boxed("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]));
        scene.add_object(boxed("divider", [0.2, 0.02, 0.1], [0.55, 0.0, 0.3]));
        scene.add_object(boxed("part", PART.into(), [0.5, -0.3, 0.25]));
        scene.allow_object_collision("base_link", "floor").unwrap();
        scene.generate_collision_matrix(2_000, 0.95, 1);
        scene
    }

    fn config() -> PickPlaceConfig {
        PickPlaceConfig {
            touch_links: vec!["gripper".to_string(), "link6".to_string()],
            ..PickPlaceConfig::default()
        }
    }

    /// Plays the plan back and looks at each state from outside.
    fn check(scene: &PlanningScene, plan: &PickPlacePlan, place: &Isometry3<f64>, upright: f64) {
        let kinds: Vec<StageKind> = plan.stages.iter().map(|s| s.kind).collect();
        use StageKind::*;
        assert_eq!(kinds, [Reach, Approach, Lift, Transfer, Lower, Retreat]);
        let mut now = scene.clone();
        let mut at = HOME.to_vec();
        for stage in &plan.stages {
            let states = &stage.trajectory.positions;
            assert!(max_norm(&at, &states[0]) < 1e-9, "{:?} jumps", stage.kind);
            at = states[states.len() - 1].clone();
            match stage.kind {
                Approach => {
                    for link in ["gripper", "link6"] {
                        now.allow_object_collision(link, "part").unwrap();
                    }
                }
                Lift => now.attach_object("part", "tool0", &states[0]).unwrap(),
                Retreat => now.detach_object("part", &states[0]).unwrap(),
                _ => {}
            }
            for (k, q) in states.iter().enumerate() {
                // On the table at one end of the lift and of the descent.
                let resting = match stage.kind {
                    Lift => k < states.len() / 2,
                    Lower => k > states.len() / 2,
                    _ => false,
                };
                let hits = now.contacts(q).into_iter().filter(|c| {
                    let on_table = c.first == "part" && c.second == "table";
                    !(resting && on_table)
                });
                assert_eq!(hits.collect::<Vec<_>>(), [], "{:?} {k}", stage.kind);
                if stage.kind == Transfer {
                    let mut there = now.clone();
                    there.detach_object("part", q).unwrap();
                    let part = there.objects().last().unwrap();
                    let up = part.pose.rotation * Vector3::z();
                    assert!(up.angle(&Vector3::z()) <= upright * 1.03);
                }
            }
        }
        let part = now.objects().iter().find(|o| o.name == "part").unwrap();
        let off = part.pose.translation.vector - place.translation.vector;
        assert!(off.norm() < 1e-4, "{off}");
        assert!(part.pose.rotation.angle_to(&place.rotation) < 1e-3);
    }

    #[test]
    fn carries_a_part_over_a_divider() {
        let scene = scene();
        let grasps = box_grasps(&PART, 0.08, 0.02);
        let place = Isometry3::translation(0.5, 0.3, 0.25);
        for keep_upright in [None, Some(0.1)] {
            let config = PickPlaceConfig {
                keep_upright,
                ..config()
            };
            let planner = PickPlace::new(&scene, config).unwrap();
            let plan = planner.plan(&HOME, "part", &grasps, &[place]).unwrap();
            check(&scene, &plan, &place, keep_upright.unwrap_or(4.0));
        }
    }

    #[test]
    fn a_part_does_not_go_through_the_lip_of_its_holder() {
        use crate::mesh::{tests::boxed as sides, Mesh};
        let part = [0.09, 0.03, 0.01];
        let place = Isometry3::translation(0.5, 0.3, 0.21);
        // A plate with a post next to the part, which bends over it or not.
        let planned = |lip: bool| {
            let mut holder = sides([-0.1, -0.05, 0.0], [0.13, 0.05, 0.01]);
            holder.extend(sides([0.11, -0.05, 0.01], [0.13, 0.05, 0.04]));
            if lip {
                holder.extend(sides([0.07, -0.05, 0.035], [0.11, 0.05, 0.04]));
            }
            let mut scene = scene();
            scene.add_object(WorldObject::new(
                "holder",
                Shape::Mesh(Arc::new(Mesh::new(holder).unwrap())),
                Isometry3::translation(0.5, -0.3, 0.2),
            ));
            scene.add_object(boxed("part", part, [0.5, -0.3, 0.22]));
            let planner = PickPlace::new(&scene, config()).unwrap();
            let grasps = box_grasps(&part.into(), 0.08, 0.02);
            planner.plan(&HOME, "part", &grasps, &[place])
        };
        planned(false).unwrap();
        assert!(planned(true).is_err());
    }

    #[test]
    fn chooses_a_grasp_that_also_suits_the_place() {
        // The part is to lie on its side, so it cannot be held there from
        // what is then below.
        let scene = scene();
        let grasps = box_grasps(&PART, 0.08, 0.02);
        let lying = Isometry3::new(
            Vector3::new(0.5, 0.3, 0.22),
            Vector3::y() * std::f64::consts::FRAC_PI_2,
        );
        let planner = PickPlace::new(&scene, config()).unwrap();
        let plan = planner.plan(&HOME, "part", &grasps, &[lying]).unwrap();
        check(&scene, &plan, &lying, 4.0);
    }

    #[test]
    fn says_what_cannot_be_done() {
        let scene = scene();
        let grasps = box_grasps(&PART, 0.08, 0.02);
        let planner = PickPlace::new(&scene, config()).unwrap();
        let fails = |place: [f64; 3], grasps: &[Isometry3<f64>], why: &str| {
            let place = Isometry3::translation(place[0], place[1], place[2]);
            let error = planner.plan(&HOME, "part", grasps, &[place]).unwrap_err();
            assert!(error.to_string().contains(why), "{error}");
        };
        // Inside the divider, out of reach, no grasp at all.
        fails([0.5, 0.0, 0.25], &grasps, "put the object down");
        fails([1.5, 0.0, 0.25], &grasps, "put the object down");
        fails([0.5, 0.3, 0.25], &[], "no way to reach a grasp");
        assert!(planner.plan(&HOME, "cup", &grasps, &[]).is_err());
    }

    #[test]
    fn box_grasps_fit_the_opening() {
        let grasps = box_grasps(&Vector3::new(0.02, 0.05, 0.1), 0.06, 0.03);
        // Only x is narrow enough, from the four sides around it.
        assert_eq!(grasps.len(), 8);
        for tool in &grasps {
            assert!((tool.rotation * Vector3::x()).x.abs() > 1.0 - 1e-12);
            // The fingers point to the centre.
            let from = tool.translation.vector;
            assert!((tool.rotation * Vector3::z()).dot(&from) <= -from.norm() + 1e-12);
        }
    }
}
