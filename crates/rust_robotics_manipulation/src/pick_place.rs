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

use std::sync::Arc;

use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::cartesian::{compute_cartesian_path, CartesianConfig};
use crate::collision::{PlanningScene, Shape, WorldObject};
use crate::constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
use crate::ik::IkConfig;
use crate::planner::{ik_goals, max_norm, path_length, RrtConnect, RrtConnectConfig};
use crate::time_parameterization::{
    parameterize_collision_free, JointTrajectory, TimeParameterizationConfig,
};

/// Things closer to the object than the padding and this \[m\] count as what it
/// stands on; it may reach as deep into them.
const REST: f64 = 0.002;

/// Share of the iterations that the first try of each combination gets.
const FIRST_TRY: usize = 20;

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

type Path = Vec<Vec<f64>>;

/// A way to pick the object up.
struct Pick {
    grasp: usize,
    approach: Path,
    lift: Path,
    /// The scene with the object in the hand, and the same while it may touch
    /// what it stood on.
    holding: PlanningScene,
    lifting: PlanningScene,
}

/// A way to put it down after a [`Pick`].
struct Release {
    place: usize,
    lower: Path,
    retreat: Path,
    /// The scenes for these.
    lowering: PlanningScene,
    placed: PlanningScene,
}

/// The way with the object, with its timing if that has been worked out.
enum Transfer {
    Path(Path),
    Timed(JointTrajectory),
}

/// How far the search came, for the error if it fails.
#[derive(Default)]
struct Progress {
    picks: usize,
    drops: usize,
    reached: usize,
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
        let scene = self.scene;
        let item = scene.objects().iter().find(|o| o.name == object);
        let item = item.ok_or_else(|| {
            RoboticsError::InvalidParameter(format!("no object '{object}' in the scene"))
        })?;
        if !scene.is_state_valid(start) {
            return Err(RoboticsError::PlanningError(
                "start state is invalid".to_string(),
            ));
        }
        let mut near = scene.clone();
        for link in &self.config.touch_links {
            near.allow_object_collision(link, object)?;
        }
        let task = Task {
            scene,
            near,
            config: &self.config,
            item,
            grasps,
            places,
        };
        task.plan(start)
    }
}

/// One call of [`PickPlace::plan`].
struct Task<'a> {
    scene: &'a PlanningScene,
    /// The scene in which the hand may touch the object.
    near: PlanningScene,
    config: &'a PickPlaceConfig,
    item: &'a WorldObject,
    grasps: &'a [Isometry3<f64>],
    places: &'a [Isometry3<f64>],
}

impl Task<'_> {
    fn plan(&self, start: &[f64]) -> RoboticsResult<PickPlacePlan> {
        let mut progress = Progress::default();
        let mut picks = self.picks(start)?;
        progress.picks = picks.len();
        // The nearest first.
        picks.sort_by(|a, b| {
            let away = |p: &Pick| max_norm(start, &p.approach[0]);
            away(a).total_cmp(&away(b))
        });
        // A short try for each combination; what is hard is left for later.
        let mut left = Vec::new();
        let mut tried = 0;
        for pick in picks {
            if tried >= self.config.max_combinations {
                break;
            }
            let drops = self.drops(&pick)?;
            progress.drops += drops.len();
            if drops.is_empty() {
                continue;
            }
            let reach = self.reach(start, &pick, FIRST_TRY);
            progress.reached += usize::from(reach.is_some());
            for drop in &drops {
                if reach.is_none() || tried >= self.config.max_combinations {
                    break;
                }
                tried += 1;
                let transfer = self.transfer(&pick, drop, FIRST_TRY);
                if let (Some(reach), Some(transfer)) = (&reach, transfer) {
                    if let Ok(plan) = self.timed(&pick, drop, reach, &transfer) {
                        return Ok(plan);
                    }
                }
            }
            left.push((pick, drops, reach));
        }
        for (pick, drops, reach) in &left {
            let Some(reach) = reach.clone().or_else(|| self.reach(start, pick, 1)) else {
                continue;
            };
            // One place is enough for this much effort.
            if let Some(transfer) = self.transfer(pick, &drops[0], 1) {
                if let Ok(plan) = self.timed(pick, &drops[0], &reach, &transfer) {
                    return Ok(plan);
                }
            }
        }
        let why = match progress {
            Progress { picks: 0, .. } => "no grasp can be reached and lifted",
            Progress { drops: 0, .. } => "no grasp lets the object be put down",
            Progress { reached: 0, .. } => "found no way to a grasp",
            _ => "found no way from a grasp to a place",
        };
        Err(RoboticsError::PlanningError(format!(
            "'{}': {why}",
            self.item.name
        )))
    }

    /// Different arm postures with the tool at `target`, that nearest to
    /// `near` first.
    fn postures(&self, scene: &PlanningScene, near: &[f64], target: &Isometry3<f64>) -> Path {
        let valid = |q: &[f64]| scene.is_state_valid(q);
        let ik = &self.config.ik;
        let found = ik_goals(
            scene.chain(),
            near,
            target,
            ik,
            0..self.config.postures,
            valid,
        );
        let mut different: Path = Vec::new();
        for q in found {
            if different.iter().all(|d| max_norm(d, &q) > 1e-2) {
                different.push(q);
            }
        }
        different
    }

    /// The tool moved by `by` on a straight line from `q`, or as far as it
    /// gets but at least the share `least` of it.
    fn straight(
        &self,
        scene: &PlanningScene,
        q: &[f64],
        least: f64,
        by: impl Fn(&Isometry3<f64>) -> Isometry3<f64>,
    ) -> Option<Path> {
        let target = by(&scene.chain().forward_kinematics(q));
        let path = compute_cartesian_path(scene, q, &[target], &self.config.cartesian).ok()?;
        (path.fraction >= least && scene.is_path_valid(&path.states)).then_some(path.states)
    }

    fn back_off(&self, scene: &PlanningScene, q: &[f64]) -> Option<Path> {
        let (least, most) = self.config.approach;
        let back = Translation3::new(0.0, 0.0, -most);
        self.straight(scene, q, least / most, |tool| tool * back)
    }

    fn raise(&self, scene: &PlanningScene, q: &[f64]) -> Option<Path> {
        let (least, most) = self.config.lift;
        let up = Translation3::new(0.0, 0.0, most);
        self.straight(scene, q, least / most, |tool| up * tool)
    }

    /// `scene`, with the object allowed to touch what it stands on at `pose`.
    /// A straight motion away from there only gets further out of it if both
    /// are convex; see [`Self::raise_off`] for the others.
    fn resting(&self, scene: &PlanningScene, pose: &Isometry3<f64>) -> PlanningScene {
        let item = self.item_at(pose);
        let mut resting = scene.clone();
        for other in scene.objects_near(&item, scene.padding() + REST) {
            resting.allow_objects_touching(&item.name, &other);
        }
        resting
    }

    /// The object held at `q` raised from `pose` with the scene that
    /// [`Self::resting`] gives for that. If it or what it stands on has a
    /// hollow, such as a bin with the object in it, the object made a little
    /// smaller also has to stay clear of that on the way.
    fn raise_off(
        &self,
        holding: &PlanningScene,
        resting: &PlanningScene,
        pose: &Isometry3<f64>,
        q: &[f64],
    ) -> Option<Path> {
        let path = self.raise(resting, q)?;
        let item = self.item_at(pose);
        let below = holding.objects_near(&item, holding.padding() + REST);
        let around = holding.objects().iter();
        let mut around = around.filter(|o| below.contains(&o.name));
        if item.shape.is_convex() && around.all(|o| o.shape.is_convex()) {
            return Some(path);
        }
        let mut strict = holding.clone();
        strict.detach_object(&item.name, q).ok()?;
        strict.add_object(WorldObject {
            shape: smaller(&item.shape),
            ..item.clone()
        });
        let hand = strict.chain().link_names().last()?.clone();
        strict.attach_object(&item.name, &hand, q).ok()?;
        strict.set_padding(strict.padding().min(REST / 2.0));
        strict.is_path_valid(&path).then_some(path)
    }

    fn item_at(&self, pose: &Isometry3<f64>) -> WorldObject {
        WorldObject {
            pose: *pose,
            ..self.item.clone()
        }
    }

    fn picks(&self, start: &[f64]) -> RoboticsResult<Vec<Pick>> {
        let (near, item) = (&self.near, self.item);
        let hand = self.scene.chain().link_names().last();
        let hand = hand.expect("a chain has links").clone();
        let mut picks = Vec::new();
        for (grasp, tool) in self.grasps.iter().enumerate() {
            for q in self.postures(near, start, &(item.pose * tool)) {
                let Some(mut approach) = self.back_off(near, &q) else {
                    continue;
                };
                approach.reverse();
                if !self.scene.is_state_valid(&approach[0]) {
                    continue;
                }
                let mut holding = near.clone();
                holding.attach_object(&item.name, &hand, &q)?;
                let lifting = self.resting(&holding, &item.pose);
                let Some(lift) = self.raise_off(&holding, &lifting, &item.pose, &q) else {
                    continue;
                };
                if holding.is_state_valid(&lift[lift.len() - 1]) {
                    picks.push(Pick {
                        grasp,
                        approach,
                        lift,
                        holding,
                        lifting,
                    });
                }
            }
        }
        Ok(picks)
    }

    fn drops(&self, pick: &Pick) -> RoboticsResult<Vec<Release>> {
        let lifted = &pick.lift[pick.lift.len() - 1];
        let mut drops = Vec::new();
        for (place, pose) in self.places.iter().enumerate() {
            let goal = self.item_at(pose);
            // It may rest on things but not be inside them.
            let inside = WorldObject {
                shape: smaller(&goal.shape),
                ..goal.clone()
            };
            if !pick.holding.objects_near(&inside, 1e-9).is_empty() {
                continue;
            }
            let lowering = self.resting(&pick.holding, pose);
            for q in self.postures(&lowering, lifted, &(pose * self.grasps[pick.grasp])) {
                let Some(mut lower) = self.raise_off(&pick.holding, &lowering, pose, &q) else {
                    continue;
                };
                lower.reverse();
                if !pick.holding.is_state_valid(&lower[0]) {
                    continue;
                }
                let mut placed = pick.holding.clone();
                placed.detach_object(&goal.name, &q)?;
                let Some(retreat) = self.back_off(&placed, &q) else {
                    continue;
                };
                let mut after = self.scene.clone();
                after.add_object(goal.clone());
                if after.is_state_valid(&retreat[retreat.len() - 1]) {
                    drops.push(Release {
                        place,
                        lower,
                        retreat,
                        lowering: lowering.clone(),
                        placed,
                    });
                }
            }
        }
        let away = |d: &Release| path_length(&[lifted.clone(), d.lower[0].clone()]);
        drops.sort_by(|a, b| away(a).total_cmp(&away(b)));
        Ok(drops)
    }

    fn free(&self, scene: &PlanningScene, from: &[f64], to: &[f64], part: usize) -> Option<Path> {
        let config = RrtConnectConfig {
            max_iterations: (self.config.rrt.max_iterations / part).max(1),
            ..self.config.rrt.clone()
        };
        let planner = RrtConnect::new(scene, config).ok()?;
        Some(planner.plan(from, to).ok()?.0)
    }

    fn reach(&self, start: &[f64], pick: &Pick, part: usize) -> Option<Path> {
        self.free(self.scene, start, &pick.approach[0], part)
    }

    fn transfer(&self, pick: &Pick, drop: &Release, part: usize) -> Option<Transfer> {
        let (from, to) = (&pick.lift[pick.lift.len() - 1], &drop.lower[0]);
        let Some(tolerance) = self.config.keep_upright else {
            return self.free(&pick.holding, from, to, part).map(Transfer::Path);
        };
        let upright = ToolConstraint::Axis {
            axis: self.grasps[pick.grasp].rotation.inverse() * Vector3::z(),
            direction: Vector3::z(),
            tolerance,
        };
        let config = ConstrainedRrtConnectConfig {
            max_iterations: (self.config.constrained.max_iterations / part).max(1),
            ..self.config.constrained.clone()
        };
        let planner = ConstrainedRrtConnect::new(&pick.holding, vec![upright], config).ok()?;
        let (path, _) = planner.plan(from, to).ok()?;
        let timed = planner.parameterize(&path, &self.config.timing).ok()?;
        Some(Transfer::Timed(timed.0))
    }

    fn timed(
        &self,
        pick: &Pick,
        drop: &Release,
        reach: &Path,
        transfer: &Transfer,
    ) -> RoboticsResult<PickPlacePlan> {
        let time = |scene: &PlanningScene, path: &Path| {
            Ok::<_, RoboticsError>(parameterize_collision_free(scene, path, &self.config.timing)?.0)
        };
        let transfer = match transfer {
            Transfer::Path(path) => time(&pick.holding, path)?,
            Transfer::Timed(trajectory) => trajectory.clone(),
        };
        let trajectories = [
            (StageKind::Reach, time(self.scene, reach)?),
            (StageKind::Approach, time(&self.near, &pick.approach)?),
            (StageKind::Lift, time(&pick.lifting, &pick.lift)?),
            (StageKind::Transfer, transfer),
            (StageKind::Lower, time(&drop.lowering, &drop.lower)?),
            (StageKind::Retreat, time(&drop.placed, &drop.retreat)?),
        ];
        Ok(PickPlacePlan {
            grasp: pick.grasp,
            place: drop.place,
            stages: trajectories
                .into_iter()
                .map(|(kind, trajectory)| Stage { kind, trajectory })
                .collect(),
        })
    }
}

/// The shape without its outermost [`REST`].
fn smaller(shape: &Shape) -> Shape {
    let less = |v: f64| (v - REST).max(0.0);
    match shape {
        Shape::Sphere { radius } => Shape::Sphere {
            radius: less(*radius),
        },
        Shape::Capsule {
            half_length,
            radius,
        } => Shape::Capsule {
            half_length: *half_length,
            radius: less(*radius),
        },
        Shape::Box { half_extents } => Shape::Box {
            half_extents: half_extents.map(less),
        },
        // Made of cubes that are larger than what is in them already.
        Shape::Voxels(_) => shape.clone(),
        Shape::Mesh(mesh) => {
            let smaller = mesh.shrunk(REST);
            smaller.map_or_else(|_| shape.clone(), |mesh| Shape::Mesh(Arc::new(mesh)))
        }
    }
}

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
    use super::*;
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
        fails([0.5, 0.0, 0.25], &grasps, "put down");
        fails([1.5, 0.0, 0.25], &grasps, "put down");
        fails([0.5, 0.3, 0.25], &[], "no grasp can be reached");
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
