//! An arm at a table with a depth camera beside it. It brings a part to its place, while
//! someone moves the part or it slips out of the hand.

use std::collections::VecDeque;
use std::error::Error;

use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};
use rust_robotics::core::routine::{Attempt, Outcome, Performer, Progress, Routine, Step};
use rust_robotics::manipulation::find::{still_there, surfaces, FindConfig};
use rust_robotics::manipulation::sample_robots::arm6_with_fingers;
use rust_robotics::manipulation::{
    box_grasps, pick, put, Action, Gripper, PlanningScene, RobotModel, Shape, Step as TaskStep,
    Target, Task, TaskConfig, WorldObject,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// One round of the control loop \[s\].
pub const DT: f64 = 0.02;
pub const PART: [f64; 3] = [0.04, 0.06, 0.1];
/// Half the size of the table, and its middle.
const TABLE: [[f64; 3]; 2] = [[0.2, 0.6, 0.1], [0.55, 0.0, 0.1]];
const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
const HAND: [&str; 3] = ["gripper", "left_finger", "right_finger"];
const OPEN: [(&str, f64); 1] = [("finger", 0.045)];

/// What the arm can tell about how things are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fact {
    /// The part is where it was seen.
    Seen,
    /// Something is between the fingers.
    Held,
    /// The part is in its place.
    There,
}

/// All that has to be written down about what to do, also if something goes wrong.
pub fn steps() -> Routine<Fact> {
    Routine::new([
        Step::new("look for the part").gives(Fact::Seen).rounds(3),
        Step::new("take it")
            .needs(Fact::Seen)
            .gives(Fact::Held)
            .rounds(2)
            .within(30.0),
        Step::new("bring it")
            .keeps(Fact::Held)
            .rounds(6)
            .within(30.0),
        Step::new("let go of it")
            .needs(Fact::Held)
            .gives(Fact::There),
    ])
}

/// What happens without the arm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Trouble {
    /// Someone puts the part elsewhere, if it is not in the hand: there, and turned so.
    Moves([f64; 3]),
    /// It slips out of the hand, if it is in it.
    Slips,
    /// Someone takes it away for good.
    Vanishes,
}

pub struct Arm {
    model: RobotModel,
    empty: PlanningScene,
    q: Vec<f64>,
    /// Where the part is, where in the hand if it is there, and what will happen to it.
    pub part: Option<Isometry3<f64>>,
    held: Option<Isometry3<f64>>,
    pub troubles: Vec<(f64, Trouble)>,
    pub goal: Isometry3<f64>,
    /// Where the arm believes that the part is, and in the hand.
    seen: Option<Isometry3<f64>>,
    in_hand: Option<Isometry3<f64>>,
    doing: VecDeque<Action>,
    /// What comes after the hand has opened.
    later: VecDeque<Action>,
    since: f64,
    pub time: f64,
    dice: u64,
}

/// On the table there.
pub fn on_table(x: f64, y: f64, yaw: f64) -> Isometry3<f64> {
    Isometry3::translation(x, y, 2.0 * TABLE[0][2] + 0.5 * PART[2])
        * UnitQuaternion::from_euler_angles(0.0, 0.0, yaw)
}

impl Arm {
    pub fn new(part: Isometry3<f64>, goal: Isometry3<f64>, seed: u64) -> Result<Self> {
        let model = RobotModel::from_urdf_str(&arm6_with_fingers())?;
        let mut empty = PlanningScene::new(model.chain("base_link", "tool0")?);
        let [half_extents, at] = TABLE.map(Vector3::from);
        let shape = Shape::Box { half_extents };
        empty.add_object(WorldObject::new("table", shape, Isometry3::from(at)));
        empty.generate_collision_matrix(10_000, 0.95, 1);
        Ok(Self {
            model,
            empty,
            q: HOME.to_vec(),
            part: Some(part),
            held: None,
            troubles: vec![],
            goal,
            seen: None,
            in_hand: None,
            doing: VecDeque::new(),
            later: VecDeque::new(),
            since: 0.0,
            time: 0.0,
            dice: 88_172_645_463_325_252 ^ (seed << 7),
        })
    }

    /// Do all of it, and tell each step as it begins.
    pub fn run(&mut self, tell: impl Fn(f64, &str)) -> Result<Routine<Fact>> {
        let mut routine = steps();
        loop {
            self.world_goes_on();
            let time = self.time;
            if let Some(now) = routine.now().filter(|now| now.begins) {
                tell(time, now.step);
            }
            let known = routine.setbacks().len();
            let outcome = routine.go_on(self, time);
            for setback in &routine.setbacks()[known..] {
                tell(time, &format!("  {}", setback.why));
            }
            if outcome != Outcome::Busy {
                return Ok(routine);
            }
            self.time += DT;
        }
    }

    /// Whether nothing is in the hand.
    pub fn is_open(&self) -> bool {
        self.held.is_none()
    }

    fn tool(&self) -> Isometry3<f64> {
        self.empty.chain().forward_kinematics(&self.q)
    }

    fn world_goes_on(&mut self) {
        if let Some(held) = self.held {
            self.part = Some(self.tool() * held);
        }
        let now = self.time;
        let due: Vec<_> = self
            .troubles
            .iter()
            .filter(|t| t.0 <= now)
            .copied()
            .collect();
        self.troubles.retain(|t| t.0 > now);
        for (_, trouble) in due {
            match (trouble, self.held) {
                (Trouble::Moves([x, y, yaw]), None) if self.part.is_some() => {
                    self.part = Some(on_table(x, y, yaw));
                }
                (Trouble::Slips, Some(_)) => {
                    self.falls();
                }
                (Trouble::Vanishes, _) => (self.part, self.held) = (None, None),
                _ => {}
            }
        }
    }

    /// Out of the hand and straight down, but not off the table.
    fn falls(&mut self) {
        self.held = None;
        self.part = self.part.map(|part| {
            let p = part.translation;
            let [half, at] = TABLE;
            let within = |k: usize, x: f64| x.clamp(at[k] - half[k] + 0.06, at[k] + half[k] - 0.06);
            let ahead = part.rotation * Vector3::x();
            on_table(within(0, p.x), within(1, p.y), ahead.y.atan2(ahead.x))
        });
    }

    fn even(&mut self) -> f64 {
        self.dice ^= self.dice << 13;
        self.dice ^= self.dice >> 7;
        self.dice ^= self.dice << 17;
        (self.dice >> 12) as f64 / (1_u64 << 52) as f64
    }

    /// What the depth camera gives, 160 x 120 points that are off by 3 mm at 1 m. The arm is
    /// not in the picture: it looks only while that is out of the way.
    fn picture(&mut self) -> (Point3<f64>, Vec<Point3<f64>>) {
        let eye = Point3::new(1.15, 0.0, 0.95);
        let ahead = Point3::new(0.55, 0.0, 0.2) - eye;
        let turn = UnitQuaternion::face_towards(&ahead, &Vector3::z());
        let part = self.part.map(|pose| (0.5 * Vector3::from(PART), pose));
        let [half, at] = TABLE.map(Vector3::from);
        let solids: Vec<_> = part
            .into_iter()
            .chain([(half, Isometry3::from(at))])
            .collect();
        let mut points = vec![];
        for k in 0..160 * 120 {
            let (u, v) = (f64::from(k % 160) - 79.5, f64::from(k / 160) - 59.5);
            let ray = turn * Vector3::new(u / 100.0, v / 100.0, 1.0);
            let away = |(half, pose): &(Vector3<f64>, Isometry3<f64>)| {
                let from = pose.inverse_transform_point(&eye);
                let ray = pose.inverse_transform_vector(&ray);
                let (mut near, mut far) = (0.0_f64, f64::INFINITY);
                for k in 0..3 {
                    let (a, b) = ((-half[k] - from[k]) / ray[k], (half[k] - from[k]) / ray[k]);
                    (near, far) = (near.max(a.min(b)), far.min(a.max(b)));
                }
                (near < far).then_some(near)
            };
            if let Some(z) = solids.iter().filter_map(away).min_by(f64::total_cmp) {
                let off = (0..12).map(|_| self.even()).sum::<f64>() - 6.0;
                points.push(eye + ray * (z + off * (0.001 + 0.002 * z * z)));
            }
        }
        (eye, points)
    }

    fn look(&mut self) -> Option<Isometry3<f64>> {
        let (eye, points) = self.picture();
        let all = surfaces(&eye, &points, &FindConfig::default());
        let size = Vector3::from(PART);
        let bodies = all.iter().flat_map(|s| &s.bodies);
        let mut pose = bodies.filter_map(|b| b.as_box(&size, 0.012)).next()?;
        // The same from both ends, so it may just as well be the right way up.
        if (pose.rotation * Vector3::z()).z < 0.0 {
            pose.rotation *=
                UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        }
        Some(pose)
    }

    /// Everything around as the arm knows it.
    fn scene(&self) -> Result<PlanningScene> {
        let mut scene = self.empty.clone();
        let (part, held) = (self.seen, self.in_hand);
        if let Some(pose) = held.map(|held| self.tool() * held).or(part) {
            let shape = Shape::Box {
                half_extents: 0.5 * Vector3::from(PART),
            };
            scene.add_object(WorldObject::new("part", shape, pose));
        }
        if held.is_some() {
            for link in HAND {
                scene.allow_object_collision(link, "part")?;
            }
            scene.attach_object("part", "tool0", &self.q)?;
        }
        Ok(scene)
    }

    fn plan(&self, steps: Vec<TaskStep>, seed: usize) -> Result<VecDeque<Action>> {
        let scene = self.scene()?;
        let gripper = Gripper::new(&self.model, &HAND, &OPEN, &[("finger", 0.0)])?;
        let mut config = TaskConfig::default();
        (config.ik.seed, config.rrt.seed) = (seed as u64 + 1, seed as u64 + 1);
        let plan = Task::new(&scene, gripper, steps, config)?.plan(&self.q)?;
        Ok(plan.actions.into_iter().map(|(_, action)| action).collect())
    }

    fn begin(&mut self, attempt: &Attempt) -> Result<()> {
        let (near, far) = ((0.02, 0.05), (0.03, 0.08));
        let home = TaskStep::go(Target::Joints(vec![HOME.to_vec()]));
        let open = OPEN.map(|(name, at)| (name.to_string(), at)).to_vec();
        self.since = self.time;
        self.later.clear();
        self.doing = match attempt.step {
            "look for the part" => {
                // Out of the picture first.
                (self.seen, self.in_hand) = (None, None);
                self.plan(vec![TaskStep::Fingers(open), home], attempt.before)?
            }
            "take it" => {
                self.in_hand = None;
                let mut steps = vec![TaskStep::Fingers(open)];
                let grasps = box_grasps(&(0.5 * Vector3::from(PART)), 0.08, 0.02);
                steps.extend(pick("part", grasps, far, near));
                self.plan(steps, attempt.before)?
            }
            "bring it" => {
                // Turned as is best for the hand, and just above the table.
                let turned = (0..8).map(|k| {
                    let yaw = f64::from(k) * std::f64::consts::FRAC_PI_4;
                    let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, yaw);
                    Isometry3::translation(0.0, 0.0, 0.002) * self.goal * turn
                });
                let mut steps = put(turned.collect(), None, near, far);
                steps.push(home);
                let mut all = self.plan(steps, attempt.before)?;
                let opens = |a: &Action| matches!(a, Action::Detach(_) | Action::Fingers { .. });
                self.later = all.split_off(all.iter().position(opens).unwrap_or(all.len()));
                all
            }
            _ => return Err("nothing was planned for that".into()),
        };
        Ok(())
    }

    /// Follow what was planned, and say whether something of that is left.
    fn follow(&mut self) -> bool {
        let Some(action) = self.doing.front().cloned() else {
            return false;
        };
        let (gone, tool) = (self.time - self.since, self.tool());
        match &action {
            Action::Free(way) | Action::Straight(way) => {
                let k = way.times.partition_point(|&t| t < gone);
                self.q.clone_from(&way.positions[k.min(way.len() - 1)]);
            }
            Action::Fingers { .. } if self.held.is_some() => self.falls(),
            Action::Fingers { .. } => {}
            Action::Attach(_) => {
                self.in_hand = self.seen.map(|part| tool.inverse() * part);
                // It holds the part if that is where it is believed to be.
                let part = self.part.map(|part| tool.inverse() * part);
                self.held = part.zip(self.in_hand).and_then(|(is, believed)| {
                    let off = is.translation.vector - believed.translation.vector;
                    (off.norm() < 0.015).then_some(is)
                });
            }
            Action::Detach(_) => {
                self.seen = self.in_hand.take().map(|held| tool * held);
                if self.held.take().is_some() {
                    // It drops the last bit.
                    self.part = self.part.map(|mut part| {
                        part.translation.z = on_table(0.0, 0.0, 0.0).translation.z;
                        part
                    });
                }
            }
        }
        if gone >= action.duration() {
            self.doing.pop_front();
            self.since = self.time;
        }
        true
    }
}

impl Performer<Fact> for Arm {
    fn is_true(&mut self, fact: Fact) -> bool {
        match fact {
            Fact::Seen => self.seen.is_some_and(|pose| {
                let (eye, points) = self.picture();
                still_there(&eye, &points, &pose, &Vector3::from(PART), 0.01) != Some(false)
            }),
            // The fingers are apart, though it closed them.
            Fact::Held => self.in_hand.is_some() && self.held.is_some(),
            Fact::There => {
                let at = self.look().map(|part| part.translation.vector);
                at.is_some_and(|at| (at - self.goal.translation.vector).norm() < 0.02)
            }
        }
    }

    fn go_on(&mut self, attempt: &Attempt) -> Progress {
        if attempt.begins {
            if attempt.step == "let go of it" {
                self.doing = std::mem::take(&mut self.later);
                self.since = self.time;
            } else if let Err(e) = self.begin(attempt) {
                return Progress::Failed(e.to_string());
            }
        }
        if self.follow() {
            return Progress::Busy;
        }
        if attempt.step == "look for the part" {
            self.seen = self.look();
        }
        Progress::Done
    }

    fn describe(&self, fact: Fact) -> String {
        match fact {
            Fact::Seen => "no part to be seen there",
            Fact::Held => "the hand is empty",
            Fact::There => "the part is not in its place",
        }
        .into()
    }
}
