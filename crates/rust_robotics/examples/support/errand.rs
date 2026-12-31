//! A made-up building of two storeys with stairs, a lift and a door, and a robot on four
//! legs with an arm that fetches something from upstairs.

use std::collections::VecDeque;
use std::error::Error;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::core::Point3D;
use rust_robotics::manipulation::cartesian::{compute_cartesian_path, CartesianConfig};
use rust_robotics::manipulation::mobile::{open, MovingBase, OpenConfig, Opening, Way, MAP};
use rust_robotics::manipulation::sample_robots::DOG_WITH_ARM_URDF;
use rust_robotics::manipulation::time_parameterization::{
    parameterize_collision_free, JointTrajectory, TimeParameterizationConfig,
};
use rust_robotics::manipulation::{
    box_grasps, pick, put, Action, Gripper, IkConfig, KinematicChain, PlanningScene, RobotModel,
    RrtConnect, RrtConnectConfig, Shape, Step as TaskStep, Task, TaskConfig, WorldObject,
};
use rust_robotics::navigation::terrain::{TerrainConfig, TerrainGoal, TerrainNavigator};
use rust_robotics::navigation::NavigationStatus;
use rust_robotics::planning::storeys::{route, Landing, Lift, Pace, Route, Stage};
use rust_robotics::planning::walker::{LegsConfig, Speed, Stance, Trunk, Walker};

use super::building::{survey, turn, Solid, Trip, EDGE, RAMPS, SIZE, STEPS, STOREY, TREAD};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// The arm folded on the back.
pub const HOME: [f64; 6] = [0.0, -1.35, 2.6, 0.0, 0.3, 0.0];
const HAND: [&str; 3] = ["hand", "left_finger", "right_finger"];
const OPEN: f64 = 0.035;
/// So far from everything body and arm stay, but for what they are to touch \[m\].
const SPARE: f64 = 0.02;
/// Between two of the pictures, and calls of the navigator \[s\].
pub const DT: f64 = 0.05;

/// Something with the edges along x, y and z: low and high corner.
pub type Block = (&'static str, [f64; 3], [f64; 3]);

/// The shaft of the lift, from y to y, and how far it is from the edge of the storey.
pub const SHAFT: [f64; 2] = [1.0, 3.0];
pub const SHAFT_END: f64 = EDGE + 1.7;
/// Its doorways, and that of the room upstairs.
pub const LIFT_DOOR: [f64; 2] = [1.5, 2.5];
pub const ROOM_DOOR: [f64; 2] = [5.5, 6.5];
/// The wall of the room, its door with the hinge, and a bar on it.
pub const WALL: [f64; 2] = [5.0, 5.1];
pub const HINGE: [f64; 2] = [5.05, 5.54];
pub const DOOR: Block = (
    "door",
    [5.03, 5.55, STOREY + 0.01],
    [5.07, 6.48, STOREY + 2.05],
);
pub const BAR: Block = (
    "bar",
    [5.115, 6.36, STOREY + 0.75],
    [5.135, 6.38, STOREY + 1.05],
);
pub const BUTTON: Block = (
    "button",
    [SHAFT_END, 2.72, 0.95],
    [SHAFT_END + 0.02, 2.78, 1.01],
);
/// Where the thing is that it fetches, and where that goes.
pub const TABLE: Block = ("table", [0.9, 5.2, STOREY], [1.5, 6.8, STOREY + 0.6]);
pub const BENCH: Block = ("bench", [15.2, 8.6, 0.0], [15.8, 9.8, 0.55]);
pub const THING: [f64; 3] = [0.05, 0.16, 0.12];

/// What stands still in the building.
pub fn walls() -> Vec<Block> {
    let [w, d] = SIZE;
    let (top, up) = (5.0, STOREY);
    let [y0, y1] = SHAFT;
    let [a, b] = LIFT_DOOR;
    let [c, e] = ROOM_DOOR;
    let x = SHAFT_END;
    let mut all = vec![
        ("floor", [-0.2, -0.2, -0.2], [w + 0.2, d + 0.2, 0.0]),
        ("storey", [0.0, 0.0, up - 0.2], [EDGE, d, up]),
        ("west", [-0.2, -0.2, 0.0], [0.0, d + 0.2, top]),
        ("east", [w, -0.2, 0.0], [w + 0.2, d + 0.2, top]),
        ("south", [0.0, -0.2, 0.0], [w, 0.0, top]),
        ("north", [0.0, d, 0.0], [w, d + 0.2, top]),
        ("room, south", [WALL[0], 0.0, up], [WALL[1], c, top]),
        ("room, north", [WALL[0], e, up], [WALL[1], d, top]),
        ("room, above", [WALL[0], c, up + 2.1], [WALL[1], e, top]),
        // The lift opens to the hall below and to the storey above.
        ("shaft, south", [EDGE, y0, 0.0], [x, y0 + 0.1, top]),
        ("shaft, north", [EDGE, y1 - 0.1, 0.0], [x, y1, top]),
        (
            "shaft, back below",
            [EDGE, y0, 0.0],
            [EDGE + 0.1, y1, up - 0.05],
        ),
        ("shaft, front above", [x - 0.1, y0, 2.1], [x, y1, top]),
        ("shaft, left below", [x - 0.1, y0, 0.0], [x, a, 2.1]),
        ("shaft, right below", [x - 0.1, b, 0.0], [x, y1, 2.1]),
        ("shaft, left above", [EDGE, y0, up], [EDGE + 0.1, a, top]),
        ("shaft, right above", [EDGE, b, up], [EDGE + 0.1, y1, top]),
        ("shaft, above", [EDGE, a, up + 2.1], [EDGE + 0.1, b, top]),
        ("rack", [14.2, 5.0, 0.0], [17.0, 6.0, 4.3]),
        TABLE,
        BENCH,
    ];
    let names = [
        "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14",
    ];
    all.extend((1..STEPS).zip(names).map(|(k, name)| {
        let front = EDGE + TREAD * (STEPS - k) as f64;
        let high = STOREY * k as f64 / STEPS as f64;
        let [y0, y1] = RAMPS[1];
        (name, [front - TREAD, y0, 0.0], [front, y1, high])
    }));
    all
}

fn object((name, low, high): &Block) -> WorldObject {
    let (low, high) = (Vector3::from(*low), Vector3::from(*high));
    let half_extents = 0.5 * (high - low);
    let pose = Isometry3::from(0.5 * (high + low));
    WorldObject::new(*name, Shape::Box { half_extents }, pose)
}

/// Points for each turn and ring of the scanner that made the map.
pub const SURVEY: usize = 720;

/// What the map is made of.
pub fn known() -> Vec<Solid> {
    let blocks = walls().into_iter();
    blocks.map(|(_, a, b)| Solid::block(a, b)).collect()
}

/// What can be chosen.
#[derive(Debug, Clone, Copy)]
pub struct Settings {
    pub from: Stance,
    /// How long the lift takes to come and to let the robot in and out, as it is told \[s\].
    pub wait: f64,
    /// Seconds, to see how long it thinks.
    pub clock: fn() -> f64,
}

/// All of it at one time.
#[derive(Debug, Clone)]
pub struct Moment {
    pub time: f64,
    pub what: &'static str,
    /// Middle of the body on the ground that it is above, and its heading.
    pub stance: Stance,
    pub trunk: Trunk,
    pub feet: Vec<Point3D>,
    pub arm: [f64; 6],
    /// How far each finger is open \[m\].
    pub finger: f64,
    /// How far the door is turned \[rad\].
    pub door: f64,
    pub thing: Isometry3<f64>,
    /// How far the doors of the lift are open below and above, from 0 to 1, and how high
    /// its floor is \[m\].
    pub lift: [f64; 2],
    pub cabin: f64,
    /// The way that it follows on foot, or that of the hand.
    pub way: Arc<Vec<Point3D>>,
    pub by_hand: bool,
    /// Where the feet in the air are to land.
    pub steps: Vec<Option<Point3D>>,
    /// The speed that the controller asked for, and that of the body.
    pub sent: Speed,
    pub speed: Speed,
}

impl Moment {
    /// The body as the feet carry it.
    pub fn body(&self) -> Isometry3<f64> {
        let p = self.stance.position;
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.stance.yaw);
        let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -self.trunk.ahead.atan());
        let left = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), self.trunk.left.atan());
        Isometry3::from_parts(
            Translation3::new(p.x, p.y, self.trunk.ground),
            turn * ahead * left,
        )
    }
}

/// The robot and the building while it is at work.
pub struct Errand {
    known: Vec<Solid>,
    navigator: TerrainNavigator,
    lift: Lift,
    model: RobotModel,
    /// The arm alone, on the body.
    arm: KinematicChain,
    walker: Walker,
    now: Moment,
    /// Where the thing is in the hand.
    held: Option<Isometry3<f64>>,
    pub moments: Vec<Moment>,
    /// The ways that it chose.
    pub routes: Vec<Route>,
    /// How long it thought about each motion of the arm \[s\].
    pub thought: Vec<(&'static str, f64)>,
    clock: fn() -> f64,
    jobs: VecDeque<Job>,
    /// While it walks: that, and the door.
    trip: Option<(Trip, Vec<Solid>)>,
}

/// What is to be done one after the other.
#[derive(Debug, Clone)]
enum Job {
    /// By the way that takes the least time.
    GoBest(&'static str, Point3D, f64),
    Walk(&'static str, Point3D, f64),
    Ride(usize, usize),
    OpenDoor,
    /// In front of the table.
    ToTable,
    Take,
    Put,
}

impl Errand {
    #[allow(dead_code)]
    pub fn new(settings: Settings) -> Result<Self> {
        Self::on_map(settings, survey(&known(), SURVEY))
    }

    /// With what a scanner saw of the building before.
    pub fn on_map(settings: Settings, mut points: Vec<Point3D>) -> Result<Self> {
        let from = settings.from;
        let known = known();
        // The floor of the lift, where it stops.
        for i in 0..72 {
            for j in 0..72 {
                let x = EDGE - 0.02 + 0.025 * f64::from(i);
                let y = SHAFT[0] + 0.1 + 0.025 * f64::from(j);
                points.extend([0.0, STOREY].map(|z| Point3D::new(x, y, z)));
            }
        }
        let mut config = TerrainConfig::default();
        config.navigator.robot_radius = 0.34;
        config.ground.resolution = 0.05;
        config.ground.max_step = 0.18;
        config.ground.robot_height = 0.75;
        let navigator = TerrainNavigator::new(config, points)?;
        let walker = Walker::new(LegsConfig::quadruped(), navigator.map(), from)?;
        let middle = 0.5 * (LIFT_DOOR[0] + LIFT_DOOR[1]);
        let landing = |x: f64, z: f64| Landing {
            before: Point3D::new(x, middle, z),
            inside: Point3D::new(0.5 * (EDGE + SHAFT_END), middle, z),
        };
        let lift = Lift {
            landings: vec![landing(SHAFT_END + 0.9, 0.0), landing(EDGE - 0.9, STOREY)],
            wait: settings.wait,
            ride: 6.0,
        };
        let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF)?;
        let now = Moment {
            time: 0.0,
            what: "",
            stance: from,
            trunk: walker.trunk(),
            feet: vec![],
            arm: HOME,
            finger: 0.0,
            door: 0.0,
            thing: Isometry3::translation(
                TABLE.2[0] - 0.1,
                0.5 * (TABLE.1[1] + TABLE.2[1]),
                TABLE.2[2] + 0.5 * THING[2] + 0.001,
            ),
            lift: [0.0, 0.0],
            cabin: 0.0,
            way: Arc::default(),
            by_hand: false,
            steps: vec![],
            sent: Speed::default(),
            speed: Speed::default(),
        };
        let door = Point3D::new(WALL[1] + 1.0, 0.5 * (ROOM_DOOR[0] + ROOM_DOOR[1]), STOREY);
        let bench = Point3D::new(BENCH.1[0] - 0.75, 0.5 * (BENCH.1[1] + BENCH.2[1]), 0.0);
        let jobs = [
            Job::GoBest("goes to the room", door, PI),
            Job::OpenDoor,
            Job::ToTable,
            Job::Take,
            Job::GoBest("brings it down", bench, 0.0),
            Job::Put,
        ];
        Ok(Self {
            known,
            navigator,
            lift,
            arm: model.chain("body", "tool0")?,
            model,
            walker,
            now,
            held: None,
            moments: vec![],
            routes: vec![],
            thought: vec![],
            clock: settings.clock,
            jobs: jobs.into(),
            trip: None,
        })
    }

    /// Take a picture, a period after the last one.
    fn keep(&mut self) {
        self.now.trunk = self.walker.trunk();
        let feet = self.walker.feet().iter();
        self.now.feet = feet.clone().map(|f| f.position).collect();
        self.now.steps = feet.map(|f| f.going.map(|g| g.0)).collect();
        if let Some(held) = &self.held {
            self.now.thing = self.now.body() * self.arm.forward_kinematics(&self.now.arm) * held;
        }
        self.moments.push(self.now.clone());
        self.now.time += DT;
    }

    /// The door for the lidar, in pieces.
    fn door_now(&self) -> Vec<Solid> {
        let (sin, cos) = self.now.door.sin_cos();
        let long = DOOR.2[1] - HINGE[1];
        let piece = |k: usize| {
            let along = long * (k as f64 + 0.5) / 12.0;
            let (x, y) = (HINGE[0] - along * sin, HINGE[1] + along * cos);
            let r = 0.04;
            Solid::block([x - r, y - r, DOOR.1[2]], [x + r, y + r, DOOR.2[2]])
        };
        (0..12).map(piece).collect()
    }

    /// One period of walking, as the navigator says. Whether it goes on.
    fn walk(&mut self) -> Result<bool> {
        let Some((trip, door)) = &mut self.trip else {
            return Ok(false);
        };
        let Some(step) = trip.step(&self.known, &mut self.navigator, |_| door.clone())? else {
            self.trip = None;
            if self.navigator.status() != NavigationStatus::Reached {
                return Err(format!("{}: {}", self.now.what, self.navigator.explain()).into());
            }
            return Ok(false);
        };
        let before = self.now.stance.yaw;
        self.now.stance = Stance {
            position: step.position,
            yaw: step.yaw,
        };
        self.now.sent = Speed::ahead(step.sent.0, step.sent.1);
        self.now.speed = Speed::ahead(step.speed, wrap(step.yaw - before) / DT);
        self.walker.clone_from(trip.walker().ok_or("it walks")?);
        let way = self.navigator.way();
        if *self.now.way != way {
            self.now.way = Arc::new(way);
        }
        self.now.by_hand = false;
        self.keep();
        Ok(true)
    }

    /// Does a little more, and says whether something is left to do.
    pub fn go_on(&mut self) -> Result<bool> {
        if self.trip.is_some() && self.walk()? {
            return Ok(true);
        }
        let Some(job) = self.jobs.pop_front() else {
            return Ok(false);
        };
        match job {
            Job::GoBest(what, to, yaw) => self.go_by_the_best_way(what, to, yaw)?,
            Job::Walk(what, position, yaw) => {
                self.now.what = what;
                let yaw = Some(yaw);
                self.navigator.set_goal(TerrainGoal { position, yaw })?;
                let trip = Trip::go_on(self.now.stance, self.walker.clone());
                self.trip = Some((trip, self.door_now()));
            }
            Job::Ride(from, to) => self.ride(from, to)?,
            Job::OpenDoor => self.open_door()?,
            Job::ToTable => {
                let table = Point3D::new(TABLE.2[0] + 0.75, self.now.thing.translation.y, STOREY);
                self.jobs.push_front(Job::Walk("goes in", table, PI));
            }
            Job::Take => self.handle("takes the box", None)?,
            Job::Put => {
                // Above the middle of the bench, near its edge.
                let high = 0.5 * (BENCH.2[2] - BENCH.1[2] + THING[2]) + 0.001;
                let x = 0.12 - 0.5 * (BENCH.2[0] - BENCH.1[0]);
                self.handle("puts it down", Some(Isometry3::translation(x, 0.0, high)))?;
            }
        }
        Ok(true)
    }

    /// Everything around for the arm, with the body on joints too.
    fn scene(&self, finger: f64) -> Result<PlanningScene> {
        let at = self.now.stance.position;
        let mut base = MovingBase::within([at.x - 2.5, at.y - 2.5], [at.x + 2.5, at.y + 2.5]);
        base.ground = at.z;
        let model = self.model.on_moving_base(&base)?;
        let mut scene =
            PlanningScene::new(model.chain_with(MAP, "tool0", &[("finger", finger)])?);
        for block in walls().iter().chain([&BUTTON]) {
            scene.add_object(object(block));
        }
        for block in [DOOR, BAR] {
            let mut part = object(&block);
            part.pose = door_way(self.now.door).at(&part.pose, 1.0);
            scene.add_object(part);
        }
        // Each shut as far as it is.
        let (a, b) = (LIFT_DOOR[0], LIFT_DOOR[1]);
        let ends = [
            ("lift below", SHAFT_END - 0.08, 0.0),
            ("lift above", EDGE + 0.02, STOREY),
        ];
        for ((name, x, z), open) in ends.into_iter().zip(self.now.lift) {
            if open < 1.0 {
                scene.add_object(object(&(name, [x, a, z], [x + 0.06, b, z + 2.1])));
            }
        }
        if let Some(held) = &self.held {
            let pose = self.now.body() * self.arm.forward_kinematics(&self.now.arm) * held;
            scene.add_object(WorldObject::new("thing", thing(), pose));
            self.hand_touches(&mut scene, "thing")?;
            scene.attach_object("thing", "tool0", &self.state())?;
        } else {
            scene.add_object(WorldObject::new("thing", thing(), self.now.thing));
        }
        scene.generate_collision_matrix(2000, 0.95, 1);
        // The feet carry the body a little askew, and nothing is exactly where it should be.
        scene.set_padding(SPARE);
        for part in [DOOR.0, BAR.0] {
            for (name, ..) in walls() {
                // It is hung there.
                scene.allow_objects_touching(part, name);
            }
        }
        Ok(scene)
    }

    fn hand_touches(&self, scene: &mut PlanningScene, name: &str) -> Result<()> {
        for link in HAND {
            scene.allow_object_collision(link, name)?;
        }
        Ok(())
    }

    /// Body and arm as one state.
    fn state(&self) -> Vec<f64> {
        let s = self.now.stance;
        let mut q = vec![s.position.x, s.position.y, wrap(s.yaw)];
        q.extend(self.now.arm);
        q
    }

    /// Move body and arm along these states, with the legs below. Checked in `scene`.
    fn play(&mut self, scene: &PlanningScene, way: &JointTrajectory) -> Result<()> {
        // What it holds may be put down, so without anything to spare.
        let mut scene = scene.clone();
        scene.set_padding(0.0);
        let hand = |q: &Vec<f64>| -> Point3D {
            let p = scene.chain().forward_kinematics(q).translation;
            Point3D::new(p.x, p.y, p.z)
        };
        let some = way.positions.iter().step_by((way.len() / 60).max(1));
        self.now.way = Arc::new(some.chain(way.positions.last()).map(hand).collect());
        self.now.by_hand = true;
        let end = (way.duration() / DT).ceil() as usize;
        for k in 1..=end {
            let q = at(way, k as f64 * DT);
            if !scene.is_state_valid(&q) {
                return Err(
                    format!("{}: collision at {:.2} s", self.now.what, self.now.time).into(),
                );
            }
            let before = self.now.stance;
            let position = Point3D::new(q[0], q[1], before.position.z);
            let turn = wrap(q[2] - before.yaw);
            let (dx, dy) = (q[0] - before.position.x, q[1] - before.position.y);
            let (sin, cos) = before.yaw.sin_cos();
            let speed = Speed {
                ahead: (dx * cos + dy * sin) / DT,
                left: (dy * cos - dx * sin) / DT,
                turn: turn / DT,
            };
            self.now.stance = Stance {
                position,
                yaw: q[2],
            };
            (self.now.speed, self.now.sent) = (speed, speed);
            self.now.arm.copy_from_slice(&q[3..]);
            let stance = self.now.stance;
            self.walker
                .update(self.navigator.map(), stance, speed, DT)?;
            self.keep();
        }
        Ok(())
    }

    /// Stand for so long, while something else goes on, from 0 to 1.
    fn stand(&mut self, time: f64, mut goes: impl FnMut(&mut Moment, f64)) -> Result<()> {
        (self.now.sent, self.now.speed) = Default::default();
        let n = (time / DT).round().max(1.0) as usize;
        for k in 1..=n {
            goes(&mut self.now, k as f64 / n as f64);
            let mut stance = self.now.stance;
            // In the lift the ground rises, and the feet with it.
            stance.position.z = self.now.stance.position.z;
            self.walker
                .update(self.navigator.map(), stance, Speed::default(), DT)?;
            self.keep();
        }
        Ok(())
    }

    /// Over there without touching anything, body and arm.
    fn go(&mut self, to: &[f64]) -> Result<()> {
        let scene = self.scene(self.now.finger)?;
        let start = self.state();
        let t = (self.clock)();
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default())?;
        let mut to = to.to_vec();
        to[2] = start[2] + wrap(to[2] - start[2]);
        let path = planner.plan(&start, &to)?.0;
        self.thought.push((self.now.what, (self.clock)() - t));
        let way = timed(&scene, &path)?;
        self.play(&scene, &way)
    }

    /// The arm back to its place on the back.
    fn fold(&mut self) -> Result<()> {
        let mut q = self.state();
        q[3..].copy_from_slice(&HOME);
        self.go(&q)
    }

    /// Push the button, with the hand shut.
    fn press(&mut self) -> Result<()> {
        self.now.what = "calls the lift";
        let mut scene = self.scene(0.0)?;
        self.hand_touches(&mut scene, BUTTON.0)?;
        // It is close to the wall then, which it does not reach.
        self.hand_touches(&mut scene, "shaft, right below")?;
        let (a, b) = (Vector3::from(BUTTON.1), Vector3::from(BUTTON.2));
        let mut middle = 0.5 * (a + b);
        // The fingers reach 15 mm further than the tool, and push it in by 10.
        middle.x = BUTTON.2[0] + 0.005;
        // Towards the wall, the way the tool points.
        let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -FRAC_PI_2);
        let on = Isometry3::from_parts(middle.into(), ahead);
        let before = on * Translation3::new(0.0, 0.0, -0.08);
        let start = self.state();
        let t = (self.clock)();
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default())?;
        let (path, _) = planner.plan_to_pose(&start, &before, &IkConfig::default(), 8)?;
        let push = CartesianConfig::default();
        let there = compute_cartesian_path(&scene, &path[path.len() - 1], &[on], &push)?;
        if there.fraction < 1.0 {
            return Err(format!("the button: {:?}", there.stopped_because).into());
        }
        self.thought.push((self.now.what, (self.clock)() - t));
        let mut back = there.states.clone();
        back.reverse();
        for (path, wait) in [(path, 0.0), (there.states, 0.3), (back, 0.0)] {
            let way = timed(&scene, &path)?;
            self.play(&scene, &way)?;
            if wait > 0.0 {
                self.stand(wait, |_, _| ())?;
            }
        }
        self.fold()
    }

    /// Up or down by the lift, from in front of its doors.
    fn ride(&mut self, from: usize, to: usize) -> Result<()> {
        self.press()?;
        self.now.what = "waits for the lift";
        let landing = self.lift.landings[from];
        let ground = landing.before.z;
        let away = self.now.cabin - ground;
        self.stand(2.0, |now, q| now.cabin = ground + away * (1.0 - ease(q)))?;
        self.stand(1.5, |now, q| now.lift[from] = ease(q))?;
        self.now.what = "takes the lift";
        let inside = landing.inside;
        let ahead = (inside.y - landing.before.y).atan2(inside.x - landing.before.x);
        let mut q = self.state();
        q[..3].copy_from_slice(&[inside.x, inside.y, ahead]);
        self.go(&q)?;
        self.stand(1.5, |now, q| now.lift[from] = 1.0 - ease(q))?;
        let end = self.lift.landings[to];
        let rise = end.before.z - ground;
        let time = self.lift.ride;
        let feet = self.walker.clone();
        let n = (time / DT).round() as usize;
        for k in 1..=n {
            let up = rise * ease(k as f64 / n as f64);
            self.now.cabin = ground + up;
            self.now.stance.position.z = ground + up;
            // They stand on its floor.
            self.walker = feet.lifted(up);
            self.keep();
        }
        self.stand(1.5, |now, q| now.lift[to] = ease(q))?;
        q[..2].copy_from_slice(&[end.before.x, end.before.y]);
        q[2] = (end.before.y - inside.y).atan2(end.before.x - inside.x);
        self.go(&q)?;
        self.stand(0.05, |_, _| ())
    }

    /// Go somewhere by the way that takes the least time.
    fn go_by_the_best_way(&mut self, what: &'static str, to: Point3D, yaw: f64) -> Result<()> {
        let from = self.now.stance.position;
        let lifts = std::slice::from_ref(&self.lift);
        let found = route(self.navigator.map(), lifts, from, to, Pace::default())?;
        let n = found.stages.len();
        let jobs = found
            .stages
            .iter()
            .enumerate()
            .map(|(k, stage)| match stage {
                Stage::Ride { from, to, .. } => Job::Ride(*from, *to),
                Stage::Go(_) if k + 1 == n => Job::Walk(what, to, yaw),
                Stage::Go(way) => {
                    let end = way[way.len() - 1];
                    let cabin = self.lift.landings[0].inside;
                    Job::Walk(what, end, (cabin.y - end.y).atan2(cabin.x - end.x))
                }
            });
        for job in jobs.collect::<Vec<_>>().into_iter().rev() {
            self.jobs.push_front(job);
        }
        self.routes.push(found);
        Ok(())
    }

    /// Open the door of the room and hold on to it until it is.
    fn open_door(&mut self) -> Result<()> {
        self.now.what = "opens the door";
        let scene = self.scene(OPEN)?;
        let middle = object(&BAR).pose.translation.vector;
        // The hand level, its fingers left and right of the bar, from several sides.
        let grips = [0.0, 0.4, -0.4, 0.8, -0.8].map(|yaw: f64| {
            let ahead = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -FRAC_PI_2);
            let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw);
            let twist = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), FRAC_PI_2);
            Isometry3::from_parts(middle.into(), turn * ahead * twist)
        });
        let opening = Opening {
            parts: vec![DOOR.0.into(), BAR.0.into()],
            way: door_way(1.5),
            grips: grips.to_vec(),
        };
        let t = (self.clock)();
        let plan = open(
            &scene,
            &HAND,
            &self.state(),
            &opening,
            &OpenConfig::default(),
        )?;
        self.thought.push((self.now.what, (self.clock)() - t));

        let mut touching = scene.clone();
        for part in [DOOR.0, BAR.0] {
            self.hand_touches(&mut touching, part)?;
        }
        touching.allow_objects_touching(DOOR.0, BAR.0);
        self.stand(0.3, |now, q| now.finger = OPEN * q)?;
        self.play(&scene, &timed(&scene, &plan.approach)?)?;
        self.play(&touching, &timed(&touching, &plan.reach)?)?;
        self.stand(0.4, |now, q| now.finger = OPEN + (0.01 - OPEN) * q)?;
        let hold = self.state();
        let mut held = touching.clone();
        for part in [DOOR.0, BAR.0] {
            held.attach_object(part, "tool0", &hold)?;
        }
        let first = self.moments.len();
        self.play(&held, &timed(&held, &plan.swing)?)?;
        let turned = |m: &Moment| {
            let tool = m.body() * self.arm.forward_kinematics(&m.arm);
            let p = tool.translation.vector;
            (HINGE[0] - p.x).atan2(p.y - HINGE[1])
        };
        let shut = turned(&self.moments[first - 1]);
        let angles: Vec<f64> = self.moments[first..]
            .iter()
            .map(|m| turned(m) - shut)
            .collect();
        for (moment, angle) in self.moments[first..].iter_mut().zip(&angles) {
            moment.door = *angle;
        }
        self.now.door = angles[angles.len() - 1];
        self.stand(0.4, |now, q| now.finger = 0.01 + (OPEN - 0.01) * q)?;
        let end = self.state();
        for part in [DOOR.0, BAR.0] {
            held.detach_object(part, &end)?;
        }
        self.play(&held, &timed(&held, &plan.leave)?)?;
        // Past the door, which it is close to.
        let y = 0.5 * (ROOM_DOOR[0] + ROOM_DOOR[1]);
        let mut q = vec![WALL[0] - 1.4, y, PI];
        q.extend(HOME);
        self.go(&q)?;
        self.stand(0.2, |now, q| now.finger = OPEN * (1.0 - q))
    }

    /// Take the thing, or put it down there.
    fn handle(&mut self, what: &'static str, there: Option<Isometry3<f64>>) -> Result<()> {
        self.now.what = what;
        let from = self.state();
        let scene = self.scene(if self.held.is_some() {
            self.now.finger
        } else {
            OPEN
        })?;
        let near = (0.03, 0.08);
        let steps = match there {
            None => {
                let mut all = vec![TaskStep::Fingers(vec![("finger".into(), OPEN)])];
                let grasps = box_grasps(&(0.5 * Vector3::from(THING)), 0.06, 0.03);
                all.extend(pick("thing", grasps, near, near));
                all
            }
            Some(pose) => put(vec![pose], Some(BENCH.0), near, near),
        };
        let closed = [("finger", 0.0)];
        let gripper = Gripper::new(&self.model_here()?, &HAND, &[("finger", OPEN)], &closed)?;
        // There are many more places to stand than ways to bend an arm.
        let config = TaskConfig {
            postures: 40,
            ..Default::default()
        };
        let task = Task::new(&scene, gripper, steps, config)?;
        let t = (self.clock)();
        let plan = task.plan(&self.state())?;
        self.thought.push((what, (self.clock)() - t));

        let mut scene = scene;
        self.hand_touches(&mut scene, "thing")?;
        for (_, action) in &plan.actions {
            match action {
                Action::Free(way) | Action::Straight(way) => self.play(&scene, way)?,
                Action::Fingers { from, to, duration } => {
                    let (from, to) = (from[0].1, to[0].1);
                    self.stand(duration.max(0.3), |now, q| {
                        now.finger = from + (to - from) * q
                    })?;
                }
                Action::Attach(name) => {
                    let q = self.state();
                    scene.attach_object(name, "tool0", &q)?;
                    let tool = self.now.body() * self.arm.forward_kinematics(&self.now.arm);
                    self.held = Some(tool.inverse() * self.now.thing);
                }
                Action::Detach(name) => {
                    scene.detach_object(name, &self.state())?;
                    self.held = None;
                }
            }
        }
        // Back to where it stood, with the arm folded.
        let mut q = from;
        q[3..].copy_from_slice(&HOME);
        self.go(&q)
    }

    fn model_here(&self) -> Result<RobotModel> {
        let at = self.now.stance.position;
        let mut base = MovingBase::within([at.x - 2.5, at.y - 2.5], [at.x + 2.5, at.y + 2.5]);
        base.ground = at.z;
        Ok(self.model.on_moving_base(&base)?)
    }

    /// Fetch the thing from the room upstairs, and put it on the bench.
    #[allow(dead_code)]
    pub fn run(&mut self) -> Result<()> {
        while self.go_on()? {}
        Ok(())
    }
}

/// What a thing is, for its colour in a picture.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Ground,
    Wall,
    Step,
    Glass,
    Wood,
    Rack,
    Door,
    Metal,
    Thing,
}

/// All that is around at a moment, with where it is: low and high corner, and what moved it
/// from there.
#[allow(dead_code)]
pub fn around(m: &Moment) -> Vec<(Kind, Block, Isometry3<f64>)> {
    let still = Isometry3::identity();
    let kind = |name: &str| match name {
        "floor" | "storey" => Kind::Ground,
        "rack" => Kind::Rack,
        "table" | "bench" => Kind::Wood,
        _ if name.starts_with("shaft") => Kind::Glass,
        _ if name.starts_with(|c: char| c.is_ascii_digit()) => Kind::Step,
        _ => Kind::Wall,
    };
    let mut all: Vec<_> = walls().into_iter().map(|b| (kind(b.0), b, still)).collect();
    all.push((Kind::Thing, BUTTON, still));
    let open = door_way(m.door).at(&still, 1.0);
    all.extend([DOOR, BAR].map(|b| {
        let kind = if b == DOOR { Kind::Door } else { Kind::Metal };
        (kind, b, open)
    }));
    let half = THING.map(|v| 0.5 * v);
    all.push((Kind::Thing, ("thing", half.map(|v| -v), half), m.thing));
    // The leaves of the lift doors slide apart.
    let [a, b] = LIFT_DOOR;
    let middle = 0.5 * (a + b);
    let ends = [
        ("lift below", SHAFT_END - 0.08, 0.0),
        ("lift above", EDGE + 0.02, STOREY),
    ];
    for ((name, x, z), open) in ends.into_iter().zip(m.lift) {
        let away = open * (middle - a - 0.03);
        for (y, by) in [([a, middle], -away), ([middle, b], away)] {
            let leaf = (name, [x, y[0], z], [x + 0.06, y[1], z + 2.1]);
            all.push((Kind::Metal, leaf, Isometry3::translation(0.0, by, 0.0)));
        }
    }
    let inside = [EDGE + 0.1, SHAFT[0] + 0.1, -0.1];
    let floor = ("cabin", inside, [SHAFT_END - 0.1, SHAFT[1] - 0.1, 0.0]);
    let up = Isometry3::translation(0.0, 0.0, m.cabin);
    all.push((Kind::Ground, floor, up));
    all
}

/// The same for rays.
#[allow(dead_code)]
pub fn solids((_, (_, low, high), pose): &(Kind, Block, Isometry3<f64>)) -> Solid {
    let mut sides = Vec::new();
    for k in 0..3 {
        for (sign, limit) in [(1.0, high[k]), (-1.0, -low[k])] {
            let normal = pose.rotation * (Vector3::ith(k, sign));
            let limit = limit + normal.dot(&pose.translation.vector);
            sides.push((normal.into(), limit));
        }
    }
    Solid::of(sides)
}

/// One turn of the lidar at a moment, as in the drives.
#[allow(dead_code)]
pub fn scan(m: &Moment) -> Vec<Point3D> {
    let all: Vec<Solid> = around(m).iter().map(solids).collect();
    let p = m.stance.position;
    let sensor = Point3D::new(p.x, p.y, m.trunk.ground);
    turn(&all, sensor, m.stance.yaw, m.trunk.ahead.atan())
}

/// What a camera sees that looks along the x axis of `pose`, with z up: for each pixel what
/// it is, how much it is turned to the light, and how far away it is \[m\].
#[allow(dead_code)]
pub fn look(m: &Moment, pose: &Isometry3<f64>, [w, h]: [usize; 2]) -> Vec<(Kind, f32, f32)> {
    let all = around(m);
    let shapes: Vec<Solid> = all.iter().map(solids).collect();
    let from: [f64; 3] = pose.translation.vector.into();
    let light = Vector3::new(0.35, -0.45, 0.8).normalize();
    let mut picture = Vec::with_capacity(w * h);
    for v in 0..h {
        for u in 0..w {
            let scale = 1.5 / w as f64;
            let left = -scale * (u as f64 + 0.5 - 0.5 * w as f64);
            let up = -scale * (v as f64 + 0.5 - 0.5 * h as f64);
            let ray = pose.rotation * Vector3::new(1.0, left, up);
            let hits = shapes.iter().map(|s| s.hit(from, ray.into()));
            let (k, away) = hits
                .enumerate()
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap_or((0, f64::INFINITY));
            if !away.is_finite() {
                // Out into the open.
                picture.push((Kind::Wall, 0.12, f32::INFINITY));
                continue;
            }
            let at = pose.translation.vector + ray * away;
            let normal = Vector3::from(shapes[k].side(at.into()));
            let bright = 0.45 + 0.55 * (0.5 + 0.5 * normal.dot(&light));
            picture.push((all[k].0, bright as f32, away as f32));
        }
    }
    picture
}

/// Where the camera in the head is, and that in the hand, for [`look`].
#[allow(dead_code)]
pub fn cameras(m: &Moment, arm: &KinematicChain) -> [Isometry3<f64>; 2] {
    let head = m.body() * Isometry3::translation(0.345, 0.0, 0.39);
    // The hand points along z, and its fingers are apart along x.
    let axes = [Vector3::z(), Vector3::x(), Vector3::y()];
    let turned = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&axes));
    let on_hand = Isometry3::from_parts(
        Translation3::new(0.0, 0.035, -0.07),
        UnitQuaternion::from_rotation_matrix(&turned),
    );
    [head, m.body() * arm.forward_kinematics(&m.arm) * on_hand]
}

/// Seconds since the first call.
#[allow(dead_code)]
pub fn clock() -> f64 {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    START
        .get_or_init(std::time::Instant::now)
        .elapsed()
        .as_secs_f64()
}

/// As in the film.
#[allow(dead_code)]
pub fn settings() -> Settings {
    Settings {
        from: Stance {
            position: Point3D::new(14.0, 3.0, 0.0),
            yaw: 3.0,
        },
        wait: 12.0,
        clock,
    }
}

fn thing() -> Shape {
    Shape::Box {
        half_extents: 0.5 * Vector3::from(THING),
    }
}

/// Into the room, away from who comes from the lift.
fn door_way(angle: f64) -> Way {
    Way::Turns {
        hinge: Point3::new(HINGE[0], HINGE[1], 0.0),
        axis: Vector3::z_axis(),
        angle,
    }
}

/// As fast as the joints can, without cutting a corner into something.
fn timed(scene: &PlanningScene, path: &[Vec<f64>]) -> Result<JointTrajectory> {
    let config = TimeParameterizationConfig {
        max_deviation: 0.02,
        ..Default::default()
    };
    Ok(parameterize_collision_free(scene, path, &config)?.0)
}

fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

fn ease(q: f64) -> f64 {
    q * q * (3.0 - 2.0 * q)
}

/// Where it is at a time, between the samples.
fn at(way: &JointTrajectory, time: f64) -> Vec<f64> {
    let k = way.times.partition_point(|t| *t < time);
    let k = k.clamp(1, way.len() - 1);
    let (a, b) = (way.times[k - 1], way.times[k]);
    let q = ((time - a) / (b - a)).clamp(0.0, 1.0);
    let both = way.positions[k - 1].iter().zip(&way.positions[k]);
    both.map(|(a, b)| a + q * (b - a)).collect()
}
