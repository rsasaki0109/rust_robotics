use super::explain::{Explanation, Fix, Obstacle, Reason};
use super::zones::SpeedUnit;
use super::*;
use rust_robotics_control::regulated_pure_pursuit::unicycle_step;

const RES: f64 = 0.05;
const W: usize = 120;
const H: usize = 80;
const RADIUS: f64 = 0.22;

/// A walled room of 6 m x 4 m, a simulated laser and a base that reacts
/// `delay` periods late.
struct World {
    navigator: Navigator,
    cells: Vec<bool>,
    pose: Pose2D,
    speed: (f64, f64),
    sent: VecDeque<(f64, f64)>,
    step: usize,
    scanning: bool,
    /// Something the laser misses, which the base cannot drive onto.
    snag: Option<Block>,
    /// The centre of a post of 0.1 m radius, by time.
    post: Option<fn(f64) -> Point2D>,
    /// What the robot is told is in this frame.
    frame: Pose2D,
}

type Block = [f64; 4];

fn cells(blocks: &[Block]) -> Vec<bool> {
    let wall = |x: usize, y: usize| x == 0 || y == 0 || x == W - 1 || y == H - 1;
    (0..W * H)
        .map(|i| {
            let (x, y) = ((i % W) as f64 * RES, (i / W) as f64 * RES);
            let inside = |b: &Block| x >= b[0] && y >= b[1] && x < b[2] && y < b[3];
            wall(i % W, i / W) || blocks.iter().any(inside)
        })
        .collect()
}

impl World {
    /// `known` blocks are on the map, `hidden` ones are not.
    fn new(known: &[Block], hidden: &[Block], delay: usize) -> Self {
        Self::with_footprint(known, hidden, delay, None)
    }

    fn with_footprint(
        known: &[Block],
        hidden: &[Block],
        delay: usize,
        footprint: Option<Footprint>,
    ) -> Self {
        let occupancy: Vec<i8> = cells(known).iter().map(|&o| 100 * i8::from(o)).collect();
        let config = NavigatorConfig {
            footprint,
            command_delay: delay as f64 * 0.05,
            controller: DiffDriveMppiConfig {
                batch_size: 500,
                ..Default::default()
            },
            ..Default::default()
        };
        let map = OccupancyMap {
            width: W,
            height: H,
            resolution: RES,
            origin: Point2D::new(0.0, 0.0),
            cells: &occupancy,
        };
        Self {
            navigator: Navigator::new(config, &map).unwrap(),
            cells: cells(&[known, hidden].concat()),
            pose: Pose2D::new(1.0, 2.0, 0.0),
            speed: (0.0, 0.0),
            sent: vec![(0.0, 0.0); delay].into(),
            step: 0,
            scanning: true,
            snag: None,
            post: None,
            frame: Pose2D::origin(),
        }
    }

    fn occupied(&self, x: f64, y: f64) -> bool {
        self.cells[(y / RES) as usize * W + (x / RES) as usize] || self.to_post(x, y) < 0.0
    }

    fn to_post(&self, x: f64, y: f64) -> f64 {
        let post = self.post.map(|at| at(self.step as f64 * 0.05));
        post.map_or(f64::INFINITY, |p| (p.x - x).hypot(p.y - y) - 0.1)
    }

    /// Distance from the edge of the robot.
    fn away(&self, p: Point2D) -> f64 {
        let (sin, cos) = self.pose.yaw.sin_cos();
        let (dx, dy) = (p.x - self.pose.x, p.y - self.pose.y);
        match &self.navigator.config().footprint {
            Some(f) => f.distance(Point2D::new(cos * dx + sin * dy, cos * dy - sin * dx)),
            None => dx.hypot(dy) - RADIUS,
        }
    }

    /// As whoever localizes it has it.
    fn told(&self) -> Pose2D {
        let (sin, cos) = self.frame.yaw.sin_cos();
        let p = self.pose;
        Pose2D::new(
            self.frame.x + cos * p.x - sin * p.y,
            self.frame.y + sin * p.x + cos * p.y,
            self.frame.yaw + p.yaw,
        )
    }

    fn scan(&self) -> Scan {
        let ranges: Vec<f64> = (0..180)
            .map(|i| {
                let (s, c) = (self.pose.yaw + f64::from(i) * 0.0349).sin_cos();
                let hit = (1..175)
                    .map(|n| 0.02 * f64::from(n))
                    .find(|r| self.occupied(self.pose.x + r * c, self.pose.y + r * s));
                hit.unwrap_or(f64::INFINITY)
            })
            .collect();
        let time = self.step as f64 * 0.05;
        Scan::from_ranges(self.told(), time, 0.0, 0.0349, &ranges, (0.02, 3.5))
    }

    fn tick(&mut self) -> NavigationUpdate {
        if self.scanning && self.step % 4 == 0 {
            let scan = self.scan();
            self.navigator.observe_scan(&scan);
        }
        let update = self.navigator.update(&RobotState {
            pose: self.told(),
            linear: self.speed.0,
            angular: self.speed.1,
            time: self.step as f64 * 0.05,
        });
        self.step += 1;
        self.sent.push_back((update.linear, update.angular));
        let (v, w) = self.sent.pop_front().unwrap();
        self.speed.0 += (v - self.speed.0).clamp(-0.125, 0.125);
        self.speed.1 += (w - self.speed.1).clamp(-0.16, 0.16);
        let next = unicycle_step(self.pose, self.speed.0, self.speed.1, 0.05);
        let caught = |p: Pose2D| {
            self.snag
                .is_some_and(|b| p.x >= b[0] && p.y >= b[1] && p.x < b[2] && p.y < b[3])
        };
        if caught(next) {
            self.speed = (0.0, 0.0);
        } else {
            self.pose = next;
        }
        let touching = (0..W * H).any(|i| {
            let (x, y) = ((i % W) as f64 + 0.5, (i / W) as f64 + 0.5);
            let away = self.away(Point2D::new(x * RES, y * RES));
            self.cells[i] && away < -0.02
        });
        assert!(!touching, "collision at {:?}", self.pose);
        let post = self.post.map(|at| at(self.step as f64 * 0.05));
        let room = post.map_or(1.0, |p| self.away(p) - 0.1);
        assert!(room > 0.0, "hit the post at {:?}", self.pose);
        update
    }

    /// Runs until the navigator ends or `seconds` pass.
    fn run(&mut self, seconds: f64) -> NavigationStatus {
        for _ in 0..(seconds / 0.05) as usize {
            let status = self.tick().status;
            if matches!(status, NavigationStatus::Reached | NavigationStatus::Failed) {
                return status;
            }
        }
        self.navigator.status()
    }

    fn distance(&self, x: f64, y: f64) -> f64 {
        (self.pose.x - x).hypot(self.pose.y - y)
    }
}

#[test]
fn drives_round_an_unknown_box_and_turns_to_the_heading() {
    for delay in [0, 3] {
        let mut world = World::new(&[], &[[2.8, 1.7, 3.1, 2.3]], delay);
        let goal = Pose2D::new(5.0, 2.0, -2.5);
        world.navigator.set_goal(Goal::pose(goal)).unwrap();
        assert_eq!(world.run(40.0), NavigationStatus::Reached, "delay {delay}");
        assert!(world.distance(5.0, 2.0) < 0.3);
        // Coast to a stop.
        for _ in 0..10 {
            let update = world.tick();
            assert_eq!((update.linear, update.angular), (0.0, 0.0));
        }
        let error = normalize_angle(world.pose.yaw - goal.yaw);
        assert!(error.abs() < 0.27, "delay {delay}: off by {error}");
    }
}

#[test]
fn stops_near_the_goal_and_turns_gently() {
    let mut world = World::new(&[], &[], 0);
    let goal = Pose2D::new(4.0, 2.0, 3.0);
    world.navigator.set_goal(Goal::pose(goal)).unwrap();
    let mut last = 0.0;
    loop {
        let update = world.tick();
        assert!(world.step < 600, "too slow");
        if update.status == NavigationStatus::Turning {
            assert!((update.angular - last).abs() <= 0.5 * 0.05 + 1e-9);
        } else if update.status == NavigationStatus::Reached {
            break;
        }
        last = update.angular;
    }
    // Well within the tolerances of 0.25 m and 0.25 rad.
    assert!(world.distance(4.0, 2.0) < 0.15);
    assert!(normalize_angle(world.pose.yaw - 3.0).abs() < 0.15);
}

#[test]
fn does_not_creep_towards_the_goal() {
    let mut world = World::new(&[], &[], 0);
    world.navigator.set_goal(Goal::position(4.0, 2.0)).unwrap();
    let mut near = 0;
    while world.tick().status != NavigationStatus::Reached {
        near += usize::from(world.distance(4.0, 2.0) < 0.5);
        assert!(world.step < 400, "too slow");
    }
    assert!(near < 35, "the last 0.5 m took {near} periods");
    for _ in 0..10 {
        world.tick();
    }
    assert!(world.distance(4.0, 2.0) < 0.15);
}

#[test]
fn goes_back_at_once_when_it_has_no_room() {
    // The robot starts 1 cm too close to a box in front of it.
    let mut world = World::new(&[], &[[1.25, 1.7, 1.5, 2.3]], 0);
    world.pose.x = 1.04;
    world.navigator.set_goal(Goal::position(4.0, 2.0)).unwrap();
    let first = loop {
        if let NavigationStatus::Recovering(movement) = world.tick().status {
            break movement;
        }
        assert!(world.step < 50, "waited too long");
    };
    assert_eq!(first, Movement::Retrace(0.6));
    assert_eq!(world.run(20.0), NavigationStatus::Reached);
    assert_eq!(world.navigator.recoveries(), 1);
}

#[test]
fn visits_goals_in_turn_and_takes_new_ones_on_the_way() {
    let mut world = World::new(&[], &[], 0);
    let stops = [(2.5, 3.0), (2.5, 3.1), (4.0, 1.0)];
    world
        .navigator
        .set_goals(stops.map(|(x, y)| Goal::position(x, y)))
        .unwrap();
    let mut closest = [f64::INFINITY; 3];
    while world.tick().status != NavigationStatus::Reached {
        assert!(world.step < 600, "too slow");
        for (c, (x, y)) in closest.iter_mut().zip(stops) {
            *c = c.min(world.distance(x, y));
        }
    }
    assert!(closest.iter().all(|&c| c < 0.3), "{closest:?}");

    world.navigator.set_goal(Goal::position(1.0, 1.0)).unwrap();
    world.run(2.0);
    world.navigator.set_goal(Goal::position(5.0, 3.0)).unwrap();
    assert_eq!(world.run(30.0), NavigationStatus::Reached);
    assert!(world.distance(5.0, 3.0) < 0.3);
}

#[test]
fn tries_to_recover_then_gives_up_and_accepts_another_goal() {
    // The goal is in a closed-off part of the room.
    let mut world = World::new(&[[3.5, 0.0, 3.7, 4.0]], &[], 0);
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    let mut movements = Vec::new();
    loop {
        match world.tick().status {
            NavigationStatus::Recovering(m) if movements.last() != Some(&m) => movements.push(m),
            NavigationStatus::Failed => break,
            _ => assert!(world.step < 1200, "too slow"),
        }
    }
    let spin = Movement::Spin(1.57);
    assert_eq!(
        movements,
        [spin, Movement::Wait(5.0), Movement::Retrace(0.6), spin]
    );
    assert_eq!(world.navigator.recoveries(), 6);
    world.navigator.set_goal(Goal::position(2.5, 3.0)).unwrap();
    assert_eq!(world.navigator.recoveries(), 0);
    assert_eq!(world.run(20.0), NavigationStatus::Reached);
}

#[test]
fn does_not_back_into_something_where_it_has_not_been() {
    for behind in [0.3, 0.4, 0.5] {
        // Beside its way, so that only its side would touch the corner.
        let wall = [2.5 - behind - 0.6, 1.5, 2.5 - behind, 1.88];
        let mut world = World::new(&[], &[wall], 0);
        world.pose = Pose2D::new(2.5, 2.0, 0.0);
        world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
        world.tick();
        // To go back, with no trail to go back on.
        let config = world.navigator.config.recovery_motion;
        let motion = RecoveryMotion::retrace(config, 0.6, &[], world.pose).unwrap();
        world.navigator.motion = Some((Movement::Retrace(0.6), motion));
        let mut closest = f64::INFINITY;
        for _ in 0..240 {
            world.tick();
            let (dx, dy) = (world.pose.x - wall[2], world.pose.y - wall[3]);
            closest = closest.min(dx.max(0.0).hypot(dy) - RADIUS);
        }
        assert!(closest > -0.01, "{behind}: {closest}");
    }
}

#[test]
fn goes_back_and_takes_another_way_where_it_gets_stuck() {
    // Two gaps in a wall; the robot cannot get through the nearer one.
    let wall = [
        [3.0, 0.0, 3.2, 0.6],
        [3.0, 1.4, 3.2, 1.6],
        [3.0, 2.5, 3.2, 4.0],
    ];
    let mut world = World::new(&wall, &[], 0);
    world.snag = Some([3.0, 1.4, 3.2, 2.7]);
    world.navigator.config.progress_time = 2.0;
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    assert_eq!(world.run(45.0), NavigationStatus::Reached);
    assert!(world.navigator.recoveries() >= 3);

    // With only that way, it is tried again and then given up.
    let mut world = World::new(&[[3.0, 0.0, 3.2, 1.6], wall[2]], &[], 0);
    world.snag = Some([3.0, 1.4, 3.2, 2.7]);
    world.navigator.config.progress_time = 2.0;
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    assert_eq!(world.run(60.0), NavigationStatus::Failed);
    world.snag = None;
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    assert_eq!(world.run(30.0), NavigationStatus::Reached);
}

#[test]
fn stops_without_sensors_and_goes_on_when_they_return() {
    let mut world = World::new(&[], &[], 0);
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    world.scanning = false;
    let update = world.tick();
    assert_eq!(update.status, NavigationStatus::WaitingForSensors);
    world.scanning = true;
    world.run(2.0);
    assert!(world.speed.0 > 0.2);
    world.scanning = false;
    // Longer than it takes to be called stuck.
    assert_eq!(world.run(15.0), NavigationStatus::WaitingForSensors);
    assert_eq!(world.speed, (0.0, 0.0));
    let lost = RobotState {
        pose: Pose2D::new(f64::NAN, 0.0, 0.0),
        linear: 0.0,
        angular: 0.0,
        time: 0.0,
    };
    let update = world.navigator.update(&lost);
    assert_eq!((update.linear, update.angular), (0.0, 0.0));
    world.scanning = true;
    assert_eq!(world.run(20.0), NavigationStatus::Reached);
    assert_eq!(world.navigator.recoveries(), 0);
}

#[test]
fn follows_odometry_that_goes_wrong() {
    // Wheels that slip: 4 % too far, and 0.01 rad/m to the side.
    let mut world = World::new(&[[2.5, 1.2, 3.5, 2.8]], &[], 0);
    let config = world.navigator.config().clone();
    let occupancy: Vec<i8> = world.cells.iter().map(|&o| 100 * i8::from(o)).collect();
    let map = OccupancyMap {
        width: W,
        height: H,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &occupancy,
    };
    let mut file = Vec::new();
    let mut robot = record::Recorder::new(config, &map, &mut file).unwrap();
    let corners = [(5.0, 0.7), (5.0, 3.3), (1.0, 3.3), (1.0, 0.7)];
    let goals = corners.iter().cycle().take(16);
    robot
        .set_goals(goals.map(|&(x, y)| Goal {
            position: Point2D::new(x, y),
            yaw: None,
        }))
        .unwrap();
    // The pose of the odometry, and what it takes to have it on the map.
    let mut odometry = world.pose;
    let mut on_map = Pose2D::origin();
    let turned = |c: Pose2D, p: Pose2D| {
        let (s, k) = c.yaw.sin_cos();
        Pose2D::new(
            c.x + k * p.x - s * p.y,
            c.y + s * p.x + k * p.y,
            c.yaw + p.yaw,
        )
    };
    let (mut worst, mut status) = (0.0f64, NavigationStatus::Driving);
    while status != NavigationStatus::Reached {
        assert!(world.step < 8000 && status != NavigationStatus::Failed);
        let pose = turned(on_map, odometry);
        if world.step % 4 == 0 {
            let scan = Scan {
                sensor: pose,
                ..world.scan()
            };
            robot.observe_scan(&scan);
            if let Some(c) = robot.take_correction() {
                on_map = turned(c, on_map);
            }
        }
        let pose = turned(on_map, odometry);
        worst = worst.max((pose.x - world.pose.x).hypot(pose.y - world.pose.y));
        let update = robot.update(&RobotState {
            pose,
            linear: world.speed.0,
            angular: world.speed.1,
            time: world.step as f64 * 0.05,
        });
        status = update.status;
        world.step += 1;
        world.speed.0 += (update.linear - world.speed.0).clamp(-0.125, 0.125);
        world.speed.1 += (update.angular - world.speed.1).clamp(-0.16, 0.16);
        let (v, w) = world.speed;
        world.pose = unicycle_step(world.pose, v, w, 0.05);
        assert!(!world.occupied(world.pose.x, world.pose.y));
        odometry = unicycle_step(odometry, 1.04 * v, w + 0.01 * v, 0.05);
    }
    let off = (odometry.x - world.pose.x).hypot(odometry.y - world.pose.y);
    assert!(off > 0.6, "the odometry is off by {off:.2} m only");
    assert!(worst < 3.2, "off by {worst:.2} m");
    drop(robot);
    let mut replay = record::Replay::new(&file[..]).unwrap();
    while let Some(step) = replay.step().unwrap() {
        assert!(step.same);
    }
}

#[test]
fn cancels_and_rejects_bad_input() {
    let mut world = World::new(&[], &[], 0);
    assert_eq!(world.tick().status, NavigationStatus::Idle);
    let goal = Goal::position(5.0, 2.0);
    world.navigator.set_goal(goal).unwrap();
    world.run(1.0);
    for bad in [
        Goal::position(-1.0, 2.0),
        Goal::position(f64::NAN, 2.0),
        Goal::pose(Pose2D::new(2.0, 2.0, f64::NAN)),
    ] {
        assert!(world.navigator.set_goals([goal, bad]).is_err());
    }
    assert!(world.navigator.set_goals([]).is_err());
    assert_eq!(world.navigator.goals().count(), 1);
    world.navigator.cancel();
    let update = world.tick();
    assert_eq!((update.linear, update.angular), (0.0, 0.0));
    assert_eq!(update.status, NavigationStatus::Idle);

    let map = OccupancyMap {
        width: 10,
        height: 10,
        resolution: 0.05,
        origin: Point2D::new(0.0, 0.0),
        cells: &[0; 99],
    };
    assert!(Navigator::new(NavigatorConfig::default(), &map).is_err());
    let config = NavigatorConfig {
        plan_period: f64::NAN,
        ..Default::default()
    };
    let map = OccupancyMap {
        cells: &[0; 100],
        ..map
    };
    assert!(Navigator::new(config, &map).is_err());
    assert!(Navigator::new(NavigatorConfig::default(), &map).is_ok());
}

/// 90 m x 12 m at 10 cm: a wall every 15 m with an opening at each end, and
/// a box, not on the map, in the lower opening of the second wall.
struct Hall {
    known: Vec<i8>,
    /// Another box in the upper opening.
    shut: bool,
    pose: Pose2D,
    step: usize,
}

impl Hall {
    const SIZE: (usize, usize) = (900, 120);

    fn new() -> Self {
        let (w, h) = Self::SIZE;
        let known = (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                let rim = x == 0 || y == 0 || x == w - 1 || y == h - 1;
                let wall = x % 150 < 2 && (15..105).contains(&y);
                100 * i8::from(rim || wall)
            })
            .collect();
        Self {
            known,
            shut: false,
            pose: Pose2D::new(2.0, 1.0, 0.0),
            step: 0,
        }
    }

    fn map(&self) -> OccupancyMap<'_> {
        OccupancyMap {
            width: Self::SIZE.0,
            height: Self::SIZE.1,
            resolution: 0.1,
            origin: Point2D::new(0.0, 0.0),
            cells: &self.known,
        }
    }

    fn occupied(&self, x: f64, y: f64) -> bool {
        let boxed = (30.0..30.4).contains(&x) && (y < 1.6 || (self.shut && y > 10.4));
        boxed || self.known[(y / 0.1) as usize * Self::SIZE.0 + (x / 0.1) as usize] > 0
    }

    /// Follows the commands exactly until `seconds` have passed.
    fn drive(&mut self, navigator: &mut Navigator, seconds: f64) -> NavigationStatus {
        let end = self.step + (seconds / 0.05) as usize;
        while self.step < end {
            let time = self.step as f64 * 0.05;
            if self.step % 4 == 0 {
                let ranges: Vec<f64> = (0..90)
                    .map(|i| {
                        let (s, c) = (self.pose.yaw + f64::from(i) * 0.0698).sin_cos();
                        (1..70)
                            .map(|n| 0.05 * f64::from(n))
                            .find(|r| self.occupied(self.pose.x + r * c, self.pose.y + r * s))
                            .unwrap_or(f64::INFINITY)
                    })
                    .collect();
                let scan = Scan::from_ranges(self.pose, time, 0.0, 0.0698, &ranges, (0.02, 3.4));
                navigator.observe_scan(&scan);
            }
            let (linear, angular) = navigator.last;
            let update = navigator.update(&RobotState {
                pose: self.pose,
                linear,
                angular,
                time,
            });
            if matches!(
                update.status,
                NavigationStatus::Reached | NavigationStatus::Failed
            ) {
                return update.status;
            }
            self.pose = unicycle_step(self.pose, update.linear, update.angular, 0.05);
            assert!(!self.occupied(self.pose.x, self.pose.y), "{:?}", self.pose);
            self.step += 1;
        }
        navigator.status()
    }
}

#[test]
fn crosses_a_map_larger_than_its_window() {
    let mut hall = Hall::new();
    let config = NavigatorConfig {
        map_window: 30.0,
        controller: DiffDriveMppiConfig {
            batch_size: 200,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut navigator = Navigator::new(config, &hall.map()).unwrap();
    assert_eq!(navigator.global_costmap().width(), 300);
    assert!(navigator.set_goal(Goal::position(90.5, 1.0)).is_err());
    navigator.set_goal(Goal::position(55.0, 1.0)).unwrap();
    hall.drive(&mut navigator, 1.0);
    // The path shows the whole way, though only its start is worked out.
    let end = navigator.path()[navigator.path().len() - 1];
    assert!((end.x - 55.0).hypot(end.y - 1.0) < 0.2, "{end:?}");
    // The box in the way shows only from near.
    assert_eq!(hall.drive(&mut navigator, 300.0), NavigationStatus::Reached);
    assert!((hall.pose.x - 55.0).hypot(hall.pose.y - 1.0) < 0.3);

    // Too small a window.
    let small = NavigatorConfig {
        map_window: 20.0,
        ..Default::default()
    };
    assert!(Navigator::new(small, &hall.map()).is_err());
}

#[test]
fn waits_for_what_holds_it_to_move_on() {
    // Hemmed in from both ends until something moves away after 12 s.
    let known: [Block; 2] = [[0.3, 1.4, 1.8, 1.7], [0.3, 2.3, 1.8, 2.6]];
    let ends: [Block; 2] = [[0.5, 1.7, 0.75, 2.3], [1.22, 1.7, 1.5, 2.3]];
    let mut world = World::new(&known, &ends, 0);
    world.navigator.set_goal(Goal::position(4.0, 2.0)).unwrap();
    let status = world.run(12.0);
    assert!(
        !matches!(status, NavigationStatus::Failed),
        "gave up after {} s",
        world.step as f64 * 0.05
    );
    world.cells = cells(&known);
    assert_eq!(world.run(40.0), NavigationStatus::Reached);
}

#[test]
fn goes_through_a_doorway_behind_what_goes_up_and_down_in_it() {
    // The only way is a doorway of 1.1 m, and a post goes through it.
    let mut world = World::new(&[[3.0, 0.0, 3.1, 1.4], [3.0, 2.5, 3.1, 4.0]], &[], 2);
    world.pose = Pose2D::new(1.0, 1.0, 0.0);
    world.post = Some(|time| {
        let way = (0.4 * time).rem_euclid(4.0);
        let along = way.min(4.0 - way);
        Point2D::new(2.1 + 0.9 * along, 1.6 + 0.4 * along)
    });
    // Long enough to see it turn a few times.
    for _ in 0..500 {
        world.tick();
    }
    world.navigator.set_goal(Goal::position(5.0, 3.0)).unwrap();
    assert_eq!(world.run(60.0), NavigationStatus::Reached);
    assert_eq!(world.navigator.recoveries(), 0);
}

mod why {
    use super::super::record::{Recorder, Replay};
    use super::*;

    /// Runs until it gives up and says why.
    fn why(world: &mut World, goal: (f64, f64)) -> (Reason, Vec<Fix>) {
        world
            .navigator
            .set_goal(Goal::position(goal.0, goal.1))
            .unwrap();
        assert_ne!(world.run(240.0), NavigationStatus::Reached);
        let why = world.navigator.explain();
        println!("{why}");
        let first = why.problems.into_iter().next().unwrap();
        (first.reason, first.fixes)
    }

    #[test]
    fn a_goal_in_something() {
        let mut world = World::new(&[[4.0, 1.5, 5.0, 2.5]], &[], 0);
        let (reason, fixes) = why(&mut world, (4.4, 2.0));
        let Reason::GoalBlocked {
            by: Obstacle::OnMap,
            ..
        } = reason
        else {
            panic!("{reason:?}");
        };
        let Fix::MoveGoal(p) = fixes[0] else {
            panic!("{fixes:?}");
        };
        world
            .navigator
            .set_goal(Goal {
                position: p,
                yaw: None,
            })
            .unwrap();
        assert_eq!(world.run(60.0), NavigationStatus::Reached);
        assert_eq!(world.navigator.explain().problems, []);
    }

    #[test]
    fn a_door_too_narrow_and_one_that_is_shut() {
        // 0.4 m wide, and the robot needs 0.44 m.
        let wall = [[3.0, 0.0, 3.2, 1.8], [3.0, 2.2, 3.2, 4.0]];
        let mut world = World::new(&wall, &[], 0);
        let (reason, fixes) = why(&mut world, (5.0, 2.0));
        let Reason::TooNarrow {
            by: Obstacle::OnMap,
            at,
            width,
            ..
        } = reason
        else {
            panic!("{reason:?}");
        };
        assert!((width - 0.4).abs() < 0.03, "{width}");
        assert!(
            (at.x - 3.1).abs() < 0.2 && (at.y - 2.0).abs() < 0.1,
            "{at:?}"
        );
        let Fix::SmallerRadius(r) = fixes[0] else {
            panic!("{fixes:?}");
        };
        assert!(r < 0.2 && r > 0.1);

        // A box that nobody knows of in a door of 0.8 m.
        let wall = [[3.0, 0.0, 3.2, 1.6], [3.0, 2.4, 3.2, 4.0]];
        let mut world = World::new(&wall, &[[3.3, 1.7, 3.6, 2.3]], 0);
        let (reason, fixes) = why(&mut world, (5.0, 2.0));
        let Reason::TooNarrow {
            by: Obstacle::Seen,
            at,
            ..
        } = reason
        else {
            panic!("{reason:?}");
        };
        assert!((at.x - 3.3).hypot(at.y - 2.0) < 0.6, "{at:?}");
        let clear =
            |f: &Fix| matches!(f, Fix::Clear(p) if (p[0].x - 3.4).hypot(p[0].y - 2.0) < 0.4);
        assert!(fixes.iter().any(clear), "{fixes:?}");
    }

    #[test]
    fn sensors_that_stop_or_have_another_clock() {
        let mut world = World::new(&[], &[], 0);
        world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
        world.run(2.0);
        world.scanning = false;
        world.run(4.0);
        let why = world.navigator.explain();
        assert!(matches!(why.problems[0].reason, Reason::ScansStopped { ago } if ago > 3.5));

        let mut world = World::new(&[], &[], 0);
        world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
        for _ in 0..40 {
            world.scanning = false;
            let mut scan = world.scan();
            scan.time -= 7.5;
            world.navigator.observe_scan(&scan);
            assert_eq!(world.tick().status, NavigationStatus::WaitingForSensors);
        }
        let why = world.navigator.explain();
        let Reason::ClocksDiffer { behind } = why.problems[0].reason else {
            panic!("{why}");
        };
        assert!((behind - 7.5).abs() < 0.2);
    }

    #[test]
    fn on_a_large_map() {
        let mut hall = Hall::new();
        (hall.shut, hall.pose) = (true, Pose2D::new(20.0, 6.0, 0.0));
        let config = NavigatorConfig {
            map_window: 30.0,
            controller: DiffDriveMppiConfig {
                batch_size: 200,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut navigator = Navigator::new(config, &hall.map()).unwrap();
        navigator.set_goal(Goal::position(60.1, 6.0)).unwrap();
        assert_eq!(hall.drive(&mut navigator, 60.0), NavigationStatus::Failed);
        let why = navigator.explain();
        println!("{why}");
        let Reason::GoalBlocked { at, .. } = why.problems[0].reason else {
            panic!("{why}");
        };
        assert!((at.x - 60.1).abs() < 0.2 && (at.y - 6.0).abs() < 0.2);

        navigator.set_goal(Goal::position(55.0, 1.0)).unwrap();
        assert_eq!(hall.drive(&mut navigator, 400.0), NavigationStatus::Failed);
        let why = navigator.explain();
        println!("{why}");
        let Reason::TooNarrow {
            by: Obstacle::Seen,
            at,
            ..
        } = why.problems[0].reason
        else {
            panic!("{why}");
        };
        assert!((at.x - 30.2).abs() < 1.0, "{why}");
        let clear = |f: &Fix| matches!(f, Fix::Clear(p) if (p[0].x - 30.2).abs() < 0.5);
        assert!(why.problems[0].fixes.iter().any(clear), "{why}");
    }

    /// Drives a room of odd shape with every scan changed.
    fn with_scans(yaw: f64, change: impl Fn(&World, &mut Scan, Pose2D), seconds: f64) -> World {
        let blocks = [
            [0.0, 3.0, 1.5, 4.0],
            [4.5, 0.0, 6.0, 1.0],
            [3.0, 3.2, 3.4, 4.0],
        ];
        let mut world = World::new(&blocks, &[], 0);
        world.scanning = false;
        world.navigator.set_goal(Goal::position(5.0, 3.0)).unwrap();
        world.pose = Pose2D::new(1.2, 1.3, yaw);
        let mut before = VecDeque::from([world.pose; 7]);
        for k in 0..(seconds / 0.05) as usize {
            before.push_back(world.pose);
            let then = before.pop_front().unwrap();
            if k % 4 == 0 {
                let mut scan = world.scan();
                change(&world, &mut scan, then);
                world.navigator.observe_scan(&scan);
            }
            if world.tick().status == NavigationStatus::Failed {
                break;
            }
        }
        world
    }

    #[test]
    fn a_sensor_mounted_the_wrong_way() {
        let turned = with_scans(
            0.5,
            |_, scan, _| scan.sensor.yaw = normalize_angle(scan.sensor.yaw + 2.0),
            1.0,
        );
        let why = turned.navigator.explain();
        println!("{why}");
        assert!(matches!(why.problems[0].reason, Reason::ScanOffMap { .. }));
        let right = |f: &Fix| matches!(f, Fix::TurnSensor { by, .. } if (by + 2.0).abs() < 0.1);
        assert!(why.problems[0].fixes.iter().any(right), "{why}");

        let flipped = with_scans(
            0.5,
            |_, scan, _| scan.hits.iter_mut().for_each(|p| p.y = -p.y),
            1.0,
        );
        let why = flipped.navigator.explain();
        println!("{why}");
        assert!(matches!(why.problems[0].fixes[0], Fix::FlipSensor { .. }));
    }

    #[test]
    fn scans_that_come_late() {
        let late = |world: &World, scan: &mut Scan, then: Pose2D| {
            // What was seen 0.35 s ago, with the pose of now.
            let mut old = World::new(&[], &[], 0);
            old.cells.clone_from(&world.cells);
            old.pose = then;
            (scan.hits, scan.misses) = (old.scan().hits, old.scan().misses);
        };
        let world = with_scans(2.6, late, 8.0);
        let why = world.navigator.explain();
        println!("{why}");
        let found = why.problems.iter().find_map(|p| match p.reason {
            Reason::ScansLate { by } => Some(by),
            _ => None,
        });
        assert!((found.unwrap() - 0.35).abs() < 0.12, "{found:?}");
        assert_eq!(
            with_scans(2.6, |_, _, _| {}, 8.0)
                .navigator
                .explain()
                .problems,
            []
        );
    }

    #[test]
    fn a_base_that_does_not_do_as_told() {
        let drive = |act: fn((f64, f64)) -> (f64, f64), report: fn((f64, f64)) -> (f64, f64)| {
            let mut world = World::new(&[], &[], 0);
            world.navigator.set_goal(Goal::position(2.0, 3.2)).unwrap();
            for k in 0..80 {
                let time = f64::from(k) * 0.05;
                let mut scan = world.scan();
                scan.time = time;
                world.navigator.observe_scan(&scan);
                let (linear, angular) = report(world.speed);
                let u = world.navigator.update(&RobotState {
                    pose: world.pose,
                    linear,
                    angular,
                    time,
                });
                world.speed = act((u.linear, u.angular));
                world.pose = unicycle_step(world.pose, world.speed.0, world.speed.1, 0.05);
            }
            let why = world.navigator.explain();
            println!("{why}");
            why.problems.into_iter().next().map(|p| p.reason)
        };
        let still = drive(|_| (0.0, 0.0), |v| v);
        assert!(matches!(
            still,
            Some(Reason::BaseDoesNotFollow {
                reported: false,
                ..
            })
        ));
        assert_eq!(drive(|(v, w)| (v, -w), |v| v), Some(Reason::TurnsBackwards));
        assert_eq!(drive(|v| v, |_| (0.0, 0.0)), Some(Reason::NoSpeeds));
        assert_eq!(drive(|v| v, |v| v), None);
    }

    /// The room of `with_scans`, with a goal inside of the block at the bottom.
    fn to_the_block(world: &mut World, change: impl Fn(&mut Scan)) {
        world.pose = Pose2D::new(1.2, 1.3, 0.5);
        world.scanning = false;
        world.navigator.set_goal(Goal::position(5.0, 0.7)).unwrap();
        for k in 0..20 {
            if k % 4 == 0 {
                let mut scan = world.scan();
                change(&mut scan);
                world.navigator.observe_scan(&scan);
            }
            world.tick();
        }
    }

    const ROOM: [[f64; 4]; 3] = [
        [0.0, 3.0, 1.5, 4.0],
        [4.5, 0.0, 6.0, 1.0],
        [3.0, 3.2, 3.4, 4.0],
    ];

    #[test]
    fn a_bad_sensor_and_a_bad_goal_at_once() {
        let yaw = |scan: &mut Scan| scan.sensor.yaw = normalize_angle(scan.sensor.yaw + 2.0);
        let clock = |scan: &mut Scan| scan.time -= 7.5;
        for sensor in [0, 1, 2] {
            let mut world = World::new(&ROOM, &[], 0);
            to_the_block(&mut world, |scan| {
                if sensor != 1 {
                    yaw(scan);
                }
                if sensor != 0 {
                    clock(scan);
                }
            });
            let why = world.navigator.explain();
            println!("{why}\n");
            let mut problems = why.problems.iter();
            if sensor != 0 {
                let clock = problems.next().unwrap();
                assert!(matches!(clock.reason, Reason::ClocksDiffer { .. }), "{why}");
            }
            if sensor != 1 {
                let turned = problems.next().unwrap();
                assert!(matches!(turned.reason, Reason::ScanOffMap { .. }));
                let Fix::TurnSensor { by, .. } = turned.fixes[0] else {
                    panic!("{why}");
                };
                assert!((by + 2.0).abs() < 0.1);
            }
            // Walls seen from the wrong place are not told as obstacles.
            let goal = problems.next().unwrap();
            let by = Obstacle::OnMap;
            assert!(matches!(goal.reason, Reason::GoalBlocked { by: b, .. } if b == by));
            assert_eq!(problems.next(), None);
            assert!(why.to_string().contains("wrong at once"));
            let Fix::MoveGoal(p) = goal.fixes[0] else {
                panic!("{why}");
            };
            let mut world = World::new(&ROOM, &[], 0);
            world.navigator.set_goal(Goal::position(p.x, p.y)).unwrap();
            assert_eq!(world.run(60.0), NavigationStatus::Reached);
        }
    }

    #[test]
    fn a_goal_in_something_behind_a_door_too_narrow() {
        let blocks = [
            [3.0, 0.0, 3.2, 1.8],
            [3.0, 2.2, 3.2, 4.0],
            [4.5, 0.0, 6.0, 1.0],
        ];
        let mut world = World::new(&blocks, &[], 0);
        world.navigator.set_goal(Goal::position(5.0, 0.7)).unwrap();
        assert_ne!(world.run(240.0), NavigationStatus::Reached);
        let why = world.navigator.explain();
        println!("{why}");
        assert_eq!(why.problems.len(), 2);
        assert!(matches!(why.problems[0].reason, Reason::GoalBlocked { .. }));
        // Beyond the door, where there is no way yet.
        assert!(matches!(why.problems[0].fixes[0], Fix::MoveGoal(p) if p.x > 4.0));
        assert!(why.to_string().contains("where the robot can stand"));
        assert!(matches!(why.problems[1].reason, Reason::TooNarrow { .. }));
        assert!(matches!(why.problems[1].fixes[0], Fix::SmallerRadius(_)));
    }

    #[test]
    fn a_recorded_drive_is_the_same_again() {
        let mut world = World::new(&[], &[[2.5, 1.7, 2.8, 2.3]], 2);
        let occupancy: Vec<i8> = cells(&[]).iter().map(|&o| 100 * i8::from(o)).collect();
        let map = OccupancyMap {
            width: W,
            height: H,
            resolution: RES,
            origin: Point2D::new(0.0, 0.0),
            cells: &occupancy,
        };
        let config = world.navigator.config().clone();
        let mut file = Vec::new();
        let mut recorder = Recorder::new(config, &map, &mut file).unwrap();
        recorder.set_goal(Goal::position(4.5, 2.0)).unwrap();
        world.navigator.set_goal(Goal::position(4.5, 2.0)).unwrap();
        let mut updates = Vec::new();
        for k in 0..200 {
            // Zones may come and go on the way.
            if k == 60 || k == 120 {
                let mut zones = Zones::new();
                if k == 60 {
                    zones
                        .add_keep_out_area(&rectangle([2.0, 0.6, 2.6, 1.4]))
                        .unwrap();
                    zones
                        .add_slow_area(&rectangle([1.0, 0.5, 4.0, 3.5]), 0.15)
                        .unwrap();
                }
                recorder.set_zones(zones.clone()).unwrap();
                world.navigator.set_zones(zones).unwrap();
            }
            let (pose, speed, step) = (world.pose, world.speed, world.step);
            if step % 4 == 0 {
                recorder.observe_scan(&world.scan());
            }
            let state = RobotState {
                pose,
                linear: speed.0,
                angular: speed.1,
                time: step as f64 * 0.05,
            };
            updates.push(recorder.update(&state));
            assert_eq!(updates.last(), Some(&world.tick()));
        }
        assert!(recorder.error().is_none());
        drop(recorder);
        let mut replay = Replay::new(&file[..]).unwrap();
        for (k, update) in updates.iter().enumerate() {
            let step = replay.step().unwrap().unwrap();
            assert!(step.same && step.update == *update);
            let zones = replay.navigator().zones();
            assert_eq!(zones.is_empty(), !(60..120).contains(&k));
            assert_eq!(zones.is_closed(Point2D::new(2.3, 1.0)), !zones.is_empty());
        }
        assert_eq!(replay.step().unwrap(), None);
        assert_eq!(replay.navigator().path(), world.navigator.path());

        // Other parameters answer differently.
        let mut slow = Replay::with(&file[..], |c| c.controller.vx_max = 0.1).unwrap();
        let mut same = true;
        while let Some(step) = slow.step().unwrap() {
            same &= step.same;
        }
        assert!(!same);
        // Broken off or no recording at all.
        let mut broken = Replay::new(&file[..file.len() - 5]).unwrap();
        let count = std::iter::from_fn(|| broken.step().unwrap()).count();
        assert_eq!(count, updates.len() - 1);
        assert!(Replay::new(&b"something else"[..]).is_err());
        // A parameter that is not what it was.
        let mut spoiled = file.clone();
        spoiled[20] ^= 64;
        assert!(Replay::new(&spoiled[..]).is_err());
    }

    #[test]
    fn measures_room_as_it_is() {
        use rand::{rngs::StdRng, Rng, SeedableRng};
        let map = Costmap2D::new(23, 17, 0.1, 0.0, 0.0, 0).unwrap();
        let ways = super::super::explain::Ways::new(&map, 0.2);
        let mut rng = StdRng::seed_from_u64(4);
        for _ in 0..50 {
            let set: Vec<bool> = (0..23 * 17).map(|_| rng.random_bool(0.03)).collect();
            let room = ways.room(&set);
            for (c, &found) in room.iter().enumerate() {
                let away =
                    |o: usize| (o % 23).abs_diff(c % 23).pow(2) + (o / 23).abs_diff(c / 23).pow(2);
                let least = (0..set.len()).filter(|&o| set[o]).map(away).min();
                assert_eq!(found as usize, least.unwrap_or(found as usize));
            }
        }
    }
}

fn rectangle([x0, y0, x1, y1]: Block) -> [Point2D; 4] {
    [(x0, y0), (x1, y0), (x1, y1), (x0, y1)].map(|(x, y)| Point2D::new(x, y))
}

fn closed(areas: &[Block]) -> Zones {
    let mut zones = Zones::new();
    for a in areas {
        zones.add_keep_out_area(&rectangle(*a)).unwrap();
    }
    zones
}

/// How far the centre is from a zone.
fn gap(pose: Pose2D, z: Block) -> f64 {
    let out = |v: f64, low: f64, high: f64| (low - v).max(v - high).max(0.0);
    out(pose.x, z[0], z[2]).hypot(out(pose.y, z[1], z[3]))
}

#[test]
fn drives_round_a_zone_to_keep_out_of() {
    let zone = [2.5, 0.0, 3.5, 2.8];
    let mut world = World::new(&[], &[], 2);
    world.navigator.set_zones(closed(&[zone])).unwrap();
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    let mut least = f64::INFINITY;
    while world.tick().status != NavigationStatus::Reached {
        least = least.min(gap(world.pose, zone));
        assert!(world.step < 800, "too slow");
    }
    // The scans show nothing there; a cell of tolerance.
    assert!(least > RADIUS - RES, "{least}");

    // Without it the way is straight, also when it is lifted on the way.
    let mut world = World::new(&[], &[], 2);
    world.navigator.set_zones(closed(&[zone])).unwrap();
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    world.run(0.5);
    world.navigator.set_zones(Zones::new()).unwrap();
    assert_eq!(world.run(20.0), NavigationStatus::Reached);
    assert!(world.navigator.zones().is_empty());
    assert!(world.step < 300, "{}", world.step);
}

#[test]
fn leaves_a_zone_that_it_is_in() {
    let zone = [0.4, 1.0, 1.8, 3.0];
    let mut world = World::new(&[], &[], 0);
    world.navigator.set_zones(closed(&[zone])).unwrap();
    world.navigator.set_goal(Goal::position(4.0, 2.0)).unwrap();
    assert_eq!(world.run(30.0), NavigationStatus::Reached);
}

#[test]
fn leaves_a_zone_next_to_a_wall_without_touching_it() {
    // Once it turned towards the wall, as costs in a zone hid it.
    let cases = [
        (
            (0.73, 1.0, 2.77),
            [0.1, 0.55, 1.4, 1.45],
            [1.95, 2.45, 2.3, 3.05],
        ),
        (
            (0.73, 2.32, 2.58),
            [0.2, 1.65, 1.25, 3.0],
            [1.15, 3.25, 1.45, 3.9],
        ),
    ];
    for ((x, y, yaw), zone, block) in cases {
        let mut world = World::new(&[block], &[], 0);
        world.pose = Pose2D::new(x, y, yaw);
        world.navigator.set_zones(closed(&[zone])).unwrap();
        world.navigator.set_goal(Goal::position(4.5, 3.0)).unwrap();
        assert_eq!(world.run(40.0), NavigationStatus::Reached, "{zone:?}");
        assert_eq!(world.navigator.recoveries(), 0, "{zone:?}");
    }
}

/// Two ways from left to right, of which the upper one is shorter.
const TWO_WAYS: [Block; 3] = [
    [2.5, 0.0, 2.7, 0.5],
    [2.5, 1.3, 2.7, 2.5],
    [2.5, 3.3, 2.7, 4.0],
];

/// Whether the robot goes by the lower way, with these chances that the upper one is
/// shut.
fn goes_below(doubts: &[Doubt]) -> bool {
    let mut world = World::new(&TWO_WAYS, &[], 0);
    world.pose.y = 2.4;
    world.navigator.set_doubts(doubts.to_vec());
    world.navigator.set_goal(Goal::position(4.5, 2.4)).unwrap();
    let mut below = false;
    for _ in 0..800 {
        if world.tick().status == NavigationStatus::Reached {
            return below;
        }
        below |= (world.pose.x - 2.6).abs() < 0.1 && world.pose.y < 2.0;
    }
    panic!("did not arrive");
}

#[test]
fn takes_the_other_way_if_one_is_likely_to_be_shut() {
    let across = |y: f64, chance: f64| -> Vec<Doubt> {
        let at = |k: i32| Point2D::new(2.6, y + 0.2 * f64::from(k));
        (0..5).map(|k| Doubt { at: at(k), chance }).collect()
    };
    assert!(!goes_below(&[]));
    assert!(goes_below(&across(2.5, 0.8)));
    assert!(!goes_below(&across(2.5, 0.02)));
    // If both are, it goes and looks.
    let both = [across(2.5, 0.9), across(0.5, 0.9)].concat();
    assert!(!goes_below(&both));
}

#[test]
fn a_memory_tells_where_a_way_was_shut() {
    use super::memory::{MemoryConfig, SpatialMemory};

    let shut = [2.45, 2.4, 2.75, 3.4];
    let mut memory = SpatialMemory::new(MemoryConfig::default()).unwrap();
    let mut world = World::new(&TWO_WAYS, &[shut], 0);
    world.pose.y = 2.8;
    let goal = Goal::position(4.5, 2.4);
    world.navigator.set_goal(goal).unwrap();
    while world.tick().status != NavigationStatus::Reached {
        assert!(world.step < 1200, "did not arrive");
        let time = world.step as f64 * 0.05;
        memory.observe(&world.navigator, time);
    }
    let doubts = memory.doubts(86_400.0);
    // Nothing that is on the map or was only noise.
    let near = |d: &Doubt| d.at.x > 2.2 && d.at.x < 3.0 && d.at.y > 2.1 && d.at.y < 3.6;
    assert!(doubts.len() > 3 && doubts.iter().all(near), "{doubts:?}");
    assert!(goes_below(&doubts));

    // A recording has them, too.
    let map = cells(&TWO_WAYS)
        .iter()
        .map(|&o| 100 * i8::from(o))
        .collect::<Vec<i8>>();
    let map = OccupancyMap {
        width: W,
        height: H,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &map,
    };
    let config = world.navigator.config().clone();
    let mut file = Vec::new();
    let mut recorder = record::Recorder::new(config, &map, &mut file).unwrap();
    recorder.set_doubts(doubts);
    recorder.set_goal(goal).unwrap();
    let mut world = World::new(&TWO_WAYS, &[], 0);
    world.pose.y = 2.4;
    recorder.observe_scan(&world.scan());
    recorder.update(&RobotState {
        pose: world.pose,
        linear: 0.0,
        angular: 0.0,
        time: 0.0,
    });
    let path = recorder.path().to_vec();
    drop(recorder);
    let mut replay = record::Replay::new(file.as_slice()).unwrap();
    assert!(replay.step().unwrap().unwrap().same);
    assert_eq!(replay.navigator().path(), path);
    assert!(path.iter().any(|p| p.y < 1.4));
}

#[test]
fn goes_slowly_where_it_has_to_and_brakes_in_time() {
    for (limit, delay) in [(0.2, 0), (0.2, 4), (0.05, 0)] {
        let zone = [2.0, 0.0, if limit < 0.1 { 2.8 } else { 4.0 }, 4.0];
        let mut zones = Zones::new();
        zones.add_slow_area(&rectangle(zone), limit).unwrap();
        let mut world = World::new(&[], &[], delay);
        world.navigator.set_zones(zones).unwrap();
        world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
        let (mut fastest, mut hardest, mut outside) = (0.0f64, 0.0f64, 0.0f64);
        loop {
            let before = world.speed.0;
            if world.tick().status == NavigationStatus::Reached {
                break;
            }
            assert!(world.step < 1200, "too slow");
            if gap(world.pose, zone) == 0.0 {
                fastest = fastest.max(world.speed.0);
            } else {
                outside = outside.max(world.speed.0);
                if world.pose.x < 2.0 {
                    hardest = hardest.max((before - world.speed.0) / 0.05);
                }
            }
        }
        assert!(fastest <= limit + 0.02, "{limit}, {delay}: {fastest}");
        assert!(outside > 0.45, "{outside}");
        assert!(hardest < 1.0, "{limit}, {delay}: {hardest}");
        assert_eq!(world.navigator.recoveries(), 0);
    }
}

#[test]
fn a_mask_says_the_same_as_a_filter_of_nav2() {
    // Unknown, free, and more; the second row is of 1 m cells further up.
    let cells = [-1, 0, 50, 100];
    let mask = OccupancyMap {
        width: 4,
        height: 1,
        resolution: 1.0,
        origin: Point2D::new(1.0, 1.0),
        cells: &cells,
    };
    let at = |k: usize| Point2D::new(1.5 + k as f64, 1.5);
    let limits = |base, multiplier, unit| {
        let mut zones = Zones::new();
        zones
            .add_speed_limits(&mask, base, multiplier, unit)
            .unwrap();
        [0, 1, 2, 3].map(|k| zones.speed_limit(at(k), 0.5))
    };
    let percent = limits(100.0, -1.0, SpeedUnit::Percent);
    assert_eq!(percent, [None, None, Some(0.25), None]);
    let speed = limits(0.0, 0.004, SpeedUnit::MetresPerSecond);
    assert_eq!(speed, [None, None, Some(0.2), Some(0.4)]);

    let mut zones = Zones::new();
    zones.add_keep_out(&mask).unwrap();
    assert_eq!(
        [0, 1, 2, 3].map(|k| zones.is_closed(at(k))),
        [false, false, false, true]
    );
    let mut world = World::new(&[], &[], 0);
    world.navigator.set_zones(zones.clone()).unwrap();
    world.navigator.global.update_map(world.pose);
    let costs = world.navigator.global_costmap();
    assert_eq!(costs.cost_at_world(3.1, 1.5), Some(127));
    assert_eq!(
        costs.cost_at_world(3.9, 1.5),
        Some(INSCRIBED_INFLATED_OBSTACLE)
    );
    assert_eq!(
        costs.cost_at_world(4.5, 1.5),
        Some(INSCRIBED_INFLATED_OBSTACLE)
    );
    assert_eq!(costs.cost_at_world(1.5, 1.5), Some(0));

    assert!(zones.open_nearest(at(0)));
    assert!(!zones.is_closed(at(3)) && !zones.open_nearest(at(0)));
    assert!(Zones::new()
        .add_slow_area(&rectangle([0.0; 4]), 0.1)
        .is_err());
    assert!(Zones::new().add_keep_out_area(&[at(0), at(1)]).is_err());
}

#[test]
fn tells_which_zone_is_in_the_way() {
    let ask = |hidden: &[Block], zones: &[Block], goal: (f64, f64)| {
        let mut world = World::new(&[], hidden, 0);
        world.navigator.set_zones(closed(zones)).unwrap();
        let goal = Goal::position(goal.0, goal.1);
        world.navigator.set_goal(goal).unwrap();
        world.run(100.0);
        assert_eq!(world.navigator.status(), NavigationStatus::Failed);
        world
    };
    let across = [3.0, 0.0, 3.4, 4.0];
    let world = ask(&[], &[across, [0.2, 0.2, 0.4, 0.4]], (5.0, 2.0));
    let answer = world.navigator.explain();
    let [problem] = &answer.problems[..] else {
        panic!("{answer}");
    };
    let by_zone = |r: &Reason| {
        matches!(
            r,
            Reason::TooNarrow {
                by: Obstacle::Zone,
                ..
            }
        )
    };
    assert!(by_zone(&problem.reason), "{answer}");
    let Fix::OpenZones(places) = &problem.fixes[0] else {
        panic!("{answer}");
    };
    let mut zones = world.navigator.zones().clone();
    for p in places {
        assert!(zones.open_nearest(*p));
    }
    assert!(!zones.is_closed(Point2D::new(3.2, 2.0)) && zones.is_closed(Point2D::new(0.3, 0.3)));
    let mut world = world;
    world.navigator.set_zones(zones).unwrap();
    world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
    assert_eq!(world.run(30.0), NavigationStatus::Reached);

    // The goal is in one.
    let answer = ask(&[], &[[4.0, 1.0, 5.9, 3.0]], (4.9, 2.0))
        .navigator
        .explain();
    let blocked = |r: &Reason| {
        matches!(
            r,
            Reason::GoalBlocked {
                by: Obstacle::Zone,
                ..
            }
        )
    };
    assert!(blocked(&answer.problems[0].reason), "{answer}");
    let fixes = &answer.problems[0].fixes;
    assert!(
        matches!(fixes[..], [Fix::MoveGoal(_), Fix::OpenZones(_)]),
        "{answer}"
    );

    // A zone leaves a way only through what was seen.
    let world = ask(&[[1.9, 0.0, 2.1, 4.0]], &[across], (5.0, 2.0));
    let answer = world.navigator.explain();
    let [first, second] = &answer.problems[..] else {
        panic!("{answer}");
    };
    assert!(by_zone(&first.reason), "{answer}");
    assert!(matches!(first.fixes[..], [Fix::OpenZones(_)]), "{answer}");
    assert!(matches!(second.fixes[..], [Fix::Clear(_)]), "{answer}");
}

#[test]
fn keeps_out_of_zones_beyond_its_window() {
    // Two corridors of 2 m along x, 80 m long, joined at both ends.
    let (w, h) = (800, 60);
    let cells: Vec<i8> = (0..w * h)
        .map(|i| {
            let (x, y) = (i % w, i / w);
            let edge = x == 0 || y == 0 || x == w - 1 || y == h - 1;
            let middle = (28..32).contains(&y) && (30..w - 30).contains(&x);
            100 * i8::from(edge || middle)
        })
        .collect();
    let map = OccupancyMap {
        width: w,
        height: h,
        resolution: 0.1,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let config = NavigatorConfig {
        map_window: 30.0,
        ..Default::default()
    };
    let mut navigator = Navigator::new(config, &map).unwrap();
    let mut side = |zones: Zones| {
        navigator.set_zones(zones).unwrap();
        navigator.set_goal(Goal::position(78.0, 1.0)).unwrap();
        let pose = Pose2D::new(1.5, 1.4, 0.0);
        let scan = Scan::from_ranges(pose, 0.0, 0.0, 0.1, &[f64::INFINITY; 60], (0.1, 3.5));
        navigator.observe_scan(&scan);
        navigator.update(&RobotState {
            pose,
            linear: 0.0,
            angular: 0.0,
            time: 0.0,
        });
        let middle = navigator.path().iter().find(|p| p.x > 20.0);
        middle.map(|p| p.y > 3.0)
    };
    assert_eq!(side(Zones::new()), Some(false));
    assert_eq!(side(closed(&[[60.0, 0.0, 61.0, 3.0]])), Some(true));
    assert_eq!(side(Zones::new()), Some(false));
}

/// 0.9 m x 0.5 m.
fn long() -> Option<Footprint> {
    Some(Footprint::rectangle(0.45, 0.45, 0.5).unwrap())
}

fn drive_long(known: &[Block], hidden: &[Block], start: Pose2D, goal: Goal) -> World {
    let mut world = World::with_footprint(known, hidden, 1, long());
    world.pose = start;
    world.navigator.set_goal(goal).unwrap();
    let status = world.run(60.0);
    println!(
        "{status:?} after {:.1} s, {} recoveries, at {:?}: {}",
        world.step as f64 * 0.05,
        world.navigator.recoveries(),
        world.pose,
        world.navigator.explain()
    );
    assert_eq!(status, NavigationStatus::Reached);
    world
}

#[test]
fn a_long_robot_goes_through_a_narrow_door() {
    // 0.75 m wide, while the robot is 1.03 m from corner to corner.
    let walls = [[3.0, 0.0, 3.2, 1.7], [3.0, 2.45, 3.2, 4.0]];
    let start = Pose2D::new(1.0, 0.8, std::f64::consts::FRAC_PI_2);
    drive_long(&walls, &[], start, Goal::pose(Pose2D::new(5.0, 3.0, 3.0)));
}

#[test]
fn a_long_robot_backs_out_of_a_dead_end() {
    let walls = [[2.0, 0.0, 6.0, 1.55], [2.0, 2.4, 6.0, 4.0]];
    let start = Pose2D::new(5.0, 2.0, 0.0);
    drive_long(&walls, &[], start, Goal::position(1.0, 3.0));
}

#[test]
fn a_long_robot_parks_backwards() {
    let walls = [[2.0, 0.0, 6.0, 1.55], [2.0, 2.4, 6.0, 4.0]];
    let start = Pose2D::new(1.0, 1.0, 0.0);
    let goal = Goal::pose(Pose2D::new(4.5, 2.0, std::f64::consts::PI));
    drive_long(&walls, &[], start, goal);
}

fn long_why(known: &[Block], hidden: &[Block], goal: Goal) -> Explanation {
    let mut world = World::with_footprint(known, hidden, 1, long());
    world.navigator.set_goal(goal).unwrap();
    world.run(60.0);
    let why = world.navigator.explain();
    println!("{why}");
    why
}

/// With the first fix the robot gets there.
fn long_gets_there(known: &[Block], hidden: &[Block], goal: Goal) {
    drive_long(known, hidden, Pose2D::new(1.0, 2.0, 0.0), goal);
}

#[test]
fn a_long_robot_tells_that_a_heading_does_not_fit() {
    // Along the bay it fits, but not across.
    let walls = [[2.5, 0.0, 6.0, 1.55], [2.5, 2.4, 6.0, 4.0]];
    let up = Goal::pose(Pose2D::new(4.5, 2.0, std::f64::consts::FRAC_PI_2));
    let why = long_why(&walls, &[], up);
    assert_eq!(why.problems.len(), 1);
    let problem = &why.problems[0];
    assert!(matches!(
        problem.reason,
        Reason::HeadingBlocked {
            yaw: Some(_),
            by: Obstacle::OnMap,
            ..
        }
    ));
    let Fix::TurnGoal(yaw) = problem.fixes[0] else {
        panic!("{why}")
    };
    long_gets_there(&walls, &[], Goal::pose(Pose2D::new(4.5, 2.0, yaw)));
}

#[test]
fn a_long_robot_tells_where_it_cannot_turn() {
    // An alley 0.8 m wide with a right angle; a box narrows the corner, but not
    // so much that something round and as wide as the robot could not pass.
    let walls = [
        [2.0, 0.0, 6.0, 1.6],
        [2.0, 2.4, 3.6, 4.0],
        [4.4, 1.6, 6.0, 4.0],
    ];
    let box_ = [3.6, 2.2, 3.8, 2.4];
    let goal = Goal::position(4.0, 3.4);
    long_gets_there(&walls, &[], goal);
    let why = long_why(&walls, &[box_], goal);
    assert_eq!(why.problems.len(), 1);
    let problem = &why.problems[0];
    let Reason::NoRoomToTurn { at, .. } = problem.reason else {
        panic!("{why}")
    };
    assert!((at.x - 4.0).hypot(at.y - 2.0) < 0.8, "{why}");
    let Fix::Clear(places) = &problem.fixes[0] else {
        panic!("{why}")
    };
    assert_eq!(places.len(), 1);
    assert!((places[0].x - 3.7).hypot(places[0].y - 2.3) < 0.2, "{why}");
}

#[test]
fn a_long_robot_tells_that_a_corner_touches_something() {
    // The map says that a wall is where its front left corner is.
    let mut world = World::with_footprint(&[[1.3, 2.15, 1.6, 2.5]], &[], 1, long());
    world.navigator.set_goal(Goal::position(4.0, 2.0)).unwrap();
    let state = RobotState {
        pose: world.pose,
        linear: 0.0,
        angular: 0.0,
        time: 0.0,
    };
    world.navigator.observe_scan(&world.scan());
    // The base is stuck.
    for k in 0..200 {
        let time = 0.05 * f64::from(k);
        world.navigator.update(&RobotState { time, ..state });
        let scan = Scan {
            time,
            ..world.scan()
        };
        world.navigator.observe_scan(&scan);
    }
    let why = world.navigator.explain();
    println!("{why}");
    let touches = |p: &&explain::Problem| matches!(p.reason, Reason::CornerBlocked { .. });
    let problem = why.problems.iter().find(touches).unwrap();
    assert!(matches!(problem.fixes[..], [Fix::MoveRobot(_)]), "{why}");
}

#[test]
fn stops_beside_a_table_without_dithering() {
    // As an arm wants it: near the table, within a few centimetres. Costs rise
    // towards the table, and the controller alone turns to and fro there.
    // The laser sees it one cell nearer than it is on the map.
    let table = [4.5, 1.0, 5.5, 3.0];
    let seen = [4.45, 1.0, 4.5, 3.0];
    let mut took = Vec::new();
    for (x, y, yaw) in [
        (4.15, 1.4, 0.0),
        (4.15, 2.0, 0.0),
        (4.15, 2.7, 1.57),
        (4.13, 2.4, -1.57),
    ] {
        for start in [(1.0, 1.0, 1.5), (1.0, 3.2, 0.0), (2.0, 2.0, 3.0)] {
            let mut world = World::new(&[table], &[seen], 0);
            let config = NavigatorConfig {
                robot_radius: 0.3,
                goal_tolerance: 0.1,
                goal_approach: 0.05,
                inflation: InflationLayerConfig {
                    inflation_radius: 0.7,
                    cost_scaling_factor: 6.0,
                    ..world.navigator.config().inflation
                },
                ..world.navigator.config().clone()
            };
            let cells: Vec<i8> = cells(&[table]).iter().map(|&o| 100 * i8::from(o)).collect();
            let map = OccupancyMap {
                width: W,
                height: H,
                resolution: RES,
                origin: Point2D::new(0.0, 0.0),
                cells: &cells,
            };
            world.navigator = Navigator::new(config, &map).unwrap();
            world.pose = Pose2D::new(start.0, start.1, start.2);
            let goal = Goal::pose(Pose2D::new(x, y, yaw));
            world.navigator.set_goal(goal).unwrap();
            let (mut near, mut turning) = (0, 0);
            loop {
                let status = world.tick().status;
                if status == NavigationStatus::Reached {
                    break;
                }
                assert!(world.step < 1200, "too slow to {goal:?} from {start:?}");
                turning += usize::from(status == NavigationStatus::Turning);
                near += usize::from(world.distance(x, y) < 0.5);
            }
            assert!(world.distance(x, y) < 0.12);
            took.push((near - turning) as f64 * 0.05);
        }
    }
    let worst = took.iter().copied().fold(0.0, f64::max);
    assert!(worst < 3.2, "the last 0.5 m took {took:.1?} s");
}

/// When it stopped for the first time without a way, and when and how it ended \[s\].
fn to_a_taken_goal(world: &mut World, leaves: Option<f64>) -> (f64, f64, NavigationStatus) {
    world.navigator.set_goal(Goal::position(4.5, 2.0)).unwrap();
    let mut stopped = None;
    loop {
        let status = world.tick().status;
        let now = world.step as f64 * 0.05;
        if matches!(status, NavigationStatus::Recovering(_)) {
            stopped.get_or_insert(now);
        }
        if stopped.is_some_and(|s| leaves.is_some_and(|l| now > s + l)) {
            world.cells = cells(&[]);
        }
        if matches!(status, NavigationStatus::Reached | NavigationStatus::Failed) {
            return (stopped.unwrap_or(now), now, status);
        }
        assert!(now < 90.0, "too slow");
    }
}

#[test]
fn gives_up_soon_if_the_goal_is_taken() {
    // Something stands there: one wait, in case it leaves.
    let taken = [4.4, 1.9, 4.6, 2.1];
    let mut world = World::new(&[], &[taken], 0);
    let (stopped, end, status) = to_a_taken_goal(&mut world, None);
    assert_eq!(status, NavigationStatus::Failed);
    assert!((4.9..7.0).contains(&(end - stopped)), "{}", end - stopped);

    // It leaves, and the robot goes on at once.
    let mut world = World::new(&[], &[taken], 0);
    let (stopped, end, status) = to_a_taken_goal(&mut world, Some(2.0));
    assert_eq!(status, NavigationStatus::Reached);
    assert!(end - stopped < 11.0, "{}", end - stopped);

    // What is on the map does not.
    let mut world = World::new(&[taken], &[], 0);
    let (_, end, status) = to_a_taken_goal(&mut world, None);
    assert_eq!(status, NavigationStatus::Failed);
    assert!(end < 2.0, "{end}");
}

#[test]
fn is_patient_with_someone_who_walked_to_the_goal() {
    // Comes as the robot does, stands there for ten seconds and goes on.
    let mut world = World::new(&[], &[], 0);
    world.post = Some(|t| {
        let y = match t {
            t if t < 5.0 => 3.7 - 0.34 * t,
            t if t < 17.0 => 2.0,
            t => (2.0 - 0.5 * (t - 17.0)).max(0.3),
        };
        Point2D::new(4.5, y)
    });
    let (_, end, status) = to_a_taken_goal(&mut world, None);
    assert_eq!(status, NavigationStatus::Reached, "after {end} s");
}

mod orders {
    use super::super::orders::NoWayKind;
    use super::*;

    fn length(way: &[Pose2D]) -> f64 {
        let steps = way.windows(2);
        steps
            .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
            .sum()
    }

    fn path(points: &[(f64, f64)]) -> Vec<Pose2D> {
        points.iter().map(|p| Pose2D::new(p.0, p.1, 0.0)).collect()
    }

    /// A wall across with a door at the top.
    const WALL: Block = [3.0, 0.0, 3.1, 2.8];

    #[test]
    fn tells_the_way_without_driving() {
        let mut world = World::new(&[WALL], &[], 0);
        world.run(0.2);
        let goal = Goal::pose(Pose2D::new(5.0, 1.0, 1.0));
        let way = world.navigator.way(None, &[goal]).unwrap();
        assert!((5.0..7.0).contains(&length(&way)), "{}", length(&way));
        assert!((way[0].x - 1.0).hypot(way[0].y - 2.0) < 0.1);
        let last = way[way.len() - 1];
        assert!((last.x - 5.0).hypot(last.y - 1.0) < 0.1 && last.yaw == 1.0);
        // From somewhere else, and through several.
        let from = Some(Pose2D::new(5.0, 3.0, 0.0));
        let near = world.navigator.way(from, &[goal]).unwrap();
        assert!((1.8..2.4).contains(&length(&near)), "{}", length(&near));
        let goals = [Goal::position(1.0, 3.0), Goal::position(5.0, 3.0), goal];
        let all = world.navigator.way(None, &goals).unwrap();
        assert!((6.6..8.0).contains(&length(&all)), "{}", length(&all));
        world.run(1.0);
        assert_eq!(world.pose, Pose2D::new(1.0, 2.0, 0.0));
        assert_eq!(world.navigator.status(), NavigationStatus::Idle);
    }

    #[test]
    fn tells_why_there_is_no_way() {
        let shut: Block = [3.0, 2.8, 3.1, 4.0];
        let mut world = World::new(&[WALL], &[shut], 0);
        world.pose = Pose2D::new(2.0, 2.8, 0.0);
        world.run(0.5);
        let mut why = |from: Option<(f64, f64)>, goals: &[(f64, f64)]| {
            let from = from.map(|p| Pose2D::new(p.0, p.1, 0.0));
            let goals: Vec<Goal> = goals.iter().map(|g| Goal::position(g.0, g.1)).collect();
            world.navigator.way(from, &goals).unwrap_err()
        };
        // Shut by what was seen since.
        let no = why(None, &[(1.0, 1.0), (5.0, 1.0)]);
        assert_eq!((no.kind, no.goal), (NoWayKind::Shut, 1));
        assert!(
            no.to_string().contains("something that is not on the map"),
            "{no}"
        );
        assert_eq!(why(None, &[(0.1, 0.1)]).kind, NoWayKind::GoalBlocked);
        assert_eq!(why(None, &[(9.0, 1.0)]).kind, NoWayKind::GoalOffMap);
        assert_eq!(
            why(Some((-3.0, 1.0)), &[(1.0, 1.0)]).kind,
            NoWayKind::StartOffMap
        );
        assert_eq!(
            why(Some((0.02, 0.02)), &[(1.0, 1.0)]).kind,
            NoWayKind::StartBlocked
        );
        assert_eq!(why(None, &[]).kind, NoWayKind::NoGoals);
        let map = vec![0; W * H];
        let map = OccupancyMap {
            width: W,
            height: H,
            resolution: RES,
            origin: Point2D::new(0.0, 0.0),
            cells: &map,
        };
        let mut new = Navigator::new(NavigatorConfig::default(), &map).unwrap();
        let no = new.way(None, &[Goal::position(1.0, 1.0)]).unwrap_err();
        assert_eq!(no.kind, NoWayKind::NoPose);
    }

    #[test]
    fn finds_what_cannot_be_reached_before_it_sets_off() {
        // A room without a door on the map, and a way that something else shuts for now.
        let room: [Block; 2] = [[4.8, 2.4, 5.9, 2.5], [4.8, 2.4, 4.9, 4.0]];
        let shut: Block = [3.0, 2.8, 3.1, 4.0];
        let known = [WALL, room[0], room[1]];
        let goals = |all: &[(f64, f64)]| -> Vec<Goal> {
            all.iter().map(|g| Goal::position(g.0, g.1)).collect()
        };
        let all = goals(&[(1.0, 1.0), (5.4, 3.2), (9.0, 1.0), (5.0, 1.0), (1.0, 3.0)]);
        let found = |world: &mut World| -> Vec<(usize, NoWayKind, bool)> {
            let none = world.navigator.unreachable(None, &all);
            none.iter().map(|n| (n.goal, n.kind, n.for_good)).collect()
        };
        use NoWayKind::{GoalOffMap, Shut};
        let mut open = World::new(&known, &[], 0);
        open.pose = Pose2D::new(2.0, 2.8, 0.0);
        open.run(0.5);
        let inside = found(&mut open)[0];
        assert_eq!((inside.0, inside.2), (1, true));
        assert_eq!(found(&mut open)[1..], [(2, GoalOffMap, true)]);
        assert_eq!(open.navigator.status(), NavigationStatus::Idle);
        let end = |k: usize| all[k];
        assert!(open.navigator.end_of_way(None, end(1)).is_none());
        assert!(open.navigator.end_of_way(None, end(2)).is_none());
        let there = open.navigator.end_of_way(None, end(3)).unwrap();
        assert!((there.x - 5.0).hypot(there.y - 1.0) < 0.1, "{there:?}");
        // The others are still judged from the last that can be reached.
        let mut world = World::new(&known, &[shut], 0);
        world.pose = Pose2D::new(2.0, 2.8, 0.0);
        world.run(0.5);
        let none = found(&mut world);
        assert_eq!(none.len(), 3, "{none:?}");
        assert!(none[0].2 && none[1].2, "{none:?}");
        assert_eq!(none[2], (3, Shut, false));
        // A zone is for good as well.
        let mut world = World::new(&known, &[], 0);
        let zones = closed(&[[2.5, 2.0, 3.5, 4.0]]);
        world.navigator.set_zones(zones).unwrap();
        world.pose = Pose2D::new(1.0, 2.8, 0.0);
        world.run(0.5);
        assert_eq!(found(&mut world)[2], (3, Shut, true));
        // Nobody knows where it is: there is nothing to say about any of them.
        let mut new = World::new(&known, &[], 0);
        assert_eq!(found(&mut new), [(0, NoWayKind::NoPose, false)]);
    }

    #[test]
    fn a_question_does_not_disturb_a_drive() {
        let mut world = World::new(&[WALL], &[[1.8, 1.8, 2.1, 2.1]], 2);
        world.navigator.set_goal(Goal::position(5.0, 1.0)).unwrap();
        world.run(2.0);
        for _ in 0..40 {
            world
                .navigator
                .way(None, &[Goal::position(1.0, 1.0)])
                .unwrap();
            world.run(0.25);
        }
        assert_eq!(world.run(20.0), NavigationStatus::Reached);
        assert!(world.distance(5.0, 1.0) < 0.25);
    }

    #[test]
    fn follows_a_path_and_no_other() {
        let mut world = World::new(&[], &[], 2);
        // Not the shortest way.
        let way = path(&[(1.0, 2.0), (1.0, 3.2), (4.0, 3.2), (4.0, 1.0)]);
        world.navigator.follow_path(&way).unwrap();
        let (mut off, mut up) = (0.0_f64, 0.0_f64);
        let mut left = f64::INFINITY;
        while world.step < 800 && world.navigator.status() != NavigationStatus::Reached {
            world.run(0.05);
            let p = Point2D::new(world.pose.x, world.pose.y);
            let to = |w: &[Pose2D]| {
                let end = |p: &Pose2D| Point2D::new(p.x, p.y);
                distance_to_segment(p, end(&w[0]), end(&w[1]))
            };
            off = off.max(way.windows(2).map(to).fold(f64::INFINITY, f64::min));
            up = up.max(p.y);
            if world.navigator.is_following() {
                let now = length(world.navigator.path_left());
                assert!(now <= left + 1e-9, "{now} after {left}");
                left = now;
            }
        }
        assert_eq!(world.navigator.status(), NavigationStatus::Reached);
        assert!(off < 0.35 && up > 2.9, "{off} beside the path, up to {up}");
        assert!(world.distance(4.0, 1.0) < 0.25 && world.pose.yaw.abs() < 0.3);
        assert!(world.navigator.path_left().is_empty());
    }

    #[test]
    fn follows_a_path_that_ends_where_it_begins_and_crosses_itself() {
        let mut world = World::new(&[], &[], 0);
        world.pose = Pose2D::new(3.0, 2.0, 0.0);
        let eight = [
            (3.0, 2.0),
            (4.5, 3.0),
            (4.5, 1.0),
            (1.5, 3.0),
            (1.5, 1.0),
            (3.0, 2.0),
        ];
        world.navigator.follow_path(&path(&eight)).unwrap();
        let mut came = [f64::INFINITY; 4];
        while world.step < 1200 && world.navigator.status() != NavigationStatus::Reached {
            world.run(0.05);
            for (c, p) in came.iter_mut().zip(&eight[1..5]) {
                *c = c.min(world.distance(p.0, p.1));
            }
        }
        assert_eq!(world.navigator.status(), NavigationStatus::Reached);
        assert!(came.iter().all(|&c| c < 0.5), "{came:?}");
        assert!(world.distance(3.0, 2.0) < 0.25);
    }

    #[test]
    fn gives_up_a_path_that_is_shut_and_says_where() {
        let mut world = World::new(&[], &[[3.0, 0.0, 3.2, 3.0]], 0);
        world
            .navigator
            .follow_path(&path(&[(1.0, 1.0), (5.0, 1.0)]))
            .unwrap();
        assert_eq!(world.run(40.0), NavigationStatus::Failed);
        assert_eq!(world.navigator.recoveries(), 0);
        let why = world.navigator.explain();
        let Some(Reason::HeldBack { at, .. }) = why.problems.first().map(|p| &p.reason) else {
            panic!("{why}");
        };
        assert!(
            (at.x - 3.0).abs() < 0.15 && (at.y - 1.0).abs() < 0.5,
            "{why}"
        );
        // There is another way, and it still takes goals.
        world.navigator.set_goal(Goal::position(5.0, 1.0)).unwrap();
        assert_eq!(world.run(40.0), NavigationStatus::Reached);
        assert!(world
            .navigator
            .follow_path(&path(&[(1.0, 1.0), (9.0, 1.0)]))
            .is_err());
        assert!(world.navigator.follow_path(&[]).is_err());
        assert_eq!(world.navigator.status(), NavigationStatus::Reached);
    }

    #[test]
    fn does_not_go_to_and_fro_in_front_of_a_wall_for_ever() {
        for wall in [[4.0, 0.0, 4.1, 4.0], [3.0, 0.0, 3.1, 2.8]] {
            let mut world = World::new(&[wall], &[], 1);
            world
                .navigator
                .follow_path(&path(&[(1.0, 1.5), (5.0, 1.5)]))
                .unwrap();
            assert_eq!(world.run(30.0), NavigationStatus::Failed, "{wall:?}");
        }
    }

    #[test]
    fn a_long_robot_follows_its_own_way_backwards() {
        let mut world = World::with_footprint(&[], &[], 0, long());
        world.pose = Pose2D::new(2.0, 2.0, 0.0);
        let back: Vec<Pose2D> = (0..=20)
            .map(|k| Pose2D::new(3.0 - 0.1 * f64::from(k), 2.0, 1e-3))
            .collect();
        world.pose.x = 3.0;
        world.navigator.follow_path(&back).unwrap();
        let mut turned = 0.0_f64;
        while world.step < 800 && world.navigator.status() != NavigationStatus::Reached {
            world.run(0.05);
            turned = turned.max(world.pose.yaw.abs());
        }
        assert_eq!(world.navigator.status(), NavigationStatus::Reached);
        assert!(world.distance(1.0, 2.0) < 0.25 && turned < 0.6, "{turned}");
        // And forwards with the heading left as it is.
        let on = path(&[(1.0, 2.0), (4.0, 2.0)]);
        world.navigator.follow_path(&on).unwrap();
        assert_eq!(world.run(30.0), NavigationStatus::Reached);
        assert!(world.distance(4.0, 2.0) < 0.25);
    }

    #[test]
    fn makes_movements() {
        let mut world = World::new(&[], &[], 2);
        world.pose = Pose2D::new(3.0, 2.0, 0.5);
        let go = |world: &mut World, m: Movement, speed: Option<f64>, time: Option<f64>| {
            world.navigator.make_movement(m, speed, time).unwrap();
            let status = world.run(30.0);
            world.run(1.0);
            (status, world.navigator.movement().unwrap())
        };
        let (status, (how, done)) = go(&mut world, Movement::Drive(-0.5), Some(0.3), Some(10.0));
        assert_eq!(
            (status, how),
            (NavigationStatus::Reached, MotionStatus::Finished)
        );
        assert!((world.distance(3.0, 2.0) - 0.5).abs() < 0.04 && done > 0.49);
        assert!(world.pose.x < 2.7 && (world.pose.yaw - 0.5).abs() < 0.02);
        let (_, (_, done)) = go(&mut world, Movement::Drive(0.5), None, None);
        assert!(world.distance(3.0, 2.0) < 0.05 && done > 0.49);
        let (status, (_, done)) = go(&mut world, Movement::Spin(3.0), None, None);
        assert_eq!(status, NavigationStatus::Reached);
        assert!((normalize_angle(world.pose.yaw - 3.5)).abs() < 0.15 && done >= 3.0);
        assert!(world.distance(3.0, 2.0) < 0.05);
        let (status, (how, done)) = go(&mut world, Movement::Drive(1.0), Some(0.1), Some(2.0));
        assert_eq!(
            (status, how),
            (NavigationStatus::Failed, MotionStatus::TimedOut)
        );
        assert!((0.1..0.25).contains(&done), "{done}");
        assert!(world
            .navigator
            .make_movement(Movement::Drive(1.0), Some(0.0), None)
            .is_err());
        world
            .navigator
            .make_movement(Movement::Drive(1.0), None, None)
            .unwrap();
        world.run(0.5);
        world.navigator.cancel();
        world.run(1.0);
        assert_eq!(world.speed, (0.0, 0.0));
        world.navigator.set_goal(Goal::position(3.0, 2.0)).unwrap();
        assert_eq!(world.run(20.0), NavigationStatus::Reached);
        assert_eq!(world.navigator.movement(), None);
    }

    #[test]
    fn a_movement_stops_for_what_is_in_the_way() {
        let mut world = World::new(&[], &[[2.2, 1.5, 2.4, 2.5]], 2);
        world.pose = Pose2D::new(3.2, 2.0, 0.0);
        world
            .navigator
            .make_movement(Movement::Drive(-1.5), Some(0.3), None)
            .unwrap();
        assert_eq!(world.run(20.0), NavigationStatus::Failed);
        assert_eq!(world.navigator.movement().unwrap().0, MotionStatus::Blocked);
        assert!((2.6..2.9).contains(&world.pose.x), "{:?}", world.pose);
        let why = world.navigator.explain();
        let Some(Reason::HeldBack { at, .. }) = why.problems.first().map(|p| &p.reason) else {
            panic!("{why}");
        };
        assert!((at.x - 2.4).abs() < 0.1, "{why}");
        // Somebody is waited for.
        world
            .navigator
            .make_movement(Movement::Drive(-0.3), None, None)
            .unwrap();
        world.run(1.0);
        world.cells = cells(&[]);
        assert_eq!(
            world.run(20.0),
            NavigationStatus::Reached,
            "{:?}",
            world.pose
        );
        world.cells = cells(&[[2.2, 1.5, 2.4, 2.5]]);
        // Right in front of something, it may still back off.
        world.pose = Pose2D::new(2.0 - 0.02, 2.0, 0.0);
        world.speed = (0.0, 0.0);
        world.run(0.5);
        world
            .navigator
            .make_movement(Movement::Drive(-0.3), None, None)
            .unwrap();
        assert_eq!(
            world.run(20.0),
            NavigationStatus::Reached,
            "{:?}",
            world.pose
        );
    }

    #[test]
    fn what_was_asked_for_is_recorded() {
        let occupancy: Vec<i8> = cells(&[WALL]).iter().map(|&o| 100 * i8::from(o)).collect();
        let map = OccupancyMap {
            width: W,
            height: H,
            resolution: RES,
            origin: Point2D::new(0.0, 0.0),
            cells: &occupancy,
        };
        let mut world = World::new(&[WALL], &[[1.8, 1.8, 2.1, 2.1]], 0);
        let config = world.navigator.config().clone();
        let mut bytes = Vec::new();
        let mut recorder = record::Recorder::new(config, &map, &mut bytes).unwrap();
        let mut ends = 0;
        for step in 0..1000 {
            world.step = step;
            if step % 4 == 0 {
                recorder.observe_scan(&world.scan());
            }
            match step {
                40 => {
                    let way = recorder.way(None, &[Goal::position(2.5, 1.0)]).unwrap();
                    recorder.follow_path(&way).unwrap();
                }
                400 => recorder
                    .make_movement(Movement::Drive(-0.3), Some(0.2), None)
                    .unwrap(),
                500 => recorder
                    .make_movement(Movement::Spin(1.0), None, Some(9.0))
                    .unwrap(),
                600 => drop(recorder.way(None, &[Goal::position(3.0, 1.0)])),
                620 => recorder.set_goal(Goal::position(1.0, 1.0)).unwrap(),
                900 => recorder.drive_by_hand(Some(20.0), 0.3).unwrap(),
                905..=940 => recorder.steer(0.4, 0.2).unwrap(),
                960 => recorder.let_go(),
                _ => {}
            }
            let before = recorder.status();
            let update = recorder.update(&RobotState {
                pose: world.pose,
                linear: world.speed.0,
                angular: world.speed.1,
                time: f64::from(step as u32) * 0.05,
            });
            if update.status == NavigationStatus::Reached && before != update.status {
                ends += 1;
            }
            world.speed = (update.linear, update.angular);
            world.pose = unicycle_step(world.pose, update.linear, update.angular, 0.05);
        }
        // Letting go ends at once, not with an update.
        assert_eq!(ends, 4);
        recorder.flush();
        assert!(recorder.error().is_none());
        drop(recorder);
        let mut replay = record::Replay::new(&bytes[..]).unwrap();
        let mut steps = 0;
        while let Some(step) = replay.step().unwrap() {
            assert!(step.same, "step {steps}");
            steps += 1;
        }
        assert_eq!(steps, 1000);
    }

    #[test]
    fn smooths_a_path_as_far_as_there_is_room() {
        let mut world = World::new(&[WALL], &[], 0);
        world.run(0.2);
        let corner: Vec<Pose2D> = (0..40)
            .map(|k| match k {
                0..=20 => Pose2D::new(1.0 + 0.05 * f64::from(k), 1.0, 0.0),
                _ => Pose2D::new(2.0, 1.0 + 0.05 * f64::from(k - 20), 0.0),
            })
            .collect();
        let smooth = world.navigator.smoothed(&corner).unwrap();
        let sharpest = |way: &[Pose2D]| {
            let turns = way[..way.len() - 1].windows(2);
            turns
                .map(|w| normalize_angle(w[1].yaw - w[0].yaw).abs())
                .fold(0.0, f64::max)
        };
        assert!(sharpest(&smooth) < 0.8, "{}", sharpest(&smooth));
        assert_eq!(
            (smooth.len(), smooth[0].x, smooth[39].y),
            (40, 1.0, corner[39].y)
        );
        assert!(length(&smooth) < length(&corner));
        // Through the wall it fails.
        let through: Vec<Pose2D> = (0..40)
            .map(|k| Pose2D::new(2.0 + 0.05 * f64::from(k), 1.0, 0.0))
            .collect();
        let why = world.navigator.smoothed(&through).unwrap_err().to_string();
        assert!(why.contains("through something"), "{why}");
        assert!(world.navigator.smoothed(&[]).is_err());
    }
}

mod by_hand {
    use super::super::by_hand::Hindrance;
    use super::*;

    impl World {
        /// Somebody holds the stick like this for so long. How fast it was at most.
        fn hold(&mut self, v: f64, w: f64, seconds: f64) -> f64 {
            let mut fastest = 0.0_f64;
            for _ in 0..(seconds / 0.05) as usize {
                self.navigator.steer(v, w).unwrap();
                self.tick();
                fastest = fastest.max(self.speed.0.abs());
            }
            fastest
        }
    }

    fn by_hand(known: &[Block], hidden: &[Block], delay: usize) -> World {
        let mut world = World::new(known, hidden, delay);
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world
    }

    #[test]
    fn stops_in_front_of_a_wall_and_says_so() {
        for (delay, v, wall) in [
            (0, 0.5, [3.0, 0.0, 3.1, 4.0]),
            (4, 0.5, [3.0, 0.0, 3.1, 4.0]),
            (0, -0.5, [0.0, 0.0, 0.3, 4.0]),
        ] {
            let mut world = by_hand(&[], &[wall], delay);
            world.pose.x = 1.9;
            assert!(world.hold(v, 0.0, 12.0) > 0.45);
            let gap = match v > 0.0 {
                true => wall[0] - world.pose.x,
                false => world.pose.x - wall[2],
            } - RADIUS;
            assert!((0.0..0.12).contains(&gap), "{gap} m, {delay} late, {v} m/s");
            let now = world.navigator.by_hand().unwrap();
            let Some(Hindrance::Something { at, distance }) = now.hindrance else {
                panic!("{now:?}");
            };
            assert!((at.y - 2.0).abs() < 0.3 && distance < 0.35, "{now:?}");
            assert_eq!(world.navigator.status(), NavigationStatus::Driving);
            // And away from there at once.
            world.hold(-v, 0.0, 1.5);
            assert!(world.navigator.by_hand().unwrap().hindrance.is_none());
            assert!(world.speed.0.abs() > 0.45);
        }
    }

    #[test]
    fn can_be_turned_away_while_it_is_pushed_at_a_wall() {
        let mut world = by_hand(&[], &[[3.0, 0.0, 3.1, 4.0]], 1);
        world.pose.yaw = 0.2;
        world.hold(0.5, 0.0, 8.0);
        let before = world.pose;
        world.hold(0.5, 0.6, 3.0);
        assert!(
            world.pose.y > before.y + 0.15,
            "{before:?} {:?}",
            world.pose
        );
        assert!(world.pose.yaw > 1.5);
    }

    #[test]
    fn goes_through_a_door_as_it_is_told() {
        let mut world = by_hand(&[], &[[3.0, 0.0, 3.1, 1.6], [3.0, 2.4, 3.1, 4.0]], 0);
        world.hold(0.5, 0.0, 7.0);
        assert!(world.pose.x > 4.2, "{:?}", world.pose);
    }

    #[test]
    fn stops_if_nothing_comes_from_the_stick() {
        let mut world = by_hand(&[], &[], 0);
        world.run(1.0);
        assert_eq!(world.pose, Pose2D::new(1.0, 2.0, 0.0));
        world.hold(0.5, 0.0, 1.0);
        let at = world.pose.x;
        world.run(3.0);
        assert!(world.pose.x - at < 0.4 && world.speed.0 == 0.0);
        assert_eq!(world.navigator.status(), NavigationStatus::Driving);
        assert_eq!(world.navigator.by_hand().unwrap().wanted, (0.0, 0.0));
        world.navigator.let_go();
        assert_eq!(world.navigator.status(), NavigationStatus::Reached);
        assert!(world.navigator.by_hand().is_none());
        // It says nothing any more.
        world.hold(0.5, 0.0, 0.5);
        assert_eq!(world.speed.0, 0.0);
    }

    #[test]
    fn ends_when_the_time_is_over_or_something_else_is_asked_for() {
        let mut world = World::new(&[], &[], 0);
        world.navigator.set_goal(Goal::position(5.0, 2.0)).unwrap();
        world.run(1.0);
        world.navigator.drive_by_hand(Some(2.0), 0.5).unwrap();
        assert!(world.navigator.goals().next().is_none());
        // Time passes without sensors too.
        world.scanning = false;
        world.run(1.5);
        assert_eq!(
            world.navigator.status(),
            NavigationStatus::WaitingForSensors
        );
        let why = world.navigator.explain().to_string();
        assert!(why.to_lowercase().contains("scan"), "{why}");
        let left = world.navigator.by_hand().unwrap().left.unwrap();
        assert!((0.4..0.7).contains(&left), "{left}");
        assert_eq!(world.run(1.0), NavigationStatus::Failed);
        world.scanning = true;
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world.hold(-0.3, 0.0, 0.5);
        world.navigator.set_goal(Goal::position(3.0, 2.0)).unwrap();
        assert!(world.navigator.by_hand().is_none());
        assert_eq!(world.run(20.0), NavigationStatus::Reached);
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world.navigator.cancel();
        assert_eq!(world.navigator.status(), NavigationStatus::Idle);
        for (time, good_for) in [(Some(0.0), 0.5), (None, 0.0), (Some(f64::NAN), 0.5)] {
            assert!(world.navigator.drive_by_hand(time, good_for).is_err());
        }
        assert!(world.navigator.steer(f64::NAN, 0.0).is_err());
    }

    #[test]
    fn lets_somebody_pass_and_never_moves_by_itself() {
        // Crosses 1.5 m ahead.
        let mut world = by_hand(&[], &[], 0);
        world.post = Some(|t| Point2D::new(2.5, 0.5 + 0.5 * t));
        let mut held = false;
        for _ in 0..140 {
            world.hold(0.5, 0.0, 0.05);
            let now = world.navigator.by_hand().unwrap().hindrance;
            held |= matches!(now, Some(Hindrance::SomethingMoving { .. }));
            assert!(world.speed.0 >= 0.0 && world.speed.1 == 0.0);
        }
        assert!(held && world.pose.x > 3.0, "{held} {:?}", world.pose);
        // Somebody comes close, and the stick says nothing.
        let mut world = by_hand(&[], &[], 0);
        world.post = Some(|t| Point2D::new((4.0 - 0.5 * t).max(1.5), 2.0));
        world.run(8.0);
        assert_eq!(world.pose, Pose2D::new(1.0, 2.0, 0.0));
    }

    /// By an odometry that began elsewhere.
    fn without_map(hidden: &[Block], frame: Pose2D) -> World {
        let mut world = by_hand(&[], hidden, 1);
        let config = world.navigator.config().clone();
        world.navigator = Navigator::without_map(config).unwrap();
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world.frame = frame;
        world
    }

    #[test]
    fn needs_no_map() {
        for frame in [Pose2D::new(-700.0, 30.0, 2.0), Pose2D::new(-1.0, -2.0, 0.0)] {
            let mut world = without_map(&[[3.0, 0.0, 3.1, 4.0]], frame);
            world.pose.yaw = 0.2;
            world.hold(0.5, 0.0, 8.0);
            let gap = 3.0 - world.pose.x - RADIUS;
            assert!((0.0..0.12).contains(&gap), "{gap}");
            let now = world.navigator.by_hand().unwrap().hindrance;
            assert!(matches!(now, Some(Hindrance::Something { .. })), "{now:?}");
            let before = world.pose;
            world.hold(0.5, 0.6, 3.0);
            assert!(world.pose.y > before.y + 0.15 && world.pose.yaw > 1.5);

            let mut world = without_map(&[[3.0, 0.0, 3.1, 1.6], [3.0, 2.4, 3.1, 4.0]], frame);
            world.hold(0.5, 0.0, 7.0);
            assert!(world.pose.x > 4.2, "{:?}", world.pose);

            let mut world = without_map(&[], frame);
            world.post = Some(|t| Point2D::new(2.5, 0.5 + 0.5 * t));
            world.hold(0.5, 0.0, 7.0);
            assert!(world.pose.x > 3.0, "{:?}", world.pose);
        }
    }

    #[test]
    fn tells_who_walks_from_walls_that_only_seem_to() {
        // Across, towards the robot and away from it.
        let ways: [fn(f64) -> Point2D; 3] = [
            |t| Point2D::new(2.2, 1.0 + 0.5 * t),
            |t| Point2D::new(3.5 - 0.5 * t, 2.1),
            |t| Point2D::new(1.6 + 0.5 * t, 1.9),
        ];
        for (k, way) in ways.into_iter().enumerate() {
            let mut world = without_map(&[], Pose2D::new(3.0, 3.0, 0.7));
            world.post = Some(way);
            world.run(1.8);
            let moving = world.navigator.moving_obstacles(1.8);
            assert!(moving.len() == 1, "{k}: {moving:?}");
        }
        for k in 0..8 {
            let frame = Pose2D::new(0.3, -0.4, 0.4 * f64::from(k));
            let mut world = without_map(&[[3.0, 0.0, 3.1, 1.6], [3.0, 2.4, 3.1, 4.0]], frame);
            world.hold(0.5, 0.0, 7.0);
            assert!(world.pose.x > 4.4, "{k}: {:?}", world.pose);
        }
    }

    #[test]
    fn makes_movements_without_a_map_and_takes_no_goals() {
        let mut world = without_map(&[[2.4, 0.0, 2.5, 4.0]], Pose2D::new(40.0, -3.0, 1.0));
        let go = Movement::Drive(0.5);
        world.navigator.make_movement(go, None, None).unwrap();
        assert_eq!(world.run(15.0), NavigationStatus::Reached);
        assert!((1.45..1.6).contains(&world.pose.x), "{:?}", world.pose);
        let go = Movement::Drive(2.0);
        world.navigator.make_movement(go, None, None).unwrap();
        assert_eq!(world.run(30.0), NavigationStatus::Failed);
        assert!(world.pose.x < 2.4 - RADIUS);
        let why = world.navigator.explain().to_string();
        assert!(!why.contains("map") && why.contains("held back"), "{why}");
        // Also where the cells are that it has for a map.
        let goal = Goal::position(0.05, 0.05);
        let why = world.navigator.set_goal(goal).unwrap_err().to_string();
        assert!(why.contains("needs a map"), "{why}");
        let path = [Pose2D::origin(), Pose2D::new(0.05, 0.0, 0.0)];
        assert!(world.navigator.follow_path(&path).is_err());
        assert!(world.navigator.smoothed(&path).is_err());
        assert!(world.navigator.way(Some(path[0]), &[goal]).is_err());
    }

    #[test]
    fn does_not_mind_if_the_localizer_changes_its_mind() {
        for (by, at) in [(2.0, 30), (-1.5, 60), (0.8, 70), (0.3, 80)] {
            for align_to_map in [false, true] {
                let mut world = by_hand(&[], &[[3.0, 0.0, 3.1, 4.0]], 1);
                let map = OccupancyMap {
                    width: W,
                    height: H,
                    resolution: RES,
                    origin: Point2D::new(0.0, 0.0),
                    cells: &[0; W * H],
                };
                let config = NavigatorConfig {
                    align_to_map,
                    ..world.navigator.config().clone()
                };
                world.navigator = Navigator::new(config, &map).unwrap();
                world.navigator.drive_by_hand(None, 0.5).unwrap();
                for k in 0..200 {
                    if k == at {
                        world.frame = Pose2D::new(by, -0.5 * by, 0.5 * by);
                    }
                    world.hold(0.5, 0.0, 0.05);
                }
                let gap = 3.0 - world.pose.x - RADIUS;
                assert!((0.0..0.12).contains(&gap), "{gap} after {by} at {at}");
                let before = world.pose;
                world.hold(0.0, 0.0, 0.5);
                world.hold(-0.5, 0.0, 2.0);
                assert!(world.pose.x < before.x - 0.6, "{:?}", world.pose);
            }
        }
    }

    #[test]
    fn keeps_out_of_zones_and_to_their_speed() {
        let mut world = World::new(&[], &[], 0);
        let area = |x: f64, to: f64| {
            [(x, 0.0), (to, 0.0), (to, 4.0), (x, 4.0)].map(|p| Point2D::new(p.0, p.1))
        };
        let mut zones = Zones::new();
        zones.add_keep_out_area(&area(4.0, 5.0)).unwrap();
        zones.add_slow_area(&area(2.0, 4.0), 0.2).unwrap();
        world.navigator.set_zones(zones).unwrap();
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world.hold(0.5, 0.0, 5.0);
        assert!(world.pose.x > 2.2 && world.speed.0 < 0.21);
        world.hold(0.5, 0.0, 15.0);
        assert!((3.7..4.0).contains(&world.pose.x), "{:?}", world.pose);
        let now = world.navigator.by_hand().unwrap().hindrance;
        assert!(matches!(now, Some(Hindrance::Zone { .. })), "{now:?}");
    }

    #[test]
    fn keeps_the_corners_of_a_long_robot_off() {
        let long = Footprint::rectangle(0.4, 0.4, 0.4).unwrap();
        let mut world = World::with_footprint(&[], &[[0.0, 2.6, 6.0, 2.7]], 0, Some(long));
        world.pose.y = 2.25;
        world.navigator.drive_by_hand(None, 0.5).unwrap();
        world.hold(0.0, 0.0, 0.3);
        // Along the wall is fine, turning is not.
        world.hold(0.0, 1.0, 6.0);
        assert!((0.2..1.57).contains(&world.pose.yaw), "{:?}", world.pose);
        assert!(world.navigator.by_hand().unwrap().hindrance.is_some());
        world.hold(0.0, -1.0, 1.0);
        world.pose = Pose2D::new(1.0, 2.2, 0.0);
        world.hold(0.4, 0.0, 4.0);
        assert!(world.pose.x > 2.2, "{:?}", world.pose);
    }
}
