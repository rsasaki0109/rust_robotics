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
        let occupancy: Vec<i8> = cells(known).iter().map(|&o| 100 * i8::from(o)).collect();
        let config = NavigatorConfig {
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
        }
    }

    fn occupied(&self, x: f64, y: f64) -> bool {
        self.cells[(y / RES) as usize * W + (x / RES) as usize] || self.to_post(x, y) < 0.0
    }

    fn to_post(&self, x: f64, y: f64) -> f64 {
        let post = self.post.map(|at| at(self.step as f64 * 0.05));
        post.map_or(f64::INFINITY, |p| (p.x - x).hypot(p.y - y) - 0.1)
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
        Scan::from_ranges(self.pose, time, 0.0, 0.0349, &ranges, (0.02, 3.5))
    }

    fn tick(&mut self) -> NavigationUpdate {
        if self.scanning && self.step % 4 == 0 {
            let scan = self.scan();
            self.navigator.observe_scan(&scan);
        }
        let update = self.navigator.update(&RobotState {
            pose: self.pose,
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
            self.cells[i] && (x * RES - self.pose.x).hypot(y * RES - self.pose.y) < RADIUS - 0.02
        });
        assert!(!touching, "collision at {:?}", self.pose);
        let room = self.to_post(self.pose.x, self.pose.y) - RADIUS;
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
        let boxed = (30.0..30.4).contains(&x) && y < 1.6;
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
