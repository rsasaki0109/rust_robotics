//! Drives that fail, made here instead of recorded: two rooms with a door, a
//! robot that does as told, and one thing wrong. Also in the example
//! `headless_navigator_explain`.

use rust_robotics::navigation::explain::Fix;
use rust_robotics::navigation::record::Recorder;
use rust_robotics::navigation::zones::Zones;
use rust_robotics::navigation::{
    Footprint, Goal, NavigationStatus, NavigationUpdate, Navigator, NavigatorConfig, OccupancyMap,
    RobotState, Scan,
};
use rust_robotics_control::regulated_pure_pursuit::unicycle_step;
use rust_robotics_core::{normalize_angle, Point2D, Pose2D, RoboticsResult};

const RES: f64 = 0.05;
const WIDTH: usize = 160; // 8 m
const HEIGHT: usize = 80; // 4 m
const RANGE: f64 = 6.0;
/// Longest drive \[s\].
const LONGEST: f64 = 60.0;

/// Two rooms with one door, a shelf and a cupboard: `[x0, y0, x1, y1]`.
const WALLS: [[f64; 4]; 8] = [
    [0.0, 0.0, 8.0, 0.1],
    [0.0, 3.9, 8.0, 4.0],
    [0.0, 0.0, 0.1, 4.0],
    [7.9, 0.0, 8.0, 4.0],
    [4.0, 0.0, 4.2, 1.5],
    [4.0, 2.4, 4.2, 4.0],
    [5.6, 1.4, 6.6, 2.4],
    [0.1, 3.3, 1.4, 3.9],
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sample {
    Door,
    Cupboard,
    Zone,
    Laser,
    Clock,
    Long,
}

impl Sample {
    pub const ALL: [Self; 6] = [
        Self::Door,
        Self::Cupboard,
        Self::Zone,
        Self::Laser,
        Self::Clock,
        Self::Long,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Door => "Box in the only door",
            Self::Cupboard => "Goal in a cupboard",
            Self::Zone => "Zone to keep out of",
            Self::Laser => "Laser mounted backwards",
            Self::Clock => "Laser with another clock",
            Self::Long => "Long robot, tight bend",
        }
    }

    pub fn slug(self) -> &'static str {
        match self {
            Self::Door => "door",
            Self::Cupboard => "cupboard",
            Self::Zone => "zone",
            Self::Laser => "laser",
            Self::Clock => "clock",
            Self::Long => "long",
        }
    }

    pub fn from_slug(slug: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|s| s.slug() == slug)
    }

    pub fn case(self) -> Case {
        let mut case = Case {
            goal: Point2D::new(7.0, 3.2),
            boxes: vec![],
            zones: Zones::new(),
            footprint: None,
            laser_yaw: 0.0,
            scan_shift: 0.0,
        };
        match self {
            Self::Door => case.boxes = vec![[3.9, 1.6, 4.3, 2.3]],
            Self::Cupboard => case.goal = Point2D::new(5.9, 2.1),
            Self::Zone => {
                let area = |x0: f64, x1: f64| {
                    [(x0, 0.1), (x1, 0.1), (x1, 3.9), (x0, 3.9)].map(|(x, y)| Point2D::new(x, y))
                };
                // Neither can fail, with these corners.
                let _ = case.zones.add_keep_out_area(&area(2.8, 3.4));
                let _ = case.zones.add_slow_area(&area(4.8, 6.4), 0.2);
            }
            Self::Laser => case.laser_yaw = std::f64::consts::PI,
            Self::Clock => case.scan_shift = -4.2,
            Self::Long => {
                // Wide enough for it, but not to turn from one into the other.
                case.boxes = vec![[3.95, 1.4, 4.25, 1.8], [4.85, 1.0, 5.15, 3.2]];
                case.footprint = Footprint::rectangle(0.45, 0.45, 0.5).ok();
            }
        }
        case
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Case {
    goal: Point2D,
    /// Not on the map.
    boxes: Vec<[f64; 4]>,
    zones: Zones,
    /// Of a robot that is not round.
    footprint: Option<Footprint>,
    /// The laser is mounted turned by this, and nobody knows \[rad\].
    laser_yaw: f64,
    /// Added to the time of the scans \[s\].
    scan_shift: f64,
}

impl Case {
    /// Whether this can be done here.
    pub fn can_try(&self, fix: &Fix) -> bool {
        self.with(fix).is_some()
    }

    /// The world after somebody has done this.
    pub fn with(&self, fix: &Fix) -> Option<Self> {
        let mut case = self.clone();
        match fix {
            Fix::MoveGoal(p) => case.goal = *p,
            Fix::Clear(places) => {
                // What stands there is taken away, if it can be.
                let near = |b: &[f64; 4], p: &Point2D| {
                    let (x, y) = (p.x.clamp(b[0], b[2]), p.y.clamp(b[1], b[3]));
                    (x - p.x).hypot(y - p.y) < 0.15
                };
                case.boxes.retain(|b| !places.iter().any(|p| near(b, p)));
            }
            Fix::OpenZones(places) => {
                for p in places {
                    case.zones.open_nearest(*p);
                }
            }
            Fix::TurnSensor { by, .. } => case.laser_yaw = normalize_angle(case.laser_yaw - by),
            Fix::ShiftScanTimes(by) => case.scan_shift += by,
            _ => return None,
        }
        (case != *self).then_some(case)
    }
}

fn hit(boxes: &[[f64; 4]], x: f64, y: f64) -> bool {
    let inside = |r: &[f64; 4]| x >= r[0] && y >= r[1] && x < r[2] && y < r[3];
    WALLS.iter().chain(boxes).any(inside)
}

pub struct World {
    pub case: Case,
    pub navigator: Recorder<Box<dyn std::io::Write>>,
    cells: Vec<i8>,
    beams: u32,
    pose: Pose2D,
    speed: (f64, f64),
    step: usize,
    over: bool,
}

impl World {
    pub fn new(case: Case) -> RoboticsResult<Self> {
        let config = NavigatorConfig {
            footprint: case.footprint.clone(),
            ..NavigatorConfig::default()
        };
        Self::with(case, 180, |map| {
            let navigator = Navigator::new(config, map)?;
            Ok(Recorder::off(navigator))
        })
    }

    pub fn with(
        case: Case,
        beams: u32,
        navigator: impl FnOnce(&OccupancyMap<'_>) -> RoboticsResult<Recorder<Box<dyn std::io::Write>>>,
    ) -> RoboticsResult<Self> {
        let cells: Vec<i8> = (0..WIDTH * HEIGHT)
            .map(|i| {
                let (x, y) = ((i % WIDTH) as f64 + 0.5, (i / WIDTH) as f64 + 0.5);
                100 * i8::from(hit(&[], x * RES, y * RES))
            })
            .collect();
        let mut navigator = navigator(&map(&cells))?;
        if !case.zones.is_empty() {
            navigator.set_zones(case.zones.clone())?;
        }
        navigator.set_goal(Goal {
            position: case.goal,
            yaw: None,
        })?;
        Ok(Self {
            case,
            navigator,
            cells,
            beams,
            pose: Pose2D::new(1.0, 1.0, 0.3),
            speed: (0.0, 0.0),
            step: 0,
            over: false,
        })
    }

    pub fn map(&self) -> OccupancyMap<'_> {
        map(&self.cells)
    }

    /// The next update, `None` once the drive is over.
    pub fn step(&mut self) -> Option<(RobotState, NavigationUpdate)> {
        let dt = self.navigator.period();
        let time = self.step as f64 * dt;
        if self.over || time > LONGEST {
            return None;
        }
        let pose = self.pose;
        if self.step % 4 == 0 {
            let turn = std::f64::consts::TAU / f64::from(self.beams);
            let ranges: Vec<f64> = (0..self.beams)
                .map(|i| {
                    let yaw = pose.yaw + self.case.laser_yaw + f64::from(i) * turn;
                    let (sin, cos) = yaw.sin_cos();
                    let mut along = (1..(RANGE / 0.02) as usize).map(|n| 0.02 * n as f64);
                    let boxes = &self.case.boxes;
                    along
                        .find(|r| hit(boxes, pose.x + r * cos, pose.y + r * sin))
                        .unwrap_or(f64::INFINITY)
                })
                .collect();
            let time = time + self.case.scan_shift;
            let limits = (0.05, RANGE);
            let scan = Scan::from_ranges(pose, time, 0.0, turn, &ranges, limits);
            self.navigator.observe_scan(&scan);
        }
        let state = RobotState {
            pose,
            linear: self.speed.0,
            angular: self.speed.1,
            time,
        };
        let update = self.navigator.update(&state);
        self.over = matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        );
        self.speed = (update.linear, update.angular);
        self.pose = unicycle_step(pose, update.linear, update.angular, dt);
        self.step += 1;
        Some((state, update))
    }
}

fn map(cells: &[i8]) -> OccupancyMap<'_> {
    OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells,
    }
}
