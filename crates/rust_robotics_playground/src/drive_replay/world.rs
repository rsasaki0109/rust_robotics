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
/// Longest drive \[s\], in rooms of the usual size at the usual speed.
const LONGEST: f64 = 60.0;
const USUAL_SPEED: f64 = 0.5;
/// Width of the door \[m\].
const DOOR: f64 = 0.9;
/// What a robot needs on both sides of it together \[m\].
const BESIDE: f64 = 0.35;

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
        let mut case = Case::usual();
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
                case.boxes = vec![[3.95, 1.4, 4.25, 1.75], [4.85, 1.0, 5.15, 3.2]];
                case.config.footprint = Footprint::rectangle(0.45, 0.45, 0.5).ok();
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
    config: NavigatorConfig,
    /// How much larger the rooms are than those above.
    scale: f64,
    /// The laser is mounted turned by this, and nobody knows \[rad\].
    laser_yaw: f64,
    /// Added to the time of the scans \[s\].
    scan_shift: f64,
}

impl Case {
    fn usual() -> Self {
        Self {
            goal: Point2D::new(7.0, 3.2),
            boxes: vec![],
            zones: Zones::new(),
            config: NavigatorConfig::default(),
            scale: 1.0,
            laser_yaw: 0.0,
            scan_shift: 0.0,
        }
    }

    /// A robot with these settings, in rooms with a door that it fits through.
    pub fn of(config: NavigatorConfig, goal: Option<Point2D>, with_box: bool) -> Self {
        let half = match &config.footprint {
            Some(outline) => outline.inscribed_radius(),
            None => config.robot_radius,
        };
        let sizes = (2..).map(|n| 0.5 * f64::from(n));
        // A robot without a sensible size is refused later on.
        let needed = (2.0 * half + BESIDE).clamp(0.0, 100.0);
        let mut fitting = sizes.filter(|s| s * DOOR >= needed);
        let scale = fitting.next().unwrap_or(1.0);
        let usual = Self::usual();
        let boxes: &[[f64; 4]] = if with_box {
            &[[2.4, 1.2, 2.8, 1.7]]
        } else {
            &[]
        };
        Self {
            goal: goal.unwrap_or(Point2D::new(usual.goal.x * scale, usual.goal.y * scale)),
            boxes: boxes.iter().map(|b| b.map(|v| v * scale)).collect(),
            config,
            scale,
            ..usual
        }
    }

    /// Longest drive \[s\].
    fn longest(&self) -> f64 {
        LONGEST * self.scale * (USUAL_SPEED / self.config.controller.vx_max).max(1.0)
    }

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

fn hit(boxes: &[[f64; 4]], scale: f64, x: f64, y: f64) -> bool {
    let inside = |r: &[f64; 4], x, y| x >= r[0] && y >= r[1] && x < r[2] && y < r[3];
    WALLS.iter().any(|r| inside(r, x / scale, y / scale)) || boxes.iter().any(|r| inside(r, x, y))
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
        let config = case.config.clone();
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
                100 * i8::from(hit(&[], 1.0, x * RES, y * RES))
            })
            .collect();
        let mut navigator = navigator(&map(&cells, case.scale))?;
        if !case.zones.is_empty() {
            navigator.set_zones(case.zones.clone())?;
        }
        navigator.set_goal(Goal {
            position: case.goal,
            yaw: None,
        })?;
        Ok(Self {
            pose: Pose2D::new(case.scale, case.scale, 0.3),
            case,
            navigator,
            cells,
            beams,
            speed: (0.0, 0.0),
            step: 0,
            over: false,
        })
    }

    pub fn map(&self) -> OccupancyMap<'_> {
        map(&self.cells, self.case.scale)
    }

    /// The next update, `None` once the drive is over.
    pub fn step(&mut self) -> Option<(RobotState, NavigationUpdate)> {
        let dt = self.navigator.period();
        let time = self.step as f64 * dt;
        if self.over || time > self.case.longest() {
            return None;
        }
        let pose = self.pose;
        if self.step % 4 == 0 {
            let turn = std::f64::consts::TAU / f64::from(self.beams);
            let scale = self.case.scale;
            let (range, near) = (RANGE * scale, 0.02 * scale);
            let ranges: Vec<f64> = (0..self.beams)
                .map(|i| {
                    let yaw = pose.yaw + self.case.laser_yaw + f64::from(i) * turn;
                    let (sin, cos) = yaw.sin_cos();
                    let mut along = (1..(RANGE / 0.02) as usize).map(|n| near * n as f64);
                    let boxes = &self.case.boxes;
                    along
                        .find(|r| hit(boxes, scale, pose.x + r * cos, pose.y + r * sin))
                        .unwrap_or(f64::INFINITY)
                })
                .collect();
            let time = time + self.case.scan_shift;
            let limits = (0.05, range);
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

fn map(cells: &[i8], scale: f64) -> OccupancyMap<'_> {
    OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES * scale,
        origin: Point2D::new(0.0, 0.0),
        cells,
    }
}
