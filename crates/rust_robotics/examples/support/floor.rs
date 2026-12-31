//! Made-up floors, a laser scanner and a base whose odometry is not exact, for
//! examples and tests that start without a map.

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{NavigationUpdate, RobotState, Scan};

/// Rectangle `[x0, y0, x1, y1]` \[m\].
pub type Block = [f64; 4];

/// Numbers that look random, always the same.
pub struct Dice(u64);

#[allow(dead_code)]
impl Dice {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15))
    }

    /// From 0 to 1.
    pub fn even(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.even()
    }

    /// With a standard deviation of 1.
    pub fn bell(&mut self) -> f64 {
        (0..12).map(|_| self.even()).sum::<f64>() - 6.0
    }
}

const CELL: f64 = 0.05;

/// Walls as a grid of 5 cm.
pub struct Floor {
    pub size: [f64; 2],
    /// Fronts of the desks and cupboards.
    #[allow(dead_code)]
    pub desks: Vec<Point2D>,
    cells: Vec<bool>,
    width: usize,
}

#[allow(dead_code)]
impl Floor {
    pub fn new(size: [f64; 2], mut blocks: Vec<Block>) -> Self {
        let [w, h] = size;
        let t = 0.15;
        blocks.extend([
            [0.0, 0.0, w, t],
            [0.0, h - t, w, h],
            [0.0, 0.0, t, h],
            [w - t, 0.0, w, h],
        ]);
        let width = (w / CELL).round() as usize;
        let height = (h / CELL).round() as usize;
        let inside = |b: &Block, x: f64, y: f64| x >= b[0] && y >= b[1] && x < b[2] && y < b[3];
        let cells = (0..width * height)
            .map(|k| {
                let at = |k: usize| (k as f64 + 0.5) * CELL;
                blocks
                    .iter()
                    .any(|b| inside(b, at(k % width), at(k / width)))
            })
            .collect();
        Self {
            size,
            desks: Vec::new(),
            cells,
            width,
        }
    }

    /// Rooms on both sides of a corridor that goes round a block of two rows of
    /// `rooms` rooms, with furniture. Also where a robot may start.
    pub fn office(seed: u64, rooms: usize) -> (Self, Pose2D) {
        Self::office_later(seed, rooms, None)
    }

    /// The same office after the furniture was put elsewhere, in one way or another.
    pub fn office_later(seed: u64, rooms: usize, moved: Option<u64>) -> (Self, Pose2D) {
        let mut dice = Dice::new(seed);
        let mut movers = moved.map(|m| Dice::new(seed ^ (m + 1) << 20));
        // Rows of rooms: below, two in the middle, above. Corridors between.
        let (deep, hall) = (4.5, 1.8);
        let wide = 4.5;
        let w = rooms as f64 * wide + 2.0 * hall;
        let ys = [0.0, deep + hall, 2.0 * deep + hall, 3.0 * deep + 2.0 * hall];
        let h = 4.0 * deep + 2.0 * hall;
        let t = 0.15;
        let (mut blocks, mut desks) = (Vec::new(), Vec::new());
        // Which side the door is on: +1 above, -1 below.
        for (row, (&y, side)) in ys.iter().zip([1.0, -1.0, 1.0, -1.0]).enumerate() {
            let wall = if side > 0.0 { y + deep } else { y };
            let (from, to) = match row {
                1 | 2 => (hall, w - hall),
                _ => (0.0, w),
            };
            let n = ((to - from) / wide).round().max(1.0);
            let step = (to - from) / n;
            for k in 0..n as usize {
                let (a, b) = (from + k as f64 * step, from + (k + 1) as f64 * step);
                let gap = dice.between(0.9, 1.2);
                let door = dice.between(a + 0.4, b - 0.4 - gap);
                blocks.push([a, wall - t / 2.0, door, wall + t / 2.0]);
                blocks.push([door + gap, wall - t / 2.0, b, wall + t / 2.0]);
                if k > 0 {
                    blocks.push([a - t / 2.0, y, a + t / 2.0, y + deep]);
                }
                // A desk or cupboard away from the door.
                let far = if side > 0.0 { y + 0.8 } else { y + deep - 1.6 };
                let mut x = dice.between(a + 0.9, b - 2.1);
                let mut long = dice.between(0.6, 1.2);
                if let Some(movers) = &mut movers {
                    x = movers.between(a + 0.9, b - 2.1);
                    long = movers.between(0.6, 1.2);
                }
                blocks.push([x, far, x + long, far + 0.7]);
                let front = if side > 0.0 { far + 0.6 } else { far + 0.1 };
                desks.push(Point2D::new(x + 0.5 * long, front));
            }
            if row == 1 || row == 2 {
                blocks.push([from - t / 2.0, y, from + t / 2.0, y + deep]);
                blocks.push([to - t / 2.0, y, to + t / 2.0, y + deep]);
            }
        }
        // The wall between the two rows in the middle.
        let y = 2.0 * deep + hall;
        blocks.push([hall, y - t / 2.0, w - hall, y + t / 2.0]);
        let start = Pose2D::new(hall + 1.0, deep + 0.5 * hall, 0.0);
        let floor = Self {
            desks,
            ..Self::new([w, h], blocks)
        };
        (floor, start)
    }

    /// The cells of a map of it, and how many in each row and column.
    pub fn map(&self) -> (Vec<i8>, usize, usize) {
        let cells = self.cells.iter().map(|wall| if *wall { 100 } else { 0 });
        (cells.collect(), self.width, self.cells.len() / self.width)
    }

    pub fn is_wall(&self, x: f64, y: f64) -> bool {
        if x < 0.0 || y < 0.0 {
            return true;
        }
        let k = (y / CELL) as usize * self.width + (x / CELL) as usize;
        x >= self.size[0] || self.cells.get(k).copied().unwrap_or(true)
    }

    /// Whether a robot of this radius touches nothing there.
    pub fn is_free(&self, p: Point2D, radius: f64) -> bool {
        let reach = (radius / CELL).ceil() as i32;
        (-reach..=reach).all(|i| {
            (-reach..=reach).all(|j| {
                let (dx, dy) = (f64::from(i) * CELL, f64::from(j) * CELL);
                dx.hypot(dy) > radius || !self.is_wall(p.x + dx, p.y + dy)
            })
        })
    }

    /// Ranges to walls and to round `others`, in 360 directions.
    pub fn ranges(&self, from: Pose2D, others: &[(Point2D, f64)], range: f64) -> Vec<f64> {
        let one = |k: i32| {
            let (sin, cos) = (from.yaw + f64::from(k).to_radians()).sin_cos();
            let mut r = 0.05;
            while r < range && !self.is_wall(from.x + r * cos, from.y + r * sin) {
                r += 0.02;
            }
            for (p, radius) in others {
                let (dx, dy) = (p.x - from.x, p.y - from.y);
                let along = dx * cos + dy * sin;
                let aside = (dy * cos - dx * sin).abs();
                if along > 0.0 && aside < *radius {
                    r = r.min(along - (radius * radius - aside * aside).sqrt());
                }
            }
            if r < range {
                r
            } else {
                f64::INFINITY
            }
        };
        (-180..180).map(one).collect()
    }
}

/// A robot on a floor that does not know where it is, only how its wheels turned.
pub struct Base {
    pub truth: Pose2D,
    pub odometry: Pose2D,
    pub speed: (f64, f64),
    pub time: f64,
    /// Share by which distances and turns are measured wrong.
    wrong: (f64, f64),
    /// Something else tells where it is, to a few centimetres.
    localized: bool,
    dice: Dice,
}

#[allow(dead_code)]
impl Base {
    pub fn new(at: Pose2D, seed: u64) -> Self {
        let mut dice = Dice::new(seed ^ 0xBA5E);
        Self {
            truth: at,
            odometry: Pose2D::origin(),
            speed: (0.0, 0.0),
            time: 0.0,
            wrong: (0.02 * dice.bell(), 0.02 * dice.bell()),
            localized: false,
            dice,
        }
    }

    /// It is told where it is on the map, to about 2 cm, instead of counting its way
    /// from where it was at first.
    pub fn localized(mut self) -> Self {
        self.localized = true;
        self.odometry = self.truth;
        self
    }

    pub fn state(&self) -> RobotState {
        RobotState {
            pose: self.odometry,
            linear: self.speed.0,
            angular: self.speed.1,
            time: self.time,
        }
    }

    /// What the scanner measures in 360 directions from the back on, with a noise of 1 cm.
    pub fn ranges(&mut self, floor: &Floor, others: &[(Point2D, f64)], range: f64) -> Vec<f64> {
        let mut ranges = floor.ranges(self.truth, others, range);
        for r in &mut ranges {
            *r += 0.01 * self.dice.bell();
        }
        ranges
    }

    /// A scan with a noise of 1 cm.
    pub fn scan(&mut self, floor: &Floor, others: &[(Point2D, f64)], range: f64) -> Scan {
        let ranges = self.ranges(floor, others, range);
        let step = 1f64.to_radians();
        Scan::from_ranges(
            self.odometry,
            self.time,
            -std::f64::consts::PI,
            step,
            &ranges,
            (0.02, range),
        )
    }

    /// Do as told for `dt`. Returns how far it went.
    pub fn step(&mut self, told: &NavigationUpdate, dt: f64) -> f64 {
        let (v, w) = self.speed;
        let v = v + (told.linear - v).clamp(-2.5 * dt, 2.5 * dt);
        let w = w + (told.angular - w).clamp(-3.2 * dt, 3.2 * dt);
        self.speed = (v, w);
        self.truth = unicycle_step(self.truth, v, w, dt);
        // Slip grows with the way.
        let slip = 0.03 * (v.abs() * dt).sqrt() * 0.3 * self.dice.bell();
        let turn = (0.01 * (w.abs() * dt).sqrt() + 0.01 * (v.abs() * dt).sqrt()) * self.dice.bell();
        self.odometry = unicycle_step(
            self.odometry,
            v * (1.0 + self.wrong.0) + slip / dt * 0.1,
            w * (1.0 + self.wrong.1) + turn / dt * 0.3,
            dt,
        );
        if self.localized {
            let mut off = || 0.02 * self.dice.bell();
            self.odometry = Pose2D::new(self.truth.x + off(), self.truth.y + off(), self.truth.yaw);
        }
        self.time += dt;
        v.abs() * dt
    }
}
