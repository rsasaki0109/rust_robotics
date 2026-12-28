use rust_robotics_core::{normalize_angle, Point2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{Costmap2D, LETHAL_OBSTACLE, NO_INFORMATION};
use super::footprint::Footprint;

/// Number of headings a [`HeadingMask`] tells apart, from the x axis on to the
/// left.
pub const HEADINGS: usize = 64;

/// For every cell of a costmap the headings with which a robot that is not
/// round would touch an obstacle there.
///
/// Costs say how far the centre of a robot is from obstacles, which is all
/// there is to know about a round one. A long one fits through a door straight
/// on, but not at an angle. Here each cell has one bit per heading, so that a
/// planner or controller finds out with one look. As with inflation, distances
/// are measured between the centres of cells.
#[derive(Debug, Clone)]
pub struct HeadingMask {
    /// Offsets from an obstacle to a robot that touches it or comes close, and
    /// the headings with which it does.
    stencil: Vec<(i32, i32, u64, u64)>,
    resolution: f64,
    width: usize,
    blocked: Vec<u64>,
    close: Vec<u64>,
}

impl HeadingMask {
    /// For costmaps of this `resolution`. Obstacles within `margin` \[m\] of the
    /// robot are close. Fails if either is out of range.
    pub fn new(footprint: &Footprint, margin: f64, resolution: f64) -> RoboticsResult<Self> {
        let reach = footprint.circumscribed_radius() + margin;
        let cells = reach / resolution;
        if !(resolution.is_finite() && resolution > 0.0 && margin >= 0.0 && cells < 1000.0) {
            return Err(RoboticsError::InvalidParameter(
                "resolution and margin of a heading mask are out of range".to_string(),
            ));
        }
        let cells = cells.ceil() as i32;
        let mut stencil = Vec::new();
        for (dx, dy) in (-cells..=cells).flat_map(|x| (-cells..=cells).map(move |y| (x, y))) {
            let (x, y) = (f64::from(dx) * resolution, f64::from(dy) * resolution);
            let (mut blocked, mut close) = (0, 0);
            for k in 0..HEADINGS {
                // The obstacle as seen by the robot.
                let (sin, cos) = Self::angle(k).sin_cos();
                let gap =
                    footprint.distance(Point2D::new(-(cos * x + sin * y), -(cos * y - sin * x)));
                blocked |= u64::from(gap <= 0.0) << k;
                close |= u64::from(gap <= margin) << k;
            }
            if close != 0 {
                stencil.push((dx, dy, blocked, close));
            }
        }
        Ok(Self {
            stencil,
            resolution,
            width: 0,
            blocked: Vec::new(),
            close: Vec::new(),
        })
    }

    /// Bit of the heading nearest to `yaw` \[rad\].
    pub fn index(yaw: f64) -> usize {
        let step = std::f64::consts::TAU / HEADINGS as f64;
        ((yaw / step).round() as i64).rem_euclid(HEADINGS as i64) as usize
    }

    /// The heading of a bit \[rad\].
    pub fn angle(index: usize) -> f64 {
        std::f64::consts::TAU / HEADINGS as f64 * index as f64
    }

    /// The bits a robot goes through that turns from one heading to another, the
    /// short way round or to the left or right as told by the sign of `side`.
    pub fn sweep(from: f64, to: f64, side: f64) -> u64 {
        let (a, b) = (Self::index(from), Self::index(to));
        let left = (b + HEADINGS - a) % HEADINGS;
        let goes_left = if side == 0.0 {
            left <= HEADINGS / 2
        } else {
            side > 0.0
        };
        let (start, count) = if goes_left {
            (a, left)
        } else {
            (b, (HEADINGS - left) % HEADINGS)
        };
        (0..=count).fold(0, |bits, k| bits | 1 << ((start + k) % HEADINGS))
    }

    /// Work it out for this costmap. Lethal cells are obstacles, unknown ones if
    /// `unknown` is set, and those that `also` names by their index.
    pub fn update(&mut self, map: &Costmap2D, unknown: bool, also: impl Fn(usize) -> bool) {
        let (width, height) = (map.width(), map.height());
        self.width = width;
        for bits in [&mut self.blocked, &mut self.close] {
            bits.clear();
            bits.resize(width * height, 0);
        }
        let data = map.data();
        let obstacle = |c: usize| {
            data[c] == LETHAL_OBSTACLE || (unknown && data[c] == NO_INFORMATION) || also(c)
        };
        for cell in (0..data.len()).filter(|&c| obstacle(c)) {
            let (x, y) = (cell % width, cell / width);
            // The robot cannot get to the inside of a wall but through its side.
            let inside = x > 0
                && y > 0
                && x + 1 < width
                && y + 1 < height
                && [cell - 1, cell + 1, cell - width, cell + width]
                    .into_iter()
                    .all(obstacle);
            if inside {
                self.blocked[cell] = u64::MAX;
                self.close[cell] = u64::MAX;
                continue;
            }
            for &(dx, dy, blocked, close) in &self.stencil {
                let (x, y) = (x as i32 + dx, y as i32 + dy);
                if x >= 0 && y >= 0 && (x as usize) < width && (y as usize) < height {
                    let at = y as usize * width + x as usize;
                    self.blocked[at] |= blocked;
                    self.close[at] |= close;
                }
            }
        }
    }

    /// Whether the robot could stand in a cell with this heading. Off the
    /// costmap it could not.
    pub fn is_free(&self, cell: usize, yaw: f64) -> bool {
        let bits = self.blocked.get(cell);
        bits.is_some_and(|b| b >> Self::index(yaw) & 1 == 0)
    }

    /// Which way the robot can turn on the spot in a cell from one heading to
    /// another: 1 for left, -1 for right. The shorter one if both are free.
    pub fn turn(&self, cell: usize, from: f64, to: f64) -> Option<f64> {
        let bits = *self.blocked.get(cell)?;
        let short = if normalize_angle(to - from) < 0.0 {
            -1.0
        } else {
            1.0
        };
        let free = |side: f64| bits & Self::sweep(from, to, side) == 0;
        // Nearly there it must not go all the way round.
        let near = Self::index(from) == Self::index(to);
        if near {
            return (bits >> Self::index(to) & 1 == 0).then_some(short);
        }
        [short, -short].into_iter().find(|&s| free(s))
    }

    /// Say that the robot cannot stand on a cell at these headings either (bit
    /// `k` for [`angle`](Self::angle)`(k)`), until the next update.
    pub fn block(&mut self, cell: usize, headings: u64) {
        if let Some(bits) = self.blocked.get_mut(cell) {
            *bits |= headings;
        }
    }

    /// Cells per row of the last costmap.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Side of a cell \[m\].
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    /// Headings that touch an obstacle, cell by cell.
    pub fn blocked(&self) -> &[u64] {
        &self.blocked
    }

    /// Headings that touch one or come within the margin.
    pub fn close(&self) -> &[u64] {
        &self.close
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    #[test]
    fn long_robots_fit_through_a_door_straight_on_only() {
        // A wall with a door 0.7 m wide.
        let mut map = Costmap2D::new(60, 60, 0.05, 0.0, 0.0, 0).unwrap();
        for y in (0..60).filter(|y| !(23..37).contains(y)) {
            map.set_cost(30, y, LETHAL_OBSTACLE);
            map.set_cost(31, y, LETHAL_OBSTACLE);
        }
        let shape = Footprint::rectangle(0.45, 0.45, 0.5).unwrap();
        let mut mask = HeadingMask::new(&shape, 0.05, 0.05).unwrap();
        mask.update(&map, false, |_| false);
        let door = 30 * 60 + 30;
        let bit = |yaw: f64| 1u64 << HeadingMask::index(yaw);
        for yaw in [0.0, PI, 0.1] {
            assert_eq!(mask.blocked()[door] & bit(yaw), 0, "{yaw}");
        }
        for yaw in [FRAC_PI_2, FRAC_PI_4, -FRAC_PI_4] {
            assert_ne!(mask.blocked()[door] & bit(yaw), 0, "{yaw}");
        }
        // Far away nothing matters.
        assert_eq!(mask.close()[30 * 60 + 5], 0);
        // An obstacle that only the caller knows of.
        mask.update(&map, false, |c| c == 30 * 60 + 5);
        assert_eq!(mask.blocked()[30 * 60 + 5], u64::MAX);
    }

    #[test]
    fn sweeps_go_the_way_told() {
        assert_eq!(HeadingMask::sweep(0.0, 0.0, 0.0), 1);
        let quarter = HeadingMask::sweep(0.0, FRAC_PI_2, 0.0);
        assert_eq!(quarter, (1 << 17) - 1);
        assert_eq!(quarter, HeadingMask::sweep(FRAC_PI_2, 0.0, -1.0));
        let round = HeadingMask::sweep(0.0, FRAC_PI_2, -1.0);
        assert_eq!(round | quarter, u64::MAX);
        assert_eq!((round & quarter).count_ones(), 2);
        assert_eq!(HeadingMask::index(-0.01), 0);
        assert_eq!(HeadingMask::index(-FRAC_PI_2), 48);
    }
}
