//! Paths in space and time, past obstacles whose motion is known.
//!
//! A path alone cannot say "wait here until it has come out of the doorway,
//! then go in behind it". [`plan_in_time`] searches a small part of a costmap
//! together with the time, step by step, in the spirit of the safe interval
//! path planning of Phillips and Likhachev (2011). Standing still is a move
//! like any other, so that the result also says where to wait and for how
//! long.

use rust_robotics_core::Point2D;

use super::{Costmap2D, INSCRIBED_INFLATED_OBSTACLE, NO_INFORMATION};

/// Parameters of [`plan_in_time`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimedPlannerConfig {
    /// Cells of the costmap along the side of a cell of the search.
    pub stride: usize,
    /// Time to get from one cell to the next, also diagonally \[s\].
    pub step: f64,
    /// How far ahead to look \[s\].
    pub horizon: f64,
    /// Radius of the robot \[m\].
    pub robot_radius: f64,
    /// Room to leave between the robot and moving obstacles \[m\].
    pub margin: f64,
    /// More room than that is better, up to this much \[m\].
    pub comfort: f64,
    /// As in [`CostmapPlannerConfig`](super::CostmapPlannerConfig).
    pub cost_penalty: f64,
    /// Length of detour worth a second \[m/s\].
    pub hurry: f64,
}

impl Default for TimedPlannerConfig {
    fn default() -> Self {
        Self {
            stride: 2,
            step: 0.3,
            horizon: 30.0,
            robot_radius: 0.22,
            margin: 0.08,
            comfort: 0.2,
            cost_penalty: 2.0,
            hurry: 0.3,
        }
    }
}

/// For so long the robot may be closer to moving obstacles than `margin`, in
/// case it is already \[s\].
const GRACE: f64 = 1.0;
/// Moves to the neighbours; the first is to stay.
const MOVES: [(i64, i64); 9] = [
    (0, 0),
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
];

/// The cheapest way from `start` to `goal` inside the box between `low` and
/// `high`, as one point for each `step`. `moving` gives the centres and radii
/// of the moving obstacles so many seconds from now. `None` if there is no
/// way within the horizon.
pub fn plan_in_time(
    config: &TimedPlannerConfig,
    map: &Costmap2D,
    (low, high): (Point2D, Point2D),
    start: Point2D,
    goal: Point2D,
    moving: impl Fn(f64) -> Vec<(Point2D, f64)>,
) -> Option<Vec<Point2D>> {
    let side = config.stride.max(1) as f64 * map.resolution();
    let size = |a: f64, b: f64| ((b - a) / side).ceil().max(1.0) as usize;
    let (nx, ny) = (size(low.x, high.x), size(low.y, high.y));
    let cell = |p: Point2D| {
        let (x, y) = (
            ((p.x - low.x) / side).floor(),
            ((p.y - low.y) / side).floor(),
        );
        let inside = x >= 0.0 && y >= 0.0 && x < nx as f64 && y < ny as f64;
        inside.then(|| y as usize * nx + x as usize)
    };
    let centre = |i: usize| {
        Point2D::new(
            low.x + ((i % nx) as f64 + 0.5) * side,
            low.y + ((i / nx) as f64 + 0.5) * side,
        )
    };
    let (first, last) = (cell(start)?, cell(goal)?);
    // What a metre costs in each cell, infinite in blocked ones.
    let price: Vec<f32> = (0..nx * ny)
        .map(|i| {
            let p = centre(i);
            let quarter = 0.25 * side;
            let corners = [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)];
            let cost = corners
                .iter()
                .map(|(a, b)| map.cost_at_world(p.x + a * quarter, p.y + b * quarter))
                .map(|c| c.unwrap_or(NO_INFORMATION))
                .max()
                .unwrap_or(NO_INFORMATION);
            if cost >= INSCRIBED_INFLATED_OBSTACLE {
                f32::INFINITY
            } else {
                (1.0 + config.cost_penalty * f64::from(cost) / 252.0) as f32
            }
        })
        .collect();
    if price[last].is_infinite() {
        return None;
    }
    let steps = (config.horizon / config.step).round() as usize;
    let waiting = (config.hurry * config.step) as f32;
    let mut cost = vec![f32::INFINITY; nx * ny];
    cost[first] = 0.0;
    // How each cell was reached at each step, as an index into `MOVES`.
    let mut came: Vec<Vec<u8>> = Vec::new();
    let mut best = (f32::INFINITY, 0);
    let mut touched = (first % nx, first / nx, first % nx, first / nx);
    for t in 1..=steps {
        let time = t as f64 * config.step;
        let discs = moving(time);
        let grace = if time <= GRACE { 0.1 } else { 0.0 };
        let mut next = vec![f32::INFINITY; nx * ny];
        let mut from = vec![0u8; nx * ny];
        touched = (
            touched.0.saturating_sub(1),
            touched.1.saturating_sub(1),
            (touched.2 + 1).min(nx - 1),
            (touched.3 + 1).min(ny - 1),
        );
        for y in touched.1..=touched.3 {
            for x in touched.0..=touched.2 {
                let i = y * nx + x;
                let mut least = (f32::INFINITY, 0u8);
                for (k, (dx, dy)) in MOVES.iter().enumerate() {
                    let (px, py) = (x as i64 - dx, y as i64 - dy);
                    if px < 0 || py < 0 || px >= nx as i64 || py >= ny as i64 {
                        continue;
                    }
                    let before = py as usize * nx + px as usize;
                    // Out of a blocked cell the robot may go anywhere.
                    let price = if price[i].is_finite() {
                        price[i]
                    } else if price[before].is_infinite() && time <= 2.0 * GRACE {
                        20.0
                    } else {
                        continue;
                    };
                    let length = match k {
                        0 => 0.0,
                        1..=4 => side,
                        _ => side * std::f64::consts::SQRT_2,
                    };
                    let total = cost[before] + length as f32 * price;
                    if total < least.0 {
                        least = (total, k as u8);
                    }
                }
                if least.0.is_infinite() {
                    continue;
                }
                let p = centre(i);
                let mut close = 0.0f64;
                for (q, radius) in &discs {
                    let room = (p.x - q.x).hypot(p.y - q.y) - radius - config.robot_radius;
                    if room < config.margin - grace {
                        close = f64::INFINITY;
                    } else if room < config.margin + config.comfort {
                        close += (config.margin + config.comfort - room) * config.step;
                    }
                }
                if close.is_finite() {
                    next[i] = least.0 + waiting + close as f32;
                    from[i] = least.1;
                }
            }
        }
        cost = next;
        came.push(from);
        if cost[last] < best.0 {
            best = (cost[last], t);
        }
        // Everything that is still under way costs more already.
        if best.0 < cost.iter().copied().fold(f32::INFINITY, f32::min) {
            break;
        }
    }
    if best.0.is_infinite() {
        return None;
    }
    let mut i = last;
    let mut path = vec![centre(last)];
    for from in came[..best.1].iter().rev() {
        let (dx, dy) = MOVES[usize::from(from[i])];
        i = ((i / nx) as i64 - dy) as usize * nx + ((i % nx) as i64 - dx) as usize;
        path.push(centre(i));
    }
    path.reverse();
    Some(path)
}

#[cfg(test)]
mod tests {
    use super::super::LETHAL_OBSTACLE;
    use super::*;

    /// A wall at x = 2 m with a doorway from y = 1.5 to 2.5 m, for a robot
    /// of 0.22 m.
    fn doorway() -> Costmap2D {
        let mut map = Costmap2D::new(80, 80, 0.05, 0.0, 0.0, 0).unwrap();
        for y in (0..80).filter(|y| !(30..50).contains(y)) {
            map.set_cost(40, y, LETHAL_OBSTACLE);
        }
        for y in 0..80 {
            for x in 0..80 {
                let near = (0..80)
                    .filter(|w| !(30..50).contains(w))
                    .any(|w| (x as f64 - 40.0).hypot(y as f64 - w as f64) * 0.05 <= 0.22);
                if near && map.cost(x, y) != LETHAL_OBSTACLE {
                    map.set_cost(x, y, INSCRIBED_INFLATED_OBSTACLE);
                }
            }
        }
        map
    }

    const BOX: (Point2D, Point2D) = (Point2D { x: 0.0, y: 0.0 }, Point2D { x: 4.0, y: 4.0 });

    fn plan(moving: impl Fn(f64) -> Vec<(Point2D, f64)>) -> Option<Vec<Point2D>> {
        let config = TimedPlannerConfig::default();
        let (start, goal) = (Point2D::new(1.0, 2.0), Point2D::new(3.0, 3.0));
        plan_in_time(&config, &doorway(), BOX, start, goal, moving)
    }

    #[test]
    fn goes_straight_through_a_free_doorway() {
        let path = plan(|_| Vec::new()).unwrap();
        assert!(path.len() < 25, "{path:?}");
        assert!(path.windows(2).all(|w| w[0] != w[1]));
    }

    #[test]
    fn waits_for_what_comes_through_the_doorway() {
        // In the doorway until 8 s, then off to the right and down.
        let post = |t: f64| Point2D::new(2.0 + 0.4 * (t - 8.0).max(0.0), 2.0);
        let path = plan(|t| vec![(post(t), 0.125)]).unwrap();
        for (k, p) in path.iter().enumerate().skip(4) {
            let q = post(0.3 * k as f64);
            let room = (p.x - q.x).hypot(p.y - q.y) - 0.125 - 0.22;
            assert!(room > 0.079, "{room} at step {k}");
        }
        let through = path.iter().position(|p| p.x > 2.0).unwrap();
        assert!((27..40).contains(&through), "{through}");
    }

    #[test]
    fn finds_nothing_when_the_doorway_stays_blocked() {
        assert!(plan(|_| vec![(Point2D::new(2.0, 2.0), 0.3)]).is_none());
    }
}
