//! Paths in space and time, past obstacles whose motion is known.
//!
//! A path alone cannot say "wait here until it has come out of the doorway,
//! then go in behind it". [`plan_in_time`] searches a small part of a costmap
//! together with the time, step by step, in the spirit of the safe interval
//! path planning of Phillips and Likhachev (2011). Standing still is a move
//! like any other, so that the result also says where to wait and for how
//! long. So is turning, which takes a robot with two wheels longer than what
//! moves may leave it.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

use rust_robotics_core::{Point2D, Pose2D};

use super::{Costmap2D, INSCRIBED_INFLATED_OBSTACLE, NO_INFORMATION};

/// Parameters of [`plan_in_time`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimedPlannerConfig {
    /// Cells of the costmap along the side of a cell of the search.
    pub stride: usize,
    /// Speed of the robot \[m/s\].
    pub speed: f64,
    /// Yaw rate of the robot, on the spot and in curves \[rad/s\].
    pub yaw_rate: f64,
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
    /// Length of detour worth not having to turn by a radian \[m\].
    pub turn_penalty: f64,
    /// How much more a metre costs that leads away from the way before.
    pub change_penalty: f64,
}

impl Default for TimedPlannerConfig {
    fn default() -> Self {
        Self {
            stride: 2,
            speed: 0.4,
            yaw_rate: 1.2,
            horizon: 30.0,
            robot_radius: 0.22,
            margin: 0.08,
            comfort: 0.2,
            cost_penalty: 2.0,
            hurry: 0.3,
            turn_penalty: 0.1,
            change_penalty: 1.0,
        }
    }
}

/// For so long the robot may be closer to moving obstacles than `margin`, in
/// case it is already \[s\].
const GRACE: f64 = 1.0;
/// Places this close to the way before are on it \[m\].
const SAME_WAY: f64 = 0.35;
/// Directions the robot may face, 45° apart from the x axis on.
const HEADINGS: usize = 8;
/// The neighbour in each of them.
const AHEAD: [(i64, i64); HEADINGS] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

/// Something the robot can do: how far it comes, in cells, the turn to the
/// left it makes, in steps of 45°, and the time that takes, in steps.
#[derive(Clone, Copy)]
struct Move {
    by: (i64, i64),
    turn: i64,
    steps: usize,
    length: f64,
}

/// What can be done when facing each way: stay, turn, go straight on, and go
/// on in a curve. `step` is the time of a step.
fn moves(config: &TimedPlannerConfig, side: f64, step: f64) -> Vec<[Move; 6]> {
    let steps = |time: f64| ((time / step).round() as usize).max(1);
    let eighth = std::f64::consts::FRAC_PI_4 / config.yaw_rate;
    (0..HEADINGS)
        .map(|h| {
            let (x, y) = AHEAD[h];
            let on = side * (x as f64).hypot(y as f64);
            let spot = |turn, steps| Move {
                by: (0, 0),
                turn,
                steps,
                length: 0.0,
            };
            // A cell this way and one the next.
            let curve = |turn: i64| {
                let (u, v) = AHEAD[turned(h, turn)];
                let by = (x + u, y + v);
                let length = side * (by.0 as f64).hypot(by.1 as f64);
                Move {
                    by,
                    turn,
                    steps: steps((length / config.speed).max(eighth)),
                    length,
                }
            };
            [
                spot(0, 1),
                spot(1, steps(eighth)),
                spot(-1, steps(eighth)),
                Move {
                    by: (x, y),
                    turn: 0,
                    steps: steps(on / config.speed),
                    length: on,
                },
                curve(1),
                curve(-1),
            ]
        })
        .collect()
}

fn turned(heading: usize, by: i64) -> usize {
    (heading as i64 + by).rem_euclid(HEADINGS as i64) as usize
}

/// From each cell the least cost to `goal` and the least time, in steps, if
/// nothing moved. For blocked cells, which the robot may leave, that is not
/// known: 0.
fn least_costs(
    config: &TimedPlannerConfig,
    side: f64,
    price: &[f32],
    nx: usize,
    goal: usize,
) -> Vec<(f32, f32)> {
    let search = |by_time: bool| {
        let mut least = vec![f32::INFINITY; price.len()];
        least[goal] = 0.0;
        // Keys in millionths, to compare them.
        let key = |c: f32| (c * 1e6) as u64;
        let mut open = BinaryHeap::from([(Reverse(0), goal)]);
        while let Some((Reverse(k), i)) = open.pop() {
            if k > key(least[i]) {
                continue;
            }
            for (dx, dy) in AHEAD {
                let (x, y) = ((i % nx) as i64 + dx, (i / nx) as i64 + dy);
                if x < 0 || y < 0 || x >= nx as i64 || y as usize >= price.len() / nx {
                    continue;
                }
                let to = y as usize * nx + x as usize;
                if price[to].is_infinite() {
                    continue;
                }
                // Curves are a little shorter than the cells they cross.
                let length = 0.9 * side * (dx as f64).hypot(dy as f64);
                let time = 1.2 * side / config.speed;
                let cost = if by_time {
                    // Curves take two steps for two cells.
                    1.0
                } else {
                    length * f64::from(price[i].min(price[to])) + time * config.hurry
                };
                let total = least[i] + cost as f32;
                if total < least[to] {
                    least[to] = total;
                    open.push((Reverse(key(total)), to));
                }
            }
        }
        least
    };
    let (cost, time) = (search(false), search(true));
    let known = |i: usize| price[i].is_finite();
    (0..price.len())
        .map(|i| {
            if known(i) {
                (cost[i], time[i])
            } else {
                (0.0, 0.0)
            }
        })
        .collect()
}

/// The cheapest way from `start` to `goal` inside the box between `low` and
/// `high`, as one pose for each step of time, and the length of a step
/// \[s\]. The robot turns on the spot or in curves and drives forwards.
/// `moving` gives the centres and radii of the moving obstacles so many
/// seconds from now. `before` is the way planned last, if it is still wanted:
/// a new one keeps to the same places unless others are clearly better.
/// `None` if there is no way within the horizon.
pub fn plan_in_time(
    config: &TimedPlannerConfig,
    map: &Costmap2D,
    (low, high): (Point2D, Point2D),
    start: Pose2D,
    goal: Point2D,
    before: &[Pose2D],
    moving: impl Fn(f64) -> Vec<(Point2D, f64)>,
) -> Option<(Vec<Pose2D>, f64)> {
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
    let (first, last) = (cell(Point2D::new(start.x, start.y))?, cell(goal)?);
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
            let near = |q: &Pose2D| (q.x - p.x).hypot(q.y - p.y) < SAME_WAY;
            if cost >= INSCRIBED_INFLATED_OBSTACLE {
                f32::INFINITY
            } else {
                let change = if before.is_empty() || before.iter().any(near) {
                    0.0
                } else {
                    config.change_penalty
                };
                (1.0 + change + config.cost_penalty * f64::from(cost) / 252.0) as f32
            }
        })
        .collect();
    if price[last].is_infinite() {
        return None;
    }
    // To the next cell, also across the corner, as the mean of both.
    let step = 1.2 * side / config.speed;
    let moves = moves(config, side, step);
    let longest = moves.iter().flatten().map(|m| m.steps).max()?;
    let steps = (config.horizon / step).round() as usize;
    let waiting = (config.hurry * step) as f32;
    let turning = (config.turn_penalty * std::f64::consts::FRAC_PI_4) as f32;
    // How unpleasant each cell is at step `t`, infinite if hit there.
    let danger = |t: usize| -> Vec<f32> {
        let time = t as f64 * step;
        let grace = if time <= GRACE { 0.1 } else { 0.0 };
        let mut found = vec![0.0f32; nx * ny];
        let reach = config.margin + config.comfort + config.robot_radius;
        for (q, radius) in moving(time) {
            let cells = |d: f64, n: usize| (d / side).clamp(0.0, n as f64) as usize;
            let r = reach + radius;
            let rows = cells(q.y - r - low.y, ny)..cells(q.y + r - low.y + side, ny);
            for y in rows {
                for x in cells(q.x - r - low.x, nx)..cells(q.x + r - low.x + side, nx) {
                    let p = centre(y * nx + x);
                    let room = (p.x - q.x).hypot(p.y - q.y) - radius - config.robot_radius;
                    let more = config.margin + config.comfort - room;
                    if room < config.margin - grace {
                        found[y * nx + x] = f32::INFINITY;
                    } else if more > 0.0 {
                        found[y * nx + x] += (more * step) as f32;
                    }
                }
            }
        }
        found
    };
    let states = nx * ny * HEADINGS;
    let least = least_costs(config, side, &price, nx, last);
    // For the present step and those that a move may lead to: the danger, the
    // cost of each state, and which have been reached; and for all steps how.
    let mut dangers: VecDeque<Vec<f32>> = (0..=longest).map(danger).collect();
    let mut costs: VecDeque<Vec<f32>> =
        (0..=longest).map(|_| vec![f32::INFINITY; states]).collect();
    let mut reached: VecDeque<Vec<u32>> = vec![Vec::new(); longest + 1].into();
    let mut came: Vec<Vec<u8>> = (0..=longest).map(|_| vec![0; states]).collect();
    let eighth = std::f64::consts::FRAC_PI_4;
    let facing = turned(0, (start.yaw / eighth).round() as i64);
    let state = first * HEADINGS + facing;
    costs[0][state] = 0.0;
    reached[0].push(state as u32);
    let mut best = (f32::INFINITY, 0, 0);
    for t in 0..steps {
        let left = (steps - t) as f32;
        for state in std::mem::take(&mut reached[0]) {
            let state = state as usize;
            let cost = std::mem::replace(&mut costs[0][state], f32::INFINITY);
            let (i, heading) = (state / HEADINGS, state % HEADINGS);
            if i == last && cost < best.0 {
                best = (cost, t, state);
            }
            // No better than what has been found.
            if cost + least[i].0 >= best.0 || least[i].1 > left {
                continue;
            }
            let (x, y) = ((i % nx) as i64, (i / nx) as i64);
            'moves: for (k, m) in moves[heading].iter().enumerate() {
                let (tx, ty) = (x + m.by.0, y + m.by.1);
                if tx < 0 || ty < 0 || tx >= nx as i64 || ty >= ny as i64 {
                    continue;
                }
                let to = ty as usize * nx + tx as usize;
                // Out of a blocked cell the robot may go anywhere.
                let per_metre = if price[to].is_finite() {
                    price[to]
                } else if price[i].is_infinite() && t as f64 * step <= 2.0 * GRACE {
                    20.0
                } else {
                    continue;
                };
                // Curves lead over the cell straight ahead.
                let ahead = if m.length > 0.0 {
                    let (ax, ay) = AHEAD[heading];
                    (y + ay) as usize * nx + (x + ax) as usize
                } else {
                    i
                };
                if price[ahead].is_infinite() && price[i].is_finite() {
                    continue;
                }
                let mut total = cost + m.length as f32 * per_metre + waiting * m.steps as f32;
                if m.turn != 0 {
                    total += turning;
                }
                let there = to * HEADINGS + turned(heading, m.turn);
                if total >= costs[m.steps][there] {
                    continue;
                }
                for (n, danger) in dangers.iter().enumerate().take(m.steps + 1).skip(1) {
                    let at = match 3 * n {
                        n if n <= m.steps => i,
                        n if n <= 2 * m.steps => ahead,
                        _ => to,
                    };
                    total += danger[at];
                    if total.is_infinite() {
                        continue 'moves;
                    }
                }
                let old = costs[m.steps][there];
                if total < old {
                    if old.is_infinite() {
                        reached[m.steps].push(there as u32);
                    }
                    costs[m.steps][there] = total;
                    came[t + m.steps][there] = k as u8;
                }
            }
        }
        if reached.iter().all(Vec::is_empty) {
            break;
        }
        // The first is empty again.
        costs.rotate_left(1);
        reached.rotate_left(1);
        dangers.rotate_left(1);
        dangers[longest] = danger(t + 1 + longest);
        came.push(vec![0; states]);
    }
    if best.0.is_infinite() {
        return None;
    }
    let pose = |state: usize| {
        let p = centre(state / HEADINGS);
        Pose2D::new(p.x, p.y, eighth * (state % HEADINGS) as f64)
    };
    let (_, mut t, mut state) = best;
    let mut path = vec![pose(state)];
    while t > 0 {
        let k = usize::from(came[t][state]);
        // Which way it faced before follows from the turn of the move.
        let turn = [0, 1, -1, 0, 1, -1][k];
        let heading = turned(state % HEADINGS, -turn);
        let m = moves[heading][k];
        let i = state / HEADINGS;
        let (x, y) = ((i % nx) as i64 - m.by.0, (i / nx) as i64 - m.by.1);
        let before = (y as usize * nx + x as usize) * HEADINGS + heading;
        let (a, b) = (pose(before), pose(state));
        for n in (0..m.steps).rev() {
            let part = n as f64 / m.steps as f64;
            path.push(Pose2D::new(
                a.x + part * (b.x - a.x),
                a.y + part * (b.y - a.y),
                a.yaw + part * eighth * m.turn as f64,
            ));
        }
        t -= m.steps;
        state = before;
    }
    path.reverse();
    Some((path, step))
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

    fn plan(yaw: f64, moving: impl Fn(f64) -> Vec<(Point2D, f64)>) -> Option<(Vec<Pose2D>, f64)> {
        let config = TimedPlannerConfig::default();
        let (start, goal) = (Pose2D::new(1.0, 2.0, yaw), Point2D::new(3.0, 3.0));
        plan_in_time(&config, &doorway(), BOX, start, goal, &[], moving)
    }

    #[test]
    fn goes_straight_through_a_free_doorway() {
        let (path, step) = plan(0.0, |_| Vec::new()).unwrap();
        let time = |path: &[Pose2D]| step * path.len() as f64;
        assert!(time(&path) < 7.0, "{path:?}");
        assert!(path.windows(2).all(|w| w[0] != w[1]));
        // Facing the other way it has to turn first.
        let (back, _) = plan(3.1, |_| Vec::new()).unwrap();
        assert!(
            time(&back) > time(&path) + 1.5,
            "{} {}",
            time(&back),
            time(&path)
        );
    }

    #[test]
    fn waits_for_what_comes_through_the_doorway() {
        // In the doorway until 8 s, then off to the right and down.
        let post = |t: f64| Point2D::new(2.0 + 0.4 * (t - 8.0).max(0.0), 2.0);
        let (path, step) = plan(0.0, |t| vec![(post(t), 0.125)]).unwrap();
        for (k, p) in path.iter().enumerate().skip((1.2 / step) as usize) {
            let q = post(step * k as f64);
            let room = (p.x - q.x).hypot(p.y - q.y) - 0.125 - 0.22;
            assert!(room > 0.05, "{room} at step {k}");
        }
        let through = path.iter().position(|p| p.x > 2.0).unwrap();
        let through = step * through as f64;
        assert!((8.0..12.0).contains(&through), "{through}");
    }

    #[test]
    fn keeps_to_the_way_before() {
        // Something stands in the middle; above it is a little shorter.
        let map = Costmap2D::new(80, 80, 0.05, 0.0, 0.0, 0).unwrap();
        let config = TimedPlannerConfig::default();
        let (start, goal) = (Pose2D::new(1.0, 2.0, 0.0), Point2D::new(3.0, 2.0));
        let post = |_: f64| vec![(Point2D::new(2.0, 1.95), 0.3)];
        let plan = |before: &[Pose2D]| {
            let (way, _) = plan_in_time(&config, &map, BOX, start, goal, before, post).unwrap();
            let middle = way.iter().find(|p| p.x >= 2.0).unwrap().y;
            (way, middle > 2.0)
        };
        let below = [1.0, 1.5, 2.0, 2.5, 3.0].map(|x: f64| {
            let y = 2.0 - 0.7 * (1.0 - (x - 2.0).abs());
            Pose2D::new(x, y, 0.0)
        });
        let line: Vec<Pose2D> = below
            .windows(2)
            .flat_map(|w| {
                (0..5).map(move |k| {
                    let part = f64::from(k) / 5.0;
                    let y = w[0].y + part * (w[1].y - w[0].y);
                    Pose2D::new(w[0].x + part * (w[1].x - w[0].x), y, 0.0)
                })
            })
            .collect();
        assert!(plan(&[]).1);
        assert!(!plan(&line).1);
    }

    #[test]
    fn finds_nothing_when_the_doorway_stays_blocked() {
        assert!(plan(0.0, |_| vec![(Point2D::new(2.0, 2.0), 0.3)]).is_none());
    }
}
