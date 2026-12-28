use std::cmp::Reverse;
use std::collections::BinaryHeap;

use rust_robotics_core::{normalize_angle, Point2D, Pose2D, RoboticsError, RoboticsResult};

use super::costmap_2d::Costmap2D;
use super::heading_mask::HeadingMask;
use super::planner::{factor_table, heap_key, nearest_traversable, CostmapPlannerConfig, BLOCKED};

/// Parameters of [`OrientedPlanner`].
#[derive(Debug, Clone, PartialEq)]
pub struct OrientedPlannerConfig {
    /// Cost of cells and tolerances, as for the round robot. The path is not
    /// smoothed.
    pub cells: CostmapPlannerConfig,
    /// How much a metre backwards costs, compared with forwards.
    /// Infinity if the robot cannot do it.
    pub reverse: f64,
    /// Length of detour worth not having to turn by a radian on the spot \[m\].
    pub turn: f64,
    /// Length of detour worth not having to change between forwards and backwards
    /// \[m\].
    pub change: f64,
    /// Added to the cost of cells where the robot is [close](HeadingMask::close)
    /// to an obstacle, compared with free space.
    pub close: f64,
}

impl Default for OrientedPlannerConfig {
    fn default() -> Self {
        Self {
            cells: CostmapPlannerConfig::default(),
            reverse: 2.0,
            turn: 0.25,
            change: 0.5,
            close: 4.0,
        }
    }
}

/// Finds ways for robots that are not round: where to turn, and where to go
/// backwards because there is no room to turn.
///
/// A* over cells and 16 headings, with the moves of a base with two wheels:
/// straight on or back, and turning on the spot. What the robot would touch comes
/// from a [`HeadingMask`]. How far it is at least from each cell, whatever the
/// heading, is worked out first and guides the search, so that it only becomes
/// slow where a round robot of the same width would get through and this one
/// does not.
#[derive(Debug, Clone)]
pub struct OrientedPlanner {
    config: OrientedPlannerConfig,
}

const TURNS: usize = 16;
/// Cells to go to with each heading of the first quarter.
const STEPS: [(i32, i32); 4] = [(1, 0), (2, 1), (1, 1), (1, 2)];
/// Factor on the cost of places where the robot touches something, near the
/// start if it does so there, and how far from it \[m\].
const ESCAPE: (f32, f64) = (20.0, 0.3);
/// Cost of ending a cell farther from the goal; more than of driving there, even
/// close to something.
const BESIDE: f32 = 20.0;

/// The cells that a step forwards goes through, the last one being where it
/// ends, and the lengths charged for them.
fn step(heading: usize) -> [((i32, i32), f32); 2] {
    let (x, y) = STEPS[heading % 4];
    let (a, b) = match (x, y) {
        (2, 1) => ((1, 0), 1.0),
        (1, 2) => ((0, 1), 1.0),
        _ => ((x, y), 0.0),
    };
    let turned = |(x, y): (i32, i32)| match heading / 4 {
        0 => (x, y),
        1 => (-y, x),
        2 => (-x, -y),
        _ => (y, -x),
    };
    let last = if x * y == 0 {
        1.0
    } else {
        std::f32::consts::SQRT_2
    };
    [(turned(a), b), (turned((x, y)), last)]
}

fn yaw_of(heading: usize) -> f64 {
    let ((x, y), _) = step(heading)[1];
    f64::from(y).atan2(f64::from(x))
}

/// What the search needs to know about the map.
struct Field<'a> {
    map: &'a Costmap2D,
    mask: &'a HeadingMask,
    factors: [f32; 256],
    close: f32,
    /// Where the robot may touch something at first.
    escape: Option<(usize, f64)>,
    /// Bits of each heading, and of the turn from it to the next.
    bits: [(u64, u64); TURNS],
}

impl Field<'_> {
    /// Factor on the cost of being in a cell with these headings.
    fn factor(&self, cell: usize, bits: u64) -> Option<f32> {
        let mut factor = self.factors[usize::from(self.map.data()[cell])];
        if factor == BLOCKED {
            return None;
        }
        if self.mask.close()[cell] & bits != 0 {
            factor += self.close;
        }
        if self.mask.blocked()[cell] & bits != 0 {
            let (start, reach) = self.escape?;
            let width = self.map.width();
            let (dx, dy) = (
                (cell % width).abs_diff(start % width) as f64,
                (cell / width).abs_diff(start / width) as f64,
            );
            if dx.hypot(dy) > reach {
                return None;
            }
            factor *= ESCAPE.0;
        }
        Some(factor)
    }

    fn moved(&self, cell: usize, (dx, dy): (i32, i32)) -> Option<usize> {
        let width = self.map.width();
        let x = (cell % width) as i32 + dx;
        let y = (cell / width) as i32 + dy;
        let inside = x >= 0 && y >= 0 && (x as usize) < width && (y as usize) < self.map.height();
        inside.then(|| y as usize * width + x as usize)
    }

    /// Where a step leads and what it costs.
    fn drive(&self, cell: usize, heading: usize, back: bool) -> Option<(usize, f32)> {
        let sign = if back { -1 } else { 1 };
        let (mut cost, mut to) = (0.0, cell);
        for ((dx, dy), length) in step(heading) {
            to = self.moved(cell, (sign * dx, sign * dy))?;
            cost += length * self.factor(to, self.bits[heading].0)?;
        }
        Some((to, cost))
    }

    /// Turn to the next heading on the left; the factor on its cost.
    fn turn(&self, cell: usize, heading: usize) -> Option<f32> {
        self.factor(cell, self.bits[heading].1)
    }

    /// Headings of the search to begin with, and how far away they are \[rad\].
    fn seeds(&self, cell: usize, yaw: f64) -> Vec<(usize, f64)> {
        let away = |h: &usize| normalize_angle(yaw_of(*h) - yaw).abs();
        let near = (0..TURNS).filter(|h| away(h) < 0.47);
        let free = |h: &usize| {
            let bits = HeadingMask::sweep(yaw, yaw_of(*h), 0.0);
            self.factor(cell, bits).is_some()
        };
        near.filter(free).map(|h| (h, away(&h))).collect()
    }
}

impl OrientedPlanner {
    /// Fails if a parameter is out of range.
    pub fn new(config: OrientedPlannerConfig) -> RoboticsResult<Self> {
        config.cells.validate()?;
        let valid = |v: f64, least: f64| v.is_finite() && v >= least;
        if !(config.reverse >= 1.0
            && valid(config.turn, 0.0)
            && valid(config.change, 0.0)
            && valid(config.close, 0.0))
        {
            return Err(RoboticsError::InvalidParameter(
                "oriented planner parameters are out of range".to_string(),
            ));
        }
        Ok(Self { config })
    }

    /// The configuration in use.
    pub fn config(&self) -> &OrientedPlannerConfig {
        &self.config
    }

    fn field<'a>(&self, map: &'a Costmap2D, mask: &'a HeadingMask) -> RoboticsResult<Field<'a>> {
        if mask.blocked().len() != map.data().len() || mask.width() != map.width() {
            return Err(RoboticsError::PlanningError(
                "the heading mask is of another costmap".to_string(),
            ));
        }
        Ok(Field {
            map,
            mask,
            factors: factor_table(&self.config.cells),
            close: self.config.close as f32,
            escape: None,
            bits: std::array::from_fn(|h| {
                let (yaw, next) = (yaw_of(h), yaw_of((h + 1) % TURNS));
                (
                    1 << HeadingMask::index(yaw),
                    HeadingMask::sweep(yaw, next, 1.0),
                )
            }),
        })
    }

    /// The cell to start from, which is noted in `field` if the robot touches
    /// something there.
    fn begin(&self, field: &mut Field<'_>, start: Pose2D) -> RoboticsResult<usize> {
        let map = field.map;
        let error = |m: &str| RoboticsError::PlanningError(m.to_string());
        let cell = map
            .world_to_map(start.x, start.y)
            .ok_or_else(|| error("start is outside the costmap"))?;
        let tolerance = self.config.cells.start_tolerance;
        let (x, y) = nearest_traversable(map, &field.factors, cell, tolerance)
            .ok_or_else(|| error("start is in collision"))?;
        let cell = y * map.width() + x;
        if !field.mask.is_free(cell, start.yaw) {
            field.escape = Some((cell, ESCAPE.1 / map.resolution()));
        }
        Ok(cell)
    }

    /// Plan from `start` to `goal`, to arrive with the heading `yaw` if there is
    /// one. The result begins with `start`, and gives the position and heading of
    /// the robot at every step: one that lies behind the last is driven to
    /// backwards, and one in the same place is a turn. The mask must be of this
    /// costmap.
    pub fn plan(
        &self,
        map: &Costmap2D,
        mask: &HeadingMask,
        start: Pose2D,
        goal: Point2D,
        yaw: Option<f64>,
    ) -> RoboticsResult<Vec<Pose2D>> {
        let error = |m: &str| RoboticsError::PlanningError(m.to_string());
        let mut field = self.field(map, mask)?;
        let first = self.begin(&mut field, start)?;
        let ends = self.ends(&field, goal, yaw);
        if ends.is_empty() {
            return Err(error("the robot does not fit at the goal"));
        }
        let cells = map.data().len();
        let turn = |angle: f64| (self.config.turn * angle / map.resolution()) as f32;
        let left = distances(&field, &ends, first);

        // Zeroed memory costs nothing until it is written to.
        let mut least = vec![0.0f32; cells * TURNS];
        // How a state was reached, plus one, whether forwards or backwards before,
        // and whether it is done with.
        let mut from = vec![0u8; cells * TURNS];
        const DONE: u8 = 0x80;
        const GEARS: [u8; 2] = [0x20, 0x40];
        const HOW: u8 = 0x07;
        let change = (self.config.change / map.resolution()) as f32;
        let arrived = cells * TURNS;
        let (mut goal_cost, mut goal_from) = (f32::INFINITY, 0);
        let mut open = BinaryHeap::new();
        for (heading, angle) in field.seeds(first, start.yaw) {
            let state = first * TURNS + heading;
            least[state] = turn(angle);
            from[state] = 5;
            open.push(Reverse(heap_key(least[state] + left[first], state as u32)));
        }
        let reverses = self.config.reverse.is_finite();
        let mut expanded = 0;
        let mut found = false;
        while let Some(Reverse(key)) = open.pop() {
            let state = (key & 0xffff_ffff) as usize;
            if state == arrived {
                found = true;
                break;
            }
            if from[state] & DONE != 0 {
                continue;
            }
            from[state] |= DONE;
            expanded += 1;
            if expanded > self.config.cells.max_iterations {
                break;
            }
            let (cell, heading) = (state / TURNS, state % TURNS);
            let here = least[state];
            let gear = from[state] & (GEARS[0] | GEARS[1]);
            if let Some(end) = ends
                .iter()
                .find(|e| e.cell == cell && e.headings >> heading & 1 == 1)
            {
                if here + end.cost < goal_cost {
                    (goal_cost, goal_from) = (here + end.cost, state);
                    open.push(Reverse(heap_key(goal_cost, arrived as u32)));
                }
            }
            let (next, before) = ((heading + 1) % TURNS, (heading + TURNS - 1) % TURNS);
            let angle = |a: usize, b: usize| normalize_angle(yaw_of(b) - yaw_of(a)).abs();
            let moves = [
                field
                    .drive(cell, heading, false)
                    .map(|(c, l)| (c, heading, l)),
                field
                    .drive(cell, heading, true)
                    .filter(|_| reverses)
                    .map(|(c, l)| (c, heading, l * self.config.reverse as f32)),
                field
                    .turn(cell, heading)
                    .map(|f| (cell, next, f * turn(angle(heading, next)))),
                field
                    .turn(cell, before)
                    .map(|f| (cell, before, f * turn(angle(heading, before)))),
            ];
            for (k, (to, heading, cost)) in moves
                .into_iter()
                .enumerate()
                .filter_map(|(k, m)| Some((k, m?)))
            {
                let state = to * TURNS + heading;
                let gear_now = GEARS.get(k).copied().unwrap_or(gear);
                let mut total = here + cost;
                if gear != 0 && gear_now != gear {
                    total += change;
                }
                if from[state] & DONE == 0 && (from[state] == 0 || total < least[state]) {
                    least[state] = total;
                    from[state] = (k as u8 + 1) | gear_now;
                    open.push(Reverse(heap_key(total + left[to], state as u32)));
                }
            }
        }
        if !found {
            return Err(error("no path on which the robot could turn as it has to"));
        }

        let mut poses = Vec::new();
        if let Some(yaw) = yaw {
            let (x, y) = map.map_to_world(
                goal_from / TURNS % map.width(),
                goal_from / TURNS / map.width(),
            );
            poses.push(Pose2D::new(x, y, normalize_angle(yaw)));
        }
        let mut state = goal_from;
        loop {
            let (cell, heading) = (state / TURNS, state % TURNS);
            let (x, y) = map.map_to_world(cell % map.width(), cell / map.width());
            poses.push(Pose2D::new(x, y, yaw_of(heading)));
            let ((dx, dy), _) = step(heading)[1];
            state = match from[state] & HOW {
                1 => field.moved(cell, (-dx, -dy)).unwrap_or(first) * TURNS + heading,
                2 => field.moved(cell, (dx, dy)).unwrap_or(first) * TURNS + heading,
                3 => cell * TURNS + (heading + TURNS - 1) % TURNS,
                4 => cell * TURNS + (heading + 1) % TURNS,
                _ => break,
            };
        }
        poses.push(start);
        poses.reverse();
        Ok(poses)
    }

    /// Where the robot can get to from `start`: for each cell a bit for each of 16
    /// headings, from the x axis on. In vain if it cannot leave the start.
    pub fn reachable(
        &self,
        map: &Costmap2D,
        mask: &HeadingMask,
        start: Pose2D,
    ) -> RoboticsResult<Vec<u16>> {
        let mut field = self.field(map, mask)?;
        let first = self.begin(&mut field, start)?;
        let mut seen = vec![0u16; map.data().len()];
        let mut queue: Vec<(usize, usize)> = field
            .seeds(first, start.yaw)
            .into_iter()
            .map(|(h, _)| (first, h))
            .collect();
        while let Some((cell, heading)) = queue.pop() {
            if seen[cell] >> heading & 1 == 1 {
                continue;
            }
            seen[cell] |= 1 << heading;
            let (next, before) = ((heading + 1) % TURNS, (heading + TURNS - 1) % TURNS);
            queue.extend(field.drive(cell, heading, false).map(|(c, _)| (c, heading)));
            let back = field
                .drive(cell, heading, true)
                .filter(|_| self.config.reverse.is_finite());
            queue.extend(back.map(|(c, _)| (c, heading)));
            queue.extend(field.turn(cell, heading).map(|_| (cell, next)));
            queue.extend(field.turn(cell, before).map(|_| (cell, before)));
        }
        Ok(seen)
    }

    /// Whether one of the headings of [`reachable`](Self::reachable) will do to
    /// turn to `yaw` in this cell.
    pub fn arrives(mask: &HeadingMask, cell: usize, headings: u16, yaw: Option<f64>) -> bool {
        headings & headings_for(mask, cell, yaw) != 0
    }

    /// Places near the goal where the robot fits.
    fn ends(&self, field: &Field<'_>, goal: Point2D, yaw: Option<f64>) -> Vec<End> {
        let map = field.map;
        let Some((x, y)) = map.world_to_map(goal.x, goal.y) else {
            return Vec::new();
        };
        let n = (self.config.cells.tolerance / map.resolution() + 1e-9).floor() as i32;
        let around = (-n..=n).flat_map(|i| (-n..=n).map(move |j| (i, j)));
        let near = around.filter(|(i, j)| i * i + j * j <= n * n);
        near.filter_map(|(i, j)| {
            let cell = field.moved(y * map.width() + x, (i, j))?;
            if field.factors[usize::from(map.data()[cell])] == BLOCKED {
                return None;
            }
            let headings = headings_for(field.mask, cell, yaw);
            let cost = BESIDE * (i as f32).hypot(j as f32);
            (headings != 0).then_some(End {
                cell,
                headings,
                cost,
            })
        })
        .collect()
    }
}

/// A place to end at.
struct End {
    cell: usize,
    headings: u16,
    cost: f32,
}

fn headings_for(mask: &HeadingMask, cell: usize, yaw: Option<f64>) -> u16 {
    let blocked = mask.blocked()[cell];
    let good = |h: &usize| match yaw {
        None => blocked >> HeadingMask::index(yaw_of(*h)) & 1 == 0,
        Some(yaw) => {
            normalize_angle(yaw_of(*h) - yaw).abs() < 0.24
                && blocked & HeadingMask::sweep(yaw_of(*h), yaw, 0.0) == 0
        }
    };
    (0..TURNS).filter(good).fold(0, |bits, h| bits | 1 << h)
}

/// The least cost from each cell to one of `ends` for a round robot, or less.
fn distances(field: &Field<'_>, ends: &[End], start: usize) -> Vec<f32> {
    let data = field.map.data();
    let mut cost = vec![f32::INFINITY; data.len()];
    let mut open = BinaryHeap::new();
    for end in ends {
        cost[end.cell] = end.cost;
        open.push(Reverse(heap_key(end.cost, end.cell as u32)));
    }
    let mut enough = f32::INFINITY;
    let mut done = vec![false; data.len()];
    while let Some(Reverse(key)) = open.pop() {
        let cell = (key & 0xffff_ffff) as usize;
        if std::mem::replace(&mut done[cell], true) {
            continue;
        }
        let here = cost[cell];
        if cell == start {
            enough = 1.5 * here + 40.0;
        }
        if here > enough {
            // The others are no nearer.
            for (c, d) in cost.iter_mut().zip(&done) {
                if !d {
                    *c = here;
                }
            }
            break;
        }
        let factor = field.factors[usize::from(data[cell])];
        for (dx, dy) in (-1..=1).flat_map(|i| (-1..=1).map(move |j| (i, j))) {
            let Some(to) = field.moved(cell, (dx, dy)) else {
                continue;
            };
            if done[to] || field.factors[usize::from(data[to])] == BLOCKED {
                continue;
            }
            let length = (dx as f32).hypot(dy as f32);
            let total = here + length * factor;
            if total < cost[to] {
                cost[to] = total;
                open.push(Reverse(heap_key(total, to as u32)));
            }
        }
    }
    cost
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::{
        Footprint, InflationLayer, InflationLayerConfig, LayeredCostmap, StaticLayer,
        LETHAL_OBSTACLE,
    };
    use std::f64::consts::{FRAC_PI_2, PI};

    const RES: f64 = 0.05;

    /// A room of 6 m x 4 m with walls at `blocks`, and a robot of 0.9 m x 0.5 m.
    fn world(blocks: &[[f64; 4]]) -> (Costmap2D, HeadingMask) {
        let (w, h) = (120, 80);
        let shape = Footprint::rectangle(0.45, 0.45, 0.5).unwrap();
        let cells: Vec<i8> = (0..w * h)
            .map(|i| {
                let (x, y) = ((i % w) as f64 * RES, (i / w) as f64 * RES);
                let edge = i % w == 0 || i / w == 0 || i % w == w - 1 || i / w == h - 1;
                let inside = |b: &[f64; 4]| x >= b[0] && y >= b[1] && x < b[2] && y < b[3];
                100 * i8::from(edge || blocks.iter().any(inside))
            })
            .collect();
        let mut map = LayeredCostmap::new(Costmap2D::new(w, h, RES, 0.0, 0.0, 0).unwrap());
        map.add_layer(StaticLayer::from_occupancy(w, h, &cells).unwrap())
            .unwrap();
        let inflation = InflationLayerConfig {
            inflation_radius: 0.7,
            cost_scaling_factor: 6.0,
            inscribed_radius: shape.inscribed_radius(),
            ..Default::default()
        };
        map.add_layer(InflationLayer::new(inflation).unwrap())
            .unwrap();
        map.update_map(Pose2D::origin());
        let map = map.into_costmap();
        let mut mask = HeadingMask::new(&shape, 0.05, RES).unwrap();
        mask.update(&map, false, |_| false);
        (map, mask)
    }

    fn planner() -> OrientedPlanner {
        OrientedPlanner::new(OrientedPlannerConfig::default()).unwrap()
    }

    /// Every pose is free and every step one the robot can do.
    fn check(map: &Costmap2D, mask: &HeadingMask, path: &[Pose2D]) -> (f64, f64) {
        let (mut forwards, mut backwards) = (0.0, 0.0);
        for w in path.windows(2) {
            let (x, y) = map.world_to_map(w[1].x, w[1].y).unwrap();
            assert!(mask.is_free(y * map.width() + x, w[1].yaw), "{:?}", w[1]);
            let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
            let length = dx.hypot(dy);
            if length < RES * 0.9 {
                assert!(normalize_angle(w[1].yaw - w[0].yaw).abs() < 0.5);
                continue;
            }
            let along = dx * w[1].yaw.cos() + dy * w[1].yaw.sin();
            assert!((along.abs() - length).abs() < 1e-6, "{w:?}");
            *(if along > 0.0 {
                &mut forwards
            } else {
                &mut backwards
            }) += length;
        }
        (forwards, backwards)
    }

    #[test]
    fn lines_up_with_a_door() {
        // 0.7 m wide, and the robot is 1.03 m from corner to corner.
        let (map, mask) = world(&[[3.0, 0.0, 3.2, 1.7], [3.0, 2.4, 3.2, 4.0]]);
        let start = Pose2D::new(1.0, 0.8, FRAC_PI_2);
        let path = planner()
            .plan(&map, &mask, start, Point2D::new(5.0, 3.0), Some(PI))
            .unwrap();
        let (forwards, _) = check(&map, &mask, &path);
        assert!(forwards > 4.0);
        let last = path[path.len() - 1];
        assert!((last.x - 5.0).hypot(last.y - 3.0) < 0.05 && (last.yaw - PI).abs() < 1e-9);
    }

    #[test]
    fn backs_out_of_a_dead_end() {
        // An alley 0.8 m wide, closed at the right.
        let (map, mask) = world(&[[2.0, 0.0, 6.0, 1.6], [2.0, 2.4, 6.0, 4.0]]);
        let start = Pose2D::new(4.5, 2.0, 0.0);
        let goal = Point2D::new(1.0, 3.0);
        let path = planner().plan(&map, &mask, start, goal, None).unwrap();
        let (_, backwards) = check(&map, &mask, &path);
        assert!(backwards > 2.5, "{backwards}");
        // And into it with the heading asked for, but not across it.
        let back = Pose2D::new(1.0, 3.0, 0.0);
        let goal = Point2D::new(4.5, 2.0);
        assert!(planner().plan(&map, &mask, back, goal, Some(PI)).is_ok());
        assert!(planner()
            .plan(&map, &mask, back, goal, Some(FRAC_PI_2))
            .is_err());
        let seen = planner().reachable(&map, &mask, back).unwrap();
        let cell = 40 * map.width() + 90;
        let arrives = |yaw| OrientedPlanner::arrives(&mask, cell, seen[cell], yaw);
        assert!(arrives(None) && arrives(Some(0.0)) && !arrives(Some(FRAC_PI_2)));
    }

    #[test]
    fn knows_a_bend_it_cannot_get_round() {
        // An alley with a right angle, wide enough for a round robot of 0.5 m.
        let bend = |wide: f64| {
            [
                [0.0, 0.0, 4.0, 2.0],
                [0.0, 2.0 + wide, 6.0, 4.0],
                [4.0 + wide, 0.0, 6.0, 4.0],
            ]
        };
        let start = |wide: f64| Pose2D::new(0.7, 2.0 + wide / 2.0, 0.0);
        let goal = |wide: f64| Point2D::new(4.0 + wide / 2.0, 0.7);
        let (map, mask) = world(&bend(0.6));
        assert!(planner()
            .plan(&map, &mask, start(0.6), goal(0.6), None)
            .is_err());
        let (map, mask) = world(&bend(0.9));
        let path = planner()
            .plan(&map, &mask, start(0.9), goal(0.9), None)
            .unwrap();
        check(&map, &mask, &path);
    }

    #[test]
    fn gets_away_from_what_it_touches() {
        let (mut map, mut mask) = world(&[]);
        // In front of its corner.
        map.set_cost(28, 44, LETHAL_OBSTACLE);
        mask.update(&map, false, |_| false);
        let start = Pose2D::new(1.0, 2.0, 0.0);
        assert!(!mask.is_free(40 * map.width() + 20, 0.0));
        let path = planner().plan(&map, &mask, start, Point2D::new(5.0, 2.0), None);
        assert!(path.is_ok());
        let bad = OrientedPlannerConfig {
            reverse: 0.5,
            ..Default::default()
        };
        assert!(OrientedPlanner::new(bad).is_err());
    }
}
