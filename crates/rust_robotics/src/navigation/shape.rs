//! Robots that are not round: whether there is room depends on their heading.

use super::*;
use rust_robotics_planning::costmap::{
    HeadingMask, OrientedPlanner, OrientedPlannerConfig, HEADINGS,
};
use std::collections::HashMap;

/// Within this distance of something the robot is close to it \[m\].
const CLOSE: f64 = 0.08;
/// Turns on the spot of this much or more are made before going on, smaller
/// ones on the way \[rad\]. They are over once it is this close.
const LINE_UP: (f64, f64) = (0.6, 0.1);
/// Within this distance of where it got stuck \[m\] it turns on the spot from
/// this on \[rad\].
const STUCK: (f64, f64) = (1.0, 0.3);
/// Within this distance of where it changes direction or turns, the robot goes
/// slowly, to do so in the right place \[m\].
const CAREFUL: f64 = 0.4;
/// Fastest it goes then \[m/s\], how it slows down \[m/s^2\], how far ahead it
/// aims, and how close to the end it stops \[m\].
const CREEP: (f64, f64, f64, f64) = (0.2, 0.15, 0.15, 0.015);
/// Taken as the outline for planning is one this much larger \[m\].
const PADDING: f64 = 0.01;
/// If it does not fit at the goal, it may go to a place beside it that is no
/// farther away than this part of the goal's tolerance.
const NEAR_GOAL: f64 = 0.8;
/// Only a corner may touch something, which few points of a scan show.
pub(super) const FEW_POINTS: usize = 2;
/// This many cells around the robot are looked at more closely.
const WELL: usize = 3;
/// The robot is still on its way if it is this close to it \[m\].
const ON_THE_WAY: f64 = 0.2;
/// The direction of a path is taken over so many points to either side.
const ALONG: usize = 3;

/// A part of the path that is driven in one go.
#[derive(Debug, Clone, PartialEq)]
struct Stretch {
    poses: Vec<Pose2D>,
    backward: bool,
    /// Turn to this heading first.
    yaw: Option<f64>,
}

/// What a robot that is not round needs besides.
#[derive(Debug)]
pub(super) struct Shape {
    /// Farthest corner from its centre \[m\].
    pub(super) reach: f64,
    global: HeadingMask,
    local: HeadingMask,
    /// Cells of the global costmap that are in a zone to keep out of, and the
    /// corner of the costmap then.
    closed: Option<((f64, f64), Vec<bool>)>,
    rough: CostmapPlanner,
    planner: OrientedPlanner,
    /// Where the robot is to be along the path, and with what heading.
    poses: Vec<Pose2D>,
    stretches: VecDeque<Stretch>,
    /// Where it got stuck.
    pub(super) stuck: Option<Point2D>,
    /// The headings at which it could not stand when it came near, by the middle
    /// of the cell in millimetres, so that it does not try there again.
    pub(super) seen: HashMap<(i64, i64), u64>,
}

impl NavigatorConfig {
    /// A round footprint is but a radius, and another one has a radius as well:
    /// that of the largest circle inside.
    pub(super) fn settle_footprint(&mut self) -> RoboticsResult<()> {
        if let Some(Footprint::Circle(radius)) = self.footprint {
            self.robot_radius = radius;
            self.footprint = None;
        }
        if let Some(shape) = &self.footprint {
            if !shape.contains(Point2D::origin()) {
                return Err(invalid(
                    "the point that the robot turns about, (0, 0), must be inside its footprint",
                ));
            }
            self.robot_radius = shape.inscribed_radius();
        }
        Ok(())
    }

    /// Corners of a robot that is not round.
    pub(super) fn corners(&self) -> &[Point2D] {
        match &self.footprint {
            Some(Footprint::Polygon(corners)) => corners,
            _ => &[],
        }
    }
}

impl Shape {
    pub(super) fn new(config: &NavigatorConfig, resolution: f64) -> RoboticsResult<Option<Self>> {
        let Some(footprint) = &config.footprint else {
            return Ok(None);
        };
        let mask = HeadingMask::new(&footprint.padded(PADDING), CLOSE, resolution)?;
        Ok(Some(Self {
            reach: footprint.circumscribed_radius(),
            global: mask.clone(),
            local: mask,
            closed: None,
            rough: CostmapPlanner::new(config.planner.clone())?,
            planner: OrientedPlanner::new(Self::planner_config(config))?,
            poses: Vec::new(),
            stretches: VecDeque::new(),
            stuck: None,
            seen: HashMap::new(),
        }))
    }

    fn planner_config(config: &NavigatorConfig) -> OrientedPlannerConfig {
        let defaults = OrientedPlannerConfig::default();
        OrientedPlannerConfig {
            cells: CostmapPlannerConfig {
                // It may not fit any nearer.
                tolerance: (config.planner.tolerance).max(NEAR_GOAL * config.goal_tolerance),
                ..config.planner.clone()
            },
            reverse: match config.controller.vx_min < 0.0 {
                true => defaults.reverse,
                false => f64::INFINITY,
            },
            ..defaults
        }
    }

    /// The zones are others now.
    pub(super) fn forget_zones(&mut self) {
        self.closed = None;
    }

    pub(super) fn local_headings(&self) -> (&[u64], &[u64]) {
        (self.local.blocked(), self.local.close())
    }
}

/// Which cell of a costmap this is.
fn cell_of(map: &Costmap2D, x: f64, y: f64) -> Option<usize> {
    let (x, y) = map.world_to_map(x, y)?;
    Some(y * map.width() + x)
}

/// Which cells are in a zone to keep out of; none if part of the robot is.
fn closed_to(zones: &Zones, map: &Costmap2D, corners: &[Point2D], pose: Pose2D) -> Vec<bool> {
    if zones.is_empty() || touches_zone(zones, corners, pose) {
        return Vec::new();
    }
    let cells = 0..map.data().len();
    cells
        .map(|c| {
            let (x, y) = map.map_to_world(c % map.width(), c / map.width());
            zones.is_closed(Point2D::new(x, y))
        })
        .collect()
}

fn touches_zone(zones: &Zones, corners: &[Point2D], pose: Pose2D) -> bool {
    let (sin, cos) = pose.yaw.sin_cos();
    let at = |x: f64, y: f64| Point2D::new(pose.x + cos * x - sin * y, pose.y + sin * x + cos * y);
    // Along the edges and at the middle.
    zones.is_closed(at(0.0, 0.0))
        || corners.iter().enumerate().any(|(k, a)| {
            let b = corners[(k + 1) % corners.len()];
            let steps = ((b.x - a.x).hypot(b.y - a.y) / 0.05).ceil().max(1.0) as usize;
            (0..steps).any(|n| {
                let t = n as f64 / steps as f64;
                zones.is_closed(at(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)))
            })
        })
}

/// The robot's poses if it follows the path forwards, or `None` if it would touch
/// something on the way, at the start or in the end. What is beyond the costmap
/// is not known.
fn follow(
    map: &Costmap2D,
    mask: &HeadingMask,
    start: Pose2D,
    path: &[Point2D],
    yaw: Option<f64>,
) -> Option<Vec<Pose2D>> {
    let mut poses = Vec::with_capacity(path.len());
    let last = path.len() - 1;
    let mut before = start.yaw;
    for (k, p) in path.iter().enumerate() {
        let (a, b) = (path[k.saturating_sub(ALONG)], path[(k + ALONG).min(last)]);
        let away = (b.x - a.x).hypot(b.y - a.y);
        let heading = if away > 1e-6 {
            (b.y - a.y).atan2(b.x - a.x)
        } else {
            before
        };
        if let Some(cell) = cell_of(map, p.x, p.y) {
            mask.turn(cell, before, heading)?;
            // There may be a better place to turn round.
            if normalize_angle(heading - before).abs() >= LINE_UP.0 {
                let bits = [-1.0, 1.0].map(|side| HeadingMask::sweep(before, heading, side));
                if bits.iter().all(|b| b & mask.close()[cell] != 0) {
                    return None;
                }
            }
            if let Some(yaw) = yaw.filter(|_| k == last) {
                mask.turn(cell, heading, yaw)?;
            }
        }
        poses.push(Pose2D::new(p.x, p.y, heading));
        before = heading;
    }
    Some(poses)
}

/// Cut a path where the robot changes between forwards and backwards or turns
/// `enough` on the spot.
fn stretches(start: f64, poses: &[Pose2D], tight: bool, enough: f64) -> VecDeque<Stretch> {
    let mut all: VecDeque<Stretch> = VecDeque::new();
    let mut before = start;
    for w in poses.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        if dx.hypot(dy) < 1e-9 {
            continue;
        }
        let backward = dx * b.yaw.cos() + dy * b.yaw.sin() < 0.0;
        // On the way it can turn a little.
        let turned = normalize_angle(b.yaw - before).abs() >= enough;
        let turned = turned && (tight || !all.is_empty());
        match all.back_mut() {
            Some(s) if s.backward == backward && !turned => s.poses.push(b),
            _ => all.push_back(Stretch {
                poses: vec![Pose2D::new(a.x, a.y, b.yaw), b],
                backward,
                yaw: turned.then_some(b.yaw),
            }),
        }
        before = b.yaw;
    }
    all
}

impl Navigator {
    /// How far the robot reaches from its centre \[m\].
    pub(super) fn reach(&self) -> f64 {
        let radius = self.config.robot_radius;
        self.shape.as_ref().map_or(radius, |s| s.reach)
    }

    /// The local costmap has changed.
    pub(super) fn see_corners(&mut self) {
        let Some(shape) = &mut self.shape else { return };
        let map = self.local.costmap();
        let pose = self.pose.unwrap_or(Pose2D::origin());
        let closed = closed_to(&self.zones, map, self.config.corners(), pose);
        let closed = |c: usize| closed.get(c).copied().unwrap_or(false);
        shape.local.update(map, false, closed);
    }

    /// Work out what the robot could touch by the global costmap.
    pub(super) fn see_corners_afar(&mut self, pose: Pose2D) {
        let Some(shape) = &mut self.shape else { return };
        let map = self.global.costmap();
        let corner = (map.origin_x(), map.origin_y());
        let corners = self.config.corners();
        let inside = !self.zones.is_empty() && touches_zone(&self.zones, corners, pose);
        if inside || shape.closed.as_ref().is_some_and(|c| c.0 != corner) {
            shape.closed = None;
        }
        if !inside && shape.closed.is_none() {
            shape.closed = Some((corner, closed_to(&self.zones, map, corners, pose)));
        }
        let closed = shape.closed.as_ref().map_or(&[][..], |c| &c.1);
        let closed = |c: usize| closed.get(c).copied().unwrap_or(false);
        let unknown = !self.config.planner.allow_unknown;
        shape.global.update(map, unknown, closed);
        self.see_corners_well(pose);
    }

    /// Cells are coarse: near the robot, what it could touch as
    /// [`can_turn`](Self::can_turn) sees it, so that no turn is planned that
    /// cannot be made.
    fn see_corners_well(&mut self, pose: Pose2D) {
        let map = self.global.costmap();
        let Some((x, y)) = map.world_to_map(pose.x, pose.y) else {
            return;
        };
        let Some(shape) = &mut self.shape else { return };
        for (&(x, y), &bits) in &shape.seen {
            if let Some(cell) = cell_of(map, x as f64 * 1e-3, y as f64 * 1e-3) {
                shape.global.block(cell, bits);
            }
        }
        if shape.global.close()[y * map.width() + x] == 0 {
            return;
        }
        let away = WELL as f64 * map.resolution();
        let around = self.obstacles_near(pose, self.reach() + 1.5 * away);
        let (left, low) = (x.saturating_sub(WELL), y.saturating_sub(WELL));
        let (right, top) = (
            (x + WELL + 1).min(map.width()),
            (y + WELL + 1).min(map.height()),
        );
        let mut found = Vec::new();
        for (i, j) in (left..right).flat_map(|i| (low..top).map(move |j| (i, j))) {
            let (cx, cy) = map.map_to_world(i, j);
            // Where it is it knows better.
            let here = (i, j) == (x, y);
            let (dx, dy) = if here {
                (0.0, 0.0)
            } else {
                (cx - pose.x, cy - pose.y)
            };
            let near: Vec<_> = around
                .iter()
                .map(|o| (o.0 - dx, o.1 - dy, o.2))
                .filter(|o| o.0.hypot(o.1) <= self.reach() + map.resolution())
                .collect();
            let bits = (0..HEADINGS)
                .filter(|&k| self.touches(&near, HeadingMask::angle(k)))
                .fold(0, |b, k| b | 1 << k);
            found.push(((i, j), (cx, cy), bits, here));
        }
        let width = map.width();
        let Some(shape) = &mut self.shape else { return };
        for ((i, j), (cx, cy), bits, here) in found.into_iter().filter(|f| f.2 != 0) {
            shape.global.block(j * width + i, bits);
            if !here {
                let place = ((cx * 1e3).round() as i64, (cy * 1e3).round() as i64);
                *shape.seen.entry(place).or_default() |= bits;
            }
        }
    }

    /// What is within a distance of a place, from there: points of the last scan
    /// and obstacles of the local costmap, whose cells are coarse, with how far
    /// from its outline the robot must keep each.
    fn obstacles_near(&self, p: Pose2D, reach: f64) -> Vec<(f64, f64, f64)> {
        let map = self.local.costmap();
        let coarse = -map.resolution();
        let points = self.scan.iter().flat_map(|s| &s.fixed);
        let points = points.map(|q| (q.x, q.y, PADDING));
        let cells = map.data().iter().enumerate();
        let cells = cells.filter(|c| *c.1 == LETHAL_OBSTACLE).map(|(c, _)| {
            let (x, y) = map.map_to_world(c % map.width(), c / map.width());
            (x, y, coarse)
        });
        let all = points.chain(cells).map(|(x, y, d)| (x - p.x, y - p.y, d));
        all.filter(|q| q.0.hypot(q.1) <= reach).collect()
    }

    /// Whether the robot touches some of these with a heading.
    fn touches(&self, near: &[(f64, f64, f64)], yaw: f64) -> bool {
        let Some(shape) = &self.config.footprint else {
            return false;
        };
        let (sin, cos) = yaw.sin_cos();
        let inside = |&&(dx, dy, least): &&(f64, f64, f64)| {
            shape.distance(Point2D::new(cos * dx + sin * dy, cos * dy - sin * dx)) <= least
        };
        // One alone may be noise.
        near.iter().filter(inside).take(FEW_POINTS).count() == FEW_POINTS
    }

    /// Like [`plan`](Self::plan), but with room for the corners. `out` is where
    /// it has to go first to get out of a zone.
    pub(super) fn plan_with_corners(
        &mut self,
        goal: Point2D,
        pose: Pose2D,
        out: Option<Point2D>,
        time: f64,
    ) -> RoboticsResult<rust_robotics_core::Path2D> {
        self.see_corners_afar(pose);
        if out.is_none() && !self.is_plain() && self.stays_on_the_way(goal, pose) {
            return Ok(rust_robotics_core::Path2D::from_points(self.path.clone()));
        }
        let yaw = self.goals.front().and_then(|g| g.yaw);
        let Some(shape) = &mut self.shape else {
            return Err(invalid("the robot is round"));
        };
        let near = |p: &Point2D| (p.x - pose.x).hypot(p.y - pose.y) < STUCK.0;
        shape.stuck = shape.stuck.filter(near);
        let stuck = shape.stuck.is_some();
        let start = out.map_or(pose, |p| {
            Pose2D::new(p.x, p.y, (p.y - pose.y).atan2(p.x - pose.x))
        });
        let here = Point2D::new(start.x, start.y);
        let plan = self.poses_with_corners(start, goal, yaw, stuck);
        let map = self.global.costmap();
        let Some(shape) = &mut self.shape else {
            return Err(invalid("the robot is round"));
        };
        if plan.is_err() {
            // Things may have moved since.
            shape.seen.clear();
        }
        let as_path = |poses: &[Pose2D]| {
            let points = poses.iter().map(|p| Point2D::new(p.x, p.y));
            rust_robotics_core::Path2D::from_points(points.collect())
        };
        let path = plan.as_ref().map(|poses| as_path(poses));
        let path = path.map_err(|e| invalid(&e.to_string()));
        let kept = self.planner.keep(map, here, goal, time, path)?;
        match plan {
            Ok(poses) if as_path(&poses).points == kept.points => shape.poses = poses,
            // What is left of the one before.
            _ => {
                let gone = shape.poses.len().saturating_sub(kept.points.len());
                shape.poses.drain(..gone);
            }
        }
        // In the open it turns on the way.
        let tight = cell_of(map, pose.x, pose.y).is_some_and(|c| shape.global.close()[c] != 0);
        shape.stretches = match out {
            Some(_) => VecDeque::new(),
            None if stuck => stretches(pose.yaw, &shape.poses, tight, STUCK.1),
            None => stretches(pose.yaw, &shape.poses, tight, LINE_UP.0),
        };
        Ok(kept)
    }

    /// Poses from `start` to `goal`, without regard to where the robot is and what it does. The
    /// corners have been looked at.
    pub(super) fn poses_with_corners(
        &mut self,
        start: Pose2D,
        goal: Point2D,
        yaw: Option<f64>,
        stuck: bool,
    ) -> RoboticsResult<Vec<Pose2D>> {
        let map = self.global.costmap();
        let Some(shape) = &mut self.shape else {
            return Err(invalid("the robot is round"));
        };
        let here = Point2D::new(start.x, start.y);
        let rough = match &mut self.large {
            None => shape.rough.plan(map, here, goal),
            Some(large) => {
                if large.routes.as_ref().map_or(true, |r| r.goal() != goal) {
                    large.routes = large.graph.routes_to(goal).ok();
                }
                let routes = large.routes.as_ref();
                let routes = routes.ok_or_else(|| invalid("there is no route"))?;
                let margin = self.config.inflation.inflation_radius + 2.0 * map.resolution();
                let exits = large.graph.exits(routes, map, margin);
                let plan = shape.rough.plan_beyond(map, here, goal, &exits);
                plan.map(|(mut path, _, exit)| {
                    if let Some(exit) = exit {
                        path.points.extend(large.graph.beyond(routes, &exits[exit]));
                    }
                    path
                })
            }
        };
        rough.and_then(|rough| {
            // The goal's heading matters at the goal only.
            let yaw = yaw.filter(|_| cell_of(map, goal.x, goal.y).is_some());
            let poses = follow(map, &shape.global, start, &rough.points, yaw);
            if let Some(poses) = poses.filter(|_| !stuck) {
                return Ok(poses);
            }
            // As far as it is known.
            let inside = |p: &Point2D| cell_of(map, p.x, p.y).is_some();
            let known = rough.points.iter().take_while(|p| inside(p)).count();
            let whole = known == rough.points.len();
            let to = if whole {
                goal
            } else {
                rough.points[known.max(1) - 1]
            };
            let mut poses = shape.planner.plan(map, &shape.global, start, to, yaw)?;
            // Not first to the middle of the cell it is in.
            let cell = cell_of(map, start.x, start.y);
            if poses.len() > 2 {
                poses.retain(|p| *p == start || cell_of(map, p.x, p.y) != cell);
            }
            // Turns are told by the headings before and after.
            poses.dedup_by(|b, a| (a.x, a.y) == (b.x, b.y));
            poses.extend(
                rough.points[known..]
                    .windows(2)
                    .map(|w| Pose2D::new(w[1].x, w[1].y, (w[1].y - w[0].y).atan2(w[1].x - w[0].x))),
            );
            Ok(poses)
        })
    }

    /// Whether what is left of the path is still free, so that it can go on with
    /// it: changing one's mind in a tight place leads nowhere.
    fn stays_on_the_way(&mut self, goal: Point2D, pose: Pose2D) -> bool {
        let Some(shape) = &mut self.shape else {
            return false;
        };
        let map = self.global.costmap();
        let away = |p: &Pose2D| (p.x - pose.x).hypot(p.y - pose.y);
        let near = |p: &Point2D| (p.x - goal.x).hypot(p.y - goal.y) <= ON_THE_WAY;
        let Some(first) = shape.stretches.front_mut() else {
            return false;
        };
        let nearest = (0..first.poses.len())
            .min_by(|&a, &b| away(&first.poses[a]).total_cmp(&away(&first.poses[b])))
            .unwrap_or(0);
        if away(&first.poses[nearest]) > ON_THE_WAY || !self.path.last().is_some_and(near) {
            return false;
        }
        // Two are needed for a path.
        first.poses.drain(..nearest.min(first.poses.len() - 2));
        let mut left = shape.stretches.iter().flat_map(|s| &s.poses);
        left.all(|p| {
            let cell = cell_of(map, p.x, p.y);
            let free = cell.map_or(true, |c| {
                shape.global.is_free(c, p.yaw) && map.data()[c] != INSCRIBED_INFLATED_OBSTACLE
            });
            free || away(p) < ON_THE_WAY
        })
    }

    /// What to follow of a path that was given, `near` being the next stretch of the `rest`, and
    /// whether that is all of it. Where it changes direction the robot keeps to how it was cut.
    pub(super) fn along_given(
        &mut self,
        near: &[Pose2D],
        rest: &[Pose2D],
        pose: Pose2D,
    ) -> (Vec<Point2D>, bool) {
        let points = |poses: &[Pose2D]| -> Vec<Point2D> {
            poses.iter().map(|p| Point2D::new(p.x, p.y)).collect()
        };
        if self.shape.is_none() {
            return (points(near), false);
        }
        let on_the_way = !self.is_plain();
        if !on_the_way {
            self.see_corners_afar(pose);
        }
        let map = self.global.costmap();
        let Some(shape) = &mut self.shape else {
            return (points(near), false);
        };
        if on_the_way {
            if let Some(first) = shape.stretches.front_mut() {
                let away = |p: &Pose2D| (p.x - pose.x).hypot(p.y - pose.y);
                let nearest = (0..first.poses.len())
                    .min_by(|&a, &b| away(&first.poses[a]).total_cmp(&away(&first.poses[b])))
                    .unwrap_or(0);
                // Two are needed for a path.
                first.poses.drain(..nearest.min(first.poses.len() - 2));
            }
        } else {
            let tight = cell_of(map, pose.x, pose.y).is_some_and(|c| shape.global.close()[c] != 0);
            let plain = |s: &VecDeque<Stretch>| {
                s.len() < 2 && !s.iter().any(|s| s.backward || s.yaw.is_some())
            };
            shape.stretches = stretches(pose.yaw, near, tight, LINE_UP.0);
            if plain(&shape.stretches) {
                return (points(near), false);
            }
            shape.stretches = stretches(pose.yaw, rest, tight, LINE_UP.0);
        }
        let left: Vec<Pose2D> = shape
            .stretches
            .iter()
            .flat_map(|s| s.poses.clone())
            .collect();
        (points(&left), true)
    }

    /// The path is none any more.
    pub(super) fn forget_stretches(&mut self) {
        if let Some(shape) = &mut self.shape {
            shape.stretches.clear();
        }
        self.controller.set_backward(false);
    }

    /// Give the controller the present stretch of the path.
    pub(super) fn follow_stretch(&mut self) -> bool {
        let stretch = self.shape.as_ref().and_then(|s| s.stretches.front());
        let Some(stretch) = stretch else {
            self.controller.set_backward(false);
            return self.controller.set_path(&self.path).is_ok();
        };
        self.controller.set_backward(stretch.backward);
        let points = stretch.poses.iter().map(|p| Point2D::new(p.x, p.y));
        let points: Vec<Point2D> = points.collect();
        self.controller.set_path(&points).is_ok()
    }

    /// Whether the path is one that a round robot could drive as well.
    pub(super) fn is_plain(&self) -> bool {
        let shape = self.shape.as_ref();
        shape.map_or(true, |s| {
            s.stretches.len() < 2
                && !s
                    .stretches
                    .front()
                    .is_some_and(|s| s.backward || s.yaw.is_some())
        })
    }

    /// The command to turn on the spot before going on, or to go carefully to the
    /// place where it has to turn or change direction. `None` if there is nothing
    /// of the kind to do now.
    pub(super) fn line_up(&mut self, state: &RobotState) -> Option<(f64, f64)> {
        let shape = self.shape.as_mut()?;
        let p = state.pose;
        let more = shape.stretches.len() > 1;
        let first = shape.stretches.front_mut()?;
        if let Some(yaw) = first.yaw {
            let error = self.turn_error(yaw, state);
            if let Some(error) = error.filter(|e| e.abs() > LINE_UP.1) {
                return Some(self.face_by(error, LINE_UP.1));
            }
            if error.is_none() {
                // No room any more: look for another way from here.
                self.forget_stretches();
                self.path.clear();
                self.planner.reset();
                self.replan = true;
                return Some(self.face_by(0.0, 0.0));
            }
            if let Some(s) = self.shape.as_mut().and_then(|s| s.stretches.front_mut()) {
                s.yaw = None;
            }
            return self.line_up(state);
        }
        let end = first.poses[first.poses.len() - 1];
        if !more || (end.x - p.x).hypot(end.y - p.y) > CAREFUL {
            return None;
        }
        let away = |q: &Pose2D| (q.x - p.x).hypot(q.y - p.y);
        let nearest = (0..first.poses.len())
            .min_by(|&a, &b| away(&first.poses[a]).total_cmp(&away(&first.poses[b])))
            .unwrap_or(0);
        let rest = &first.poses[nearest..];
        let length = rest
            .windows(2)
            .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y));
        if length.sum::<f64>() > 1.5 * CAREFUL {
            return None;
        }
        let sign = if first.backward { -1.0 } else { 1.0 };
        // What is left along the heading that it should have.
        let left = sign * ((end.x - p.x) * end.yaw.cos() + (end.y - p.y) * end.yaw.sin());
        if left <= CREEP.3 {
            shape.stretches.pop_front();
            self.controller.reset();
            self.follow_stretch();
            return self.line_up(state);
        }
        // Aim at a point on the way, or beyond its end.
        let aim = rest.iter().find(|q| away(q) >= CREEP.2).copied();
        let aim = aim.unwrap_or_else(|| {
            let more = sign * CREEP.2;
            Pose2D::new(
                end.x + more * end.yaw.cos(),
                end.y + more * end.yaw.sin(),
                end.yaw,
            )
        });
        let (sin, cos) = p.yaw.sin_cos();
        let (dx, dy) = (aim.x - p.x, aim.y - p.y);
        let (x, y) = (cos * dx + sin * dy, cos * dy - sin * dx);
        let speed = (2.0 * CREEP.1 * left).sqrt().min(CREEP.0);
        // Not harder than elsewhere.
        let c = &self.config.controller;
        let step = STOP_DECEL * self.period();
        let v = (sign * speed).clamp(self.last.0 - step, self.last.0 + step);
        let turn = v * 2.0 * y / (x * x + y * y).max(1e-6);
        let step = c.calm_az_max.max(FACING.2) * self.period();
        let turn = turn.clamp(-FACING.1, FACING.1);
        let turn = turn.clamp(self.last.1 - step, self.last.1 + step);
        // The controller goes round what is in the way.
        let ahead = |t: f64| {
            let yaw = p.yaw + turn * t;
            let half = p.yaw + 0.5 * turn * t;
            Pose2D::new(p.x + v * t * half.cos(), p.y + v * t * half.sin(), yaw)
        };
        let fits = |t: f64| self.corners_fit(ahead(t));
        if fits(0.0) && !(1..=5).all(|k| fits(0.25 * f64::from(k))) {
            return None;
        }
        Some((v, turn))
    }

    /// Angle left to turn to a heading, the way round that is free; the other way
    /// is only taken if it is not. `None` if neither is.
    pub(super) fn turn_error(&self, yaw: f64, state: &RobotState) -> Option<f64> {
        let error = self.yaw_error(yaw, state);
        if self.shape.is_none() {
            return Some(error);
        }
        let p = state.pose;
        let free = |side: f64| self.can_turn(p, Self::way_round(error, side));
        // Not to and fro if both are about as long.
        let turning = self.last.1.signum();
        let short = if error < 0.0 { -1.0 } else { 1.0 };
        let first = if error.abs() > 2.6 && self.last.1.abs() > STILL.1 {
            turning
        } else {
            short
        };
        if error.abs() < 0.1 {
            return Some(error);
        }
        let side = [first, -first].into_iter().find(|&s| free(s))?;
        Some(Self::way_round(error, side))
    }

    /// The same turn to the left or right.
    fn way_round(error: f64, side: f64) -> f64 {
        if side * error < 0.0 {
            error + side * std::f64::consts::TAU
        } else {
            error
        }
    }

    /// Whether the robot can turn this far without touching a point of the last
    /// scan, an obstacle of the local costmap or a zone to keep out of.
    fn can_turn(&self, p: Pose2D, by: f64) -> bool {
        let near = self.obstacles_near(p, self.reach() + self.local.costmap().resolution());
        let corners = self.config.corners();
        let zones = !self.zones.is_empty() && !touches_zone(&self.zones, corners, p);
        let fits = |yaw: f64| {
            let there = Pose2D::new(p.x, p.y, yaw);
            !self.touches(&near, yaw) && !(zones && touches_zone(&self.zones, corners, there))
        };
        // The headings that the planner knows, and the last.
        let step = std::f64::consts::TAU / HEADINGS as f64;
        let steps = (by.abs() / step) as usize;
        (1..=steps).all(|k| {
            let yaw = p.yaw + by.signum() * step * k as f64;
            fits(HeadingMask::angle(HeadingMask::index(yaw)))
        }) && fits(p.yaw + by)
    }

    /// Whether the corners are clear of everything at this pose.
    pub(super) fn corners_fit(&self, p: Pose2D) -> bool {
        self.shape.as_ref().map_or(true, |s| {
            cell_of(self.local.costmap(), p.x, p.y).is_some_and(|c| s.local.is_free(c, p.yaw))
        })
    }

    /// The same all along a way through the global costmap.
    pub(super) fn corners_fit_along(&self, way: &[Pose2D]) -> bool {
        self.shape.as_ref().map_or(true, |s| {
            way.iter().all(|p| {
                cell_of(self.global.costmap(), p.x, p.y).is_some_and(|c| s.global.is_free(c, p.yaw))
            })
        })
    }

    /// Where the robot could get to by a global costmap like this, as told by
    /// [`OrientedPlanner::reachable`], with what it could touch there.
    pub(super) fn reachable_with_corners(
        &self,
        map: &Costmap2D,
        blocked: &[bool],
        start: Pose2D,
    ) -> Option<(HeadingMask, Vec<u16>)> {
        let shape = self.shape.as_ref()?;
        let mut mask = shape.global.clone();
        mask.update(map, false, |c| blocked[c]);
        let seen = shape.planner.reachable(map, &mask, start).ok()?;
        Some((mask, seen))
    }
}
