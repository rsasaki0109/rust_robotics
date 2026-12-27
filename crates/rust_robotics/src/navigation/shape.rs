//! Robots that are not round: whether there is room depends on their heading.

use super::*;
use rust_robotics_planning::costmap::{HeadingMask, OrientedPlanner, OrientedPlannerConfig};

/// Within this distance of something the robot is close to it \[m\].
const CLOSE: f64 = 0.08;
/// Turns on the spot of this much or more are made before going on, smaller
/// ones on the way \[rad\]. They are over once it is this close.
const LINE_UP: (f64, f64) = (0.6, 0.12);
/// A stretch ends this close to its end, or this close to it but past it \[m\].
const STRETCH_END: (f64, f64) = (0.08, 0.25);
/// The direction of a path is taken over so many points to either side.
const ALONG: usize = 3;

/// A part of the path that is driven in one go.
#[derive(Debug, Clone, PartialEq)]
struct Stretch {
    points: Vec<Point2D>,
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
        let mask = HeadingMask::new(footprint, CLOSE, resolution)?;
        Ok(Some(Self {
            reach: footprint.circumscribed_radius(),
            global: mask.clone(),
            local: mask,
            closed: None,
            rough: CostmapPlanner::new(config.planner.clone())?,
            planner: OrientedPlanner::new(Self::planner_config(config))?,
            poses: Vec::new(),
            stretches: VecDeque::new(),
        }))
    }

    fn planner_config(config: &NavigatorConfig) -> OrientedPlannerConfig {
        let defaults = OrientedPlannerConfig::default();
        OrientedPlannerConfig {
            cells: config.planner.clone(),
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
            if let Some(yaw) = yaw.filter(|_| k == last) {
                mask.turn(cell, heading, yaw)?;
            }
        }
        poses.push(Pose2D::new(p.x, p.y, heading));
        before = heading;
    }
    Some(poses)
}

/// Cut a path where the robot changes between forwards and backwards or turns on
/// the spot.
fn stretches(start: f64, poses: &[Pose2D], tight: bool) -> VecDeque<Stretch> {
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
        let turned = normalize_angle(b.yaw - before).abs() >= LINE_UP.0;
        let turned = turned && (tight || !all.is_empty());
        let point = |p: Pose2D| Point2D::new(p.x, p.y);
        match all.back_mut() {
            Some(s) if s.backward == backward && !turned => s.points.push(point(b)),
            _ => all.push_back(Stretch {
                points: vec![point(a), point(b)],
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
        let yaw = self.goals.front().and_then(|g| g.yaw);
        let Some(shape) = &mut self.shape else {
            return Err(invalid("the robot is round"));
        };
        let map = self.global.costmap();
        let start = out.map_or(pose, |p| {
            Pose2D::new(p.x, p.y, (p.y - pose.y).atan2(p.x - pose.x))
        });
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
        let plan =
            rough.and_then(|rough| {
                // The goal's heading matters at the goal only.
                let yaw = yaw.filter(|_| cell_of(map, goal.x, goal.y).is_some());
                if let Some(poses) = follow(map, &shape.global, start, &rough.points, yaw) {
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
                // Turns are told by the headings before and after.
                poses.dedup_by(|b, a| (a.x, a.y) == (b.x, b.y));
                poses.extend(rough.points[known..].windows(2).map(|w| {
                    Pose2D::new(w[1].x, w[1].y, (w[1].y - w[0].y).atan2(w[1].x - w[0].x))
                }));
                Ok(poses)
            });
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
            None => stretches(pose.yaw, &shape.poses, tight),
        };
        Ok(kept)
    }

    /// Give the controller the present stretch of the path.
    pub(super) fn follow_stretch(&mut self) -> bool {
        let stretch = self.shape.as_ref().and_then(|s| s.stretches.front());
        let (points, backward) = match stretch {
            Some(s) => (&s.points, s.backward),
            None => (&self.path, false),
        };
        self.controller.set_backward(backward);
        self.controller.set_path(points).is_ok()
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

    /// The command to turn on the spot before going on, if it has to. Goes on to
    /// the next stretch at the end of the last one.
    pub(super) fn line_up(&mut self, state: &RobotState) -> Option<(f64, f64)> {
        let shape = self.shape.as_mut()?;
        let p = state.pose;
        if let [first, _, ..] = shape.stretches.make_contiguous() {
            if let [.., a, end] = first.points[..] {
                let away = (end.x - p.x).hypot(end.y - p.y);
                let past = (p.x - end.x) * (end.x - a.x) + (p.y - end.y) * (end.y - a.y) >= 0.0;
                if away <= STRETCH_END.0 || past && away <= STRETCH_END.1 {
                    shape.stretches.pop_front();
                    self.follow_stretch();
                }
            }
        }
        let shape = self.shape.as_ref()?;
        let yaw = shape.stretches.front()?.yaw?;
        let error = self.turn_error(yaw, state);
        if error.map_or(true, |e| e.abs() <= LINE_UP.1) {
            // Done, or no room: the controller may find a way.
            self.replan |= error.is_none();
            if let Some(s) = self.shape.as_mut().and_then(|s| s.stretches.front_mut()) {
                s.yaw = None;
            }
            return None;
        }
        Some(self.face_by(error?))
    }

    /// Angle left to turn to a heading, the way round that is free; the other way
    /// is only taken if it is not. `None` if neither is.
    pub(super) fn turn_error(&self, yaw: f64, state: &RobotState) -> Option<f64> {
        let error = self.yaw_error(yaw, state);
        let Some(shape) = &self.shape else {
            return Some(error);
        };
        let map = self.local.costmap();
        let p = state.pose;
        let cell = cell_of(map, p.x, p.y)?;
        // Not to and fro if both are about as long.
        let turning = self.last.1.signum();
        if error.abs() > 2.6 && self.last.1.abs() > STILL.1 && error * turning < 0.0 {
            let bits = HeadingMask::sweep(p.yaw, yaw, turning);
            if shape.local.blocked()[cell] & bits == 0 {
                return Some(error + turning * std::f64::consts::TAU);
            }
        }
        let side = shape.local.turn(cell, p.yaw, yaw)?;
        Some(if side * error < 0.0 && error.abs() > 0.1 {
            error + side * std::f64::consts::TAU
        } else {
            error
        })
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
