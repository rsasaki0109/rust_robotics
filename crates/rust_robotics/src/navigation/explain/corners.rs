//! What is wrong for a robot that is not round: there is room for a circle
//! inside of it, but not for its corners.

use super::*;
use rust_robotics_planning::costmap::{HeadingMask, OrientedPlanner, HEADINGS};

/// Most things to clear away that are looked for.
const MOST: usize = 5;

/// A heading that is suggested fits also if it is off by this \[rad\].
const EASY: f64 = 0.2;

/// The costmap as a robot with corners sees it.
struct Place<'a> {
    ways: Ways,
    /// Without costs: what is in the way is told apart from it.
    blank: Costmap2D,
    pose: Pose2D,
    goal: Goal,
    footprint: &'a Footprint,
}

/// Where it can get to if some cells are blocked.
struct Reach {
    mask: HeadingMask,
    seen: Vec<u16>,
}

impl Reach {
    /// Whether it can be in this cell with the heading, coming from the start.
    fn arrives(&self, cell: usize, yaw: Option<f64>) -> bool {
        OrientedPlanner::arrives(&self.mask, cell, self.seen[cell], yaw)
    }

    /// Whether it could be there if it got there.
    fn fits(&self, cell: usize, yaw: Option<f64>) -> bool {
        OrientedPlanner::arrives(&self.mask, cell, u16::MAX, yaw)
    }
}

impl Place<'_> {
    fn reach(&self, navigator: &Navigator, blocked: &[bool]) -> Option<Reach> {
        let reach = navigator.reachable_with_corners(&self.blank, blocked, self.pose)?;
        let (mask, seen) = reach;
        Some(Reach { mask, seen })
    }

    /// The nearest cell to another for which something holds.
    fn nearest(&self, to: usize, within: f64, good: impl Fn(usize) -> bool) -> Option<usize> {
        let cells = 0..self.blank.data().len();
        let away = |c: &usize| self.ways.away(*c, to);
        let near = cells.filter(|c| away(c) <= within && good(*c));
        near.min_by(|a, b| away(a).total_cmp(&away(b)))
    }

    /// The blocked cell that is deepest inside of the robot at this pose, or the
    /// nearest to its outline.
    fn touched(&self, blocked: &[bool], pose: Pose2D) -> Option<usize> {
        let (sin, cos) = pose.yaw.sin_cos();
        let depth = |c: usize| {
            let p = self.ways.point(c);
            let (dx, dy) = (p.x - pose.x, p.y - pose.y);
            let there = Point2D::new(cos * dx + sin * dy, cos * dy - sin * dx);
            self.footprint.distance(there)
        };
        let all = (0..blocked.len()).filter(|&c| blocked[c]);
        all.map(|c| (c, depth(c)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(c, _)| c)
    }
}

impl Navigator {
    /// Like [`look_at_map`](Self::look_at_map), once that has found nothing, for
    /// a robot that is not round.
    pub(super) fn look_at_corners(
        &self,
        goal: Goal,
        pose: Pose2D,
        seen: Option<&[u8]>,
        problems: &mut Vec<(Reason, Vec<Fix>)>,
    ) {
        let Some(footprint) = self.config.footprint.as_ref() else {
            return;
        };
        let known = self.known();
        let unknown = !self.config.planner.allow_unknown;
        let blocks = |c: u8| c == LETHAL_OBSTACLE || (c == NO_INFORMATION && unknown);
        let walls: Vec<bool> = known.data().iter().map(|&c| blocks(c)).collect();
        let zone = self.closed(&known);
        let was_seen = |c: usize| seen.is_some_and(|s| s[c] == LETHAL_OBSTACLE);
        let cells = 0..walls.len();
        let fixed: Vec<bool> = cells.clone().map(|c| walls[c] || zone[c]).collect();
        let things: Vec<bool> = cells.clone().map(|c| walls[c] || was_seen(c)).collect();
        let all: Vec<bool> = cells.map(|c| fixed[c] || things[c]).collect();
        let what = |c: usize| match known.data()[c] {
            _ if zone[c] && !walls[c] => Obstacle::Zone,
            cost if walls[c] => what_is_known(cost),
            _ => Obstacle::Seen,
        };
        let place = Place {
            ways: Ways::new(&known, self.config.robot_radius),
            blank: known.same_geometry(),
            pose,
            goal,
            footprint,
        };
        let ways = &place.ways;
        let here = ways.cell(Point2D::new(pose.x, pose.y));
        let (Some(here), Some(end)) = (here, ways.cell(goal.position)) else {
            return;
        };
        let Some(now) = place.reach(self, &all) else {
            return;
        };
        let tolerance = self
            .config
            .planner
            .tolerance
            .max(self.config.goal_tolerance);
        let fits = |c: usize| now.fits(c, goal.yaw);
        let arrives = |c: usize| now.arrives(c, goal.yaw);
        let arrived = place.nearest(end, tolerance, arrives).is_some();

        if !now.mask.is_free(here, pose.yaw) && (!arrived || self.standing_still()) {
            // Where it can turn as it likes, and go on to the goal.
            let turns = |c: usize| now.mask.blocked()[c] == 0;
            let out = place.nearest(here, NEARBY, turns);
            let on = out.filter(|&c| {
                let from = Place {
                    pose: Pose2D::new(ways.point(c).x, ways.point(c).y, pose.yaw),
                    ways: Ways::new(&known, self.config.robot_radius),
                    blank: place.blank.clone(),
                    ..place
                };
                let then = from.reach(self, &all);
                then.is_some_and(|r| {
                    let there = |c: usize| r.arrives(c, goal.yaw);
                    place.nearest(end, tolerance, there).is_some()
                })
            });
            if let Some(cell) = place.touched(&all, pose) {
                let fixes = on.map(|c| Fix::MoveRobot(ways.point(c)));
                problems.push((
                    Reason::CornerBlocked {
                        by: what(cell),
                        at: ways.point(cell),
                    },
                    fixes.into_iter().collect(),
                ));
            }
        }
        if arrived {
            return;
        }

        let instead = place.nearest(end, f64::INFINITY, arrives);
        let instead = instead.map(|c| Fix::MoveGoal(ways.point(c)));
        let open = |things_only: bool| {
            let (left, gone) = if things_only {
                (&fixed, &things)
            } else {
                (&things, &zone)
            };
            self.clear_corners(&place, left, gone, &all, tolerance)
        };
        let clear = open(true).map(Fix::Clear);
        let zones = zone.contains(&true).then(|| open(false)).flatten();
        let zones = zones.map(Fix::OpenZones);
        let ways_out = |first: Option<Fix>| {
            let fixes = first.into_iter().chain(clear).chain(zones).chain(instead);
            fixes.collect::<Vec<Fix>>()
        };

        if place.nearest(end, tolerance, fits).is_none() {
            // The nearest heading that it can have there, not just barely if
            // there is such a one.
            let turned = goal.yaw.and_then(|yaw| {
                let can = |other: f64| {
                    let there = |c: usize| now.arrives(c, Some(other));
                    place.nearest(end, tolerance, there).is_some()
                };
                let headings: Vec<f64> = (0..HEADINGS)
                    .map(HeadingMask::angle)
                    .filter(|&h| can(h))
                    .collect();
                let well = |h: &&f64| can(**h - EASY) && can(**h + EASY);
                let nearest = |a: &&f64, b: &&f64| {
                    let off = |y: f64| normalize_angle(y - yaw).abs();
                    off(**a).total_cmp(&off(**b))
                };
                let best = headings.iter().filter(well).min_by(nearest);
                best.or_else(|| headings.iter().min_by(nearest)).copied()
            });
            let there = Pose2D::new(
                goal.position.x,
                goal.position.y,
                goal.yaw.unwrap_or(pose.yaw),
            );
            let Some(cell) = place.touched(&all, there) else {
                return;
            };
            let reason = Reason::HeadingBlocked {
                yaw: goal.yaw,
                by: what(cell),
                at: ways.point(cell),
            };
            let turned = turned.map(|yaw| Fix::TurnGoal(normalize_angle(yaw)));
            problems.push((reason, ways_out(turned)));
            return;
        }
        // Where the way is shut that a round robot would take.
        let room = ways.room(&all);
        let way = ways.widest(&room, here, end).2;
        let last = way.iter().rposition(|&c| now.seen[c] != 0).unwrap_or(0);
        let shut = way[(last + 1).min(way.len() - 1)];
        let (cell, _) = ways.obstacle(&all, shut);
        let reason = Reason::NoRoomToTurn {
            by: what(cell),
            at: ways.point(shut),
        };
        problems.push((reason, ways_out(None)));
    }

    /// Which of the things `loose` have to go, with only `fixed` sure to stay, for
    /// the robot to get to the goal.
    fn clear_corners(
        &self,
        place: &Place<'_>,
        fixed: &[bool],
        loose: &[bool],
        all: &[bool],
        tolerance: f64,
    ) -> Option<Vec<Point2D>> {
        let ways = &place.ways;
        let end = ways.cell(place.goal.position)?;
        let there = |reach: &Reach| {
            let arrives = |c: usize| reach.arrives(c, place.goal.yaw);
            place.nearest(end, tolerance, arrives).is_some()
        };
        if !there(&place.reach(self, fixed)?) {
            return None;
        }
        let gone = |left: &[bool]| -> Vec<bool> {
            let cells = left.iter().zip(fixed).zip(loose);
            cells.map(|((l, f), g)| *l && !f && *g).collect()
        };
        let mut left = all.to_vec();
        let mut blobs = Vec::new();
        // First everything near the way, one after the other.
        loop {
            let now = place.reach(self, &left)?;
            if there(&now) {
                break;
            }
            let set = gone(&left);
            if blobs.len() == MOST || !set.contains(&true) {
                return None;
            }
            // What is nearest to where it gets to and to the goal.
            let seen = |c: usize| now.seen[c] != 0;
            let edge = place.nearest(end, f64::INFINITY, seen)?;
            let near = (0..set.len()).filter(|&c| set[c]).min_by(|&a, &b| {
                let far = |c: usize| ways.away(c, edge) + 0.5 * ways.away(c, end);
                far(a).total_cmp(&far(b))
            })?;
            let blob = ways.together(&set, near);
            blob.iter().for_each(|&c| left[c] = false);
            blobs.push(blob);
        }
        if blobs.is_empty() {
            // It is not for these things that it could not turn.
            return None;
        }
        // Then what turns out not to matter is put back.
        for k in (0..blobs.len()).rev() {
            let mut with = left.clone();
            blobs[k].iter().for_each(|&c| with[c] = true);
            if blobs.len() > 1 && there(&place.reach(self, &with)?) {
                left = with;
                blobs.remove(k);
            }
        }
        let middle = |blob: &Vec<usize>| {
            let n = blob.len() as f64;
            let sum = blob.iter().fold((0.0, 0.0), |s, &c| {
                let p = ways.point(c);
                (s.0 + p.x, s.1 + p.y)
            });
            Point2D::new(sum.0 / n, sum.1 / n)
        };
        Some(blobs.iter().map(middle).collect())
    }
}
