use rust_robotics_core::{Path2D, Point2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{Costmap2D, INSCRIBED_INFLATED_OBSTACLE};
use super::planner::CostmapPlanner;
use super::route_graph::{GoalRoutes, RouteGraph};

/// Parameters of [`RouteKeeper`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteKeeperConfig {
    /// A new plan counts as another route when its length differs from what
    /// is left of the current one by more than this factor...
    pub length_ratio: f64,
    /// ...and by more than this \[m\].
    pub length_margin: f64,
    /// Another route must be proposed this long before it is taken \[s\].
    pub patience: f64,
}

impl Default for RouteKeeperConfig {
    fn default() -> Self {
        Self {
            length_ratio: 1.3,
            length_margin: 1.0,
            patience: 3.0,
        }
    }
}

/// Replans without flip-flopping between routes.
///
/// In a costmap built from noisy scans a narrow passage opens and closes
/// from one update to the next. A planner called on each of them sends the
/// robot back and forth between the passage and the long way round. This
/// wrapper takes plans along the current route at once, but changes to
/// another route, or gives up, only when the planner insists.
#[derive(Debug, Clone)]
pub struct RouteKeeper {
    config: RouteKeeperConfig,
    planner: CostmapPlanner,
    current: Option<(Point2D, Path2D)>,
    /// When the planner first disagreed with the current route.
    doubt: Option<f64>,
    given_up: Option<Point2D>,
}

impl RouteKeeper {
    /// Fails if a parameter is out of range.
    pub fn new(planner: CostmapPlanner, config: RouteKeeperConfig) -> RoboticsResult<Self> {
        let valid = |v: f64, low: f64| v.is_finite() && v >= low;
        if !(valid(config.length_ratio, 1.0)
            && valid(config.length_margin, 0.0)
            && valid(config.patience, 0.0))
        {
            return Err(RoboticsError::InvalidParameter(
                "route keeper parameters are out of range".to_string(),
            ));
        }
        Ok(Self {
            config,
            planner,
            current: None,
            doubt: None,
            given_up: None,
        })
    }

    /// Forget the current route; the next plan is taken as it is.
    pub fn reset(&mut self) {
        self.current = None;
        self.doubt = None;
    }

    /// Where the route that the last call of [`plan`](Self::plan) gave up for
    /// a longer one was blocked. `None` if it gave up none.
    pub fn given_up(&self) -> Option<Point2D> {
        self.given_up
    }

    /// Plan from `start` to `goal` at `time` \[s\] and return the path to
    /// follow: the new plan, or what is left of the current route.
    pub fn plan(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
        time: f64,
    ) -> RoboticsResult<Path2D> {
        let plan = self.planner.plan(costmap, start, goal);
        self.keep(costmap, start, goal, time, plan)
    }

    /// Like [`plan`](Self::plan) for a costmap that shows only a part of the
    /// map: the goal of `routes` may lie beyond it. The path is worked out as
    /// far as the edge of the costmap. From there on it only shows where the
    /// route goes; see [`RouteGraph::beyond`].
    pub fn plan_beyond(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        graph: &RouteGraph,
        routes: &GoalRoutes,
        margin: f64,
        time: f64,
    ) -> RoboticsResult<Path2D> {
        let exits = graph.exits(routes, costmap, margin);
        let plan = self
            .planner
            .plan_beyond(costmap, start, routes.goal(), &exits)
            .map(|(mut path, _, exit)| {
                if let Some(exit) = exit {
                    path.points.extend(graph.beyond(routes, &exits[exit]));
                }
                path
            });
        self.keep(costmap, start, routes.goal(), time, plan)
    }

    /// The path to follow, given the `plan` that some other planner made from
    /// `start` to `goal` at `time` \[s\].
    pub fn keep(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
        time: f64,
        plan: RoboticsResult<Path2D>,
    ) -> RoboticsResult<Path2D> {
        if self.current.as_ref().is_some_and(|(g, _)| *g != goal) {
            self.reset();
        }
        self.given_up = None;
        if let Some((_, current)) = &self.current {
            let left = remaining(current, start);
            let same_route = plan.as_ref().is_ok_and(|p| {
                let (a, b) = (length(&p.points), length(&left.points));
                let (short, long) = (a.min(b), a.max(b));
                long <= short * self.config.length_ratio
                    || long - short <= self.config.length_margin
            });
            if !same_route && left.points.len() >= 2 {
                let since = *self.doubt.get_or_insert(time);
                if time - since < self.config.patience {
                    return Ok(left);
                }
                let longer = |p: &Path2D| length(&p.points) > length(&left.points);
                if plan.as_ref().is_ok_and(longer) {
                    let blocked = |p: &&Point2D| {
                        let cost = costmap.cost_at_world(p.x, p.y);
                        cost.is_some_and(|c| c >= INSCRIBED_INFLATED_OBSTACLE)
                    };
                    self.given_up = left.points.iter().find(blocked).copied();
                }
            }
        }
        self.doubt = None;
        match plan {
            Ok(path) => {
                self.current = Some((goal, path.clone()));
                Ok(path)
            }
            Err(e) => {
                self.current = None;
                Err(e)
            }
        }
    }
}

fn length(points: &[Point2D]) -> f64 {
    points
        .windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .sum()
}

/// The path from its point closest to `from` onwards.
fn remaining(path: &Path2D, from: Point2D) -> Path2D {
    let d2 = |p: &Point2D| (p.x - from.x).powi(2) + (p.y - from.y).powi(2);
    let closest = (0..path.points.len())
        .min_by(|&a, &b| d2(&path.points[a]).total_cmp(&d2(&path.points[b])))
        .unwrap_or(0);
    Path2D::from_points(path.points[closest..].to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::{CostmapPlannerConfig, LETHAL_OBSTACLE};

    /// A wall with a passage near the straight line and one far from it.
    fn map(near_open: bool, far_open: bool) -> Costmap2D {
        let mut map = Costmap2D::new(60, 60, 0.1, 0.0, 0.0, 0).unwrap();
        for y in 0..60 {
            let open = (near_open && (8..12).contains(&y)) || (far_open && y >= 52);
            if !open {
                map.set_cost(30, y, LETHAL_OBSTACLE);
            }
        }
        map
    }

    fn keeper() -> RouteKeeper {
        let planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        RouteKeeper::new(planner, RouteKeeperConfig::default()).unwrap()
    }

    const START: Point2D = Point2D { x: 1.05, y: 1.05 };
    const GOAL: Point2D = Point2D { x: 5.05, y: 1.05 };

    #[test]
    fn a_passage_that_flickers_does_not_change_the_route() {
        let mut keeper = keeper();
        for k in 0..10 {
            let map = map(k % 2 == 0, true);
            let path = keeper.plan(&map, START, GOAL, f64::from(k)).unwrap();
            assert!(length(&path.points) < 5.0, "step {k}");
        }
    }

    #[test]
    fn a_passage_that_stays_closed_is_given_up() {
        let mut keeper = keeper();
        let first = keeper.plan(&map(true, true), START, GOAL, 0.0).unwrap();
        for time in [1.0, 2.0, 3.0] {
            let path = keeper.plan(&map(false, true), START, GOAL, time).unwrap();
            assert_eq!(path, first);
        }
        let path = keeper.plan(&map(false, true), START, GOAL, 4.0).unwrap();
        assert!(length(&path.points) > 9.0);
        let blocked = keeper.given_up().unwrap();
        assert!((blocked.x - 3.0).abs() < 0.2, "{blocked:?}");
        // Taking the short way again gives nothing up.
        for time in [5.0, 6.0, 7.0, 8.0] {
            keeper.plan(&map(true, true), START, GOAL, time).unwrap();
            assert_eq!(keeper.given_up(), None);
        }
    }

    #[test]
    fn failures_are_reported_once_they_persist() {
        let mut keeper = keeper();
        assert!(keeper.plan(&map(false, false), START, GOAL, 0.0).is_err());
        keeper.plan(&map(true, false), START, GOAL, 1.0).unwrap();
        assert!(keeper.plan(&map(false, false), START, GOAL, 2.0).is_ok());
        assert!(keeper.plan(&map(false, false), START, GOAL, 5.0).is_err());
        assert!(keeper.plan(&map(false, false), START, GOAL, 5.5).is_err());
        // Another goal is another route from the start.
        keeper.plan(&map(true, false), START, GOAL, 6.0).unwrap();
        let near = Point2D::new(1.05, 2.05);
        let path = keeper.plan(&map(true, false), START, near, 7.0).unwrap();
        assert!(length(&path.points) < 1.2);
    }
}
