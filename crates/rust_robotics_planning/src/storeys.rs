//! Between storeys, on foot over ramps and stairs or by lift, whichever is sooner.
//!
//! The ways are those of a [`SurfaceMap`], where nothing joins the landings of a lift. A
//! [`route`] takes a [`Lift`] for a way of its own kind and says what to do one after the
//! other: go to its doors, ride, go on. To call it and to press its buttons is another
//! matter, for an arm or for the building.
//!
//! ```
//! use rust_robotics_core::{Point3D, RoboticsResult};
//! use rust_robotics_planning::storeys::{route, Landing, Lift, Pace, Stage};
//! use rust_robotics_planning::surface_map::{SurfaceConfig, SurfaceMap};
//!
//! # fn main() -> RoboticsResult<()> {
//! // Two floors of 6 m x 4 m, 3 m above one another, and nothing between them.
//! let floors = (0..2 * 120 * 80).map(|i| {
//!     let (x, y) = (0.05 * (i / 2 % 120) as f64, 0.05 * (i / 240) as f64);
//!     Point3D::new(x, y, 3.0 * (i % 2) as f64)
//! });
//! let map = SurfaceMap::from_points(floors, SurfaceConfig::default())?;
//! let landing = |z| Landing {
//!     before: Point3D::new(5.0, 2.0, z),
//!     inside: Point3D::new(6.5, 2.0, z),
//! };
//! let lift = Lift { landings: vec![landing(0.0), landing(3.0)], wait: 20.0, ride: 10.0 };
//! let (from, to) = (Point3D::new(1.0, 1.0, 0.0), Point3D::new(1.0, 3.0, 3.0));
//! let route = route(&map, &[lift], from, to, Pace::default())?;
//! assert!(matches!(route.stages[1], Stage::Ride { lift: 0, from: 0, to: 1 }));
//! # Ok(())
//! # }
//! ```

use rust_robotics_core::{Point3D, RoboticsError, RoboticsResult};

use crate::surface_map::SurfaceMap;

/// Where a lift stops.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Landing {
    /// The place in front of its doors, on the ground of the map.
    pub before: Point3D,
    /// The place in the cabin, which does not have to be on the map.
    pub inside: Point3D,
}

/// A lift.
#[derive(Debug, Clone, PartialEq)]
pub struct Lift {
    pub landings: Vec<Landing>,
    /// How long it takes to come and to open its doors, and to get in and out \[s\].
    pub wait: f64,
    /// How long it rides from one landing to the next \[s\].
    pub ride: f64,
}

/// How fast the robot goes \[m/s\].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pace {
    pub level: f64,
    /// Up and down steps, as seen from above.
    pub steps: f64,
}

impl Default for Pace {
    fn default() -> Self {
        Self {
            level: 0.5,
            steps: 0.25,
        }
    }
}

/// One part of a [`Route`].
#[derive(Debug, Clone, PartialEq)]
pub enum Stage {
    /// Go this way over the ground.
    Go(Vec<Point3D>),
    /// Ride the lift of this number between two of its landings.
    Ride { lift: usize, from: usize, to: usize },
}

/// What to do one after the other.
#[derive(Debug, Clone, PartialEq)]
pub struct Route {
    pub stages: Vec<Stage>,
    /// How long it takes, as far as that is known \[s\].
    pub time: f64,
}

/// How long a way takes, and the way.
type OnFoot = (f64, Vec<Point3D>);

/// The soonest way from one place to another. Fails if there is none, by any lift.
pub fn route(
    map: &SurfaceMap,
    lifts: &[Lift],
    from: Point3D,
    to: Point3D,
    pace: Pace,
) -> RoboticsResult<Route> {
    let times = lifts.iter().flat_map(|l| [l.wait, l.ride]);
    let fine = |v: f64| v.is_finite() && v >= 0.0;
    if !(times.into_iter().all(fine) && fine(pace.level) && fine(pace.steps))
        || pace.level == 0.0
        || pace.steps == 0.0
    {
        return Err(RoboticsError::InvalidParameter(
            "times must be finite, and the pace above 0".into(),
        ));
    }
    let on_foot = |from: Point3D, to: Point3D| -> Option<OnFoot> {
        let way = map.plan(from, to).ok()?;
        let time = way.windows(2).map(|w| {
            let flat = (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
            let is_step = (w[1].z - w[0].z).abs() > 0.06 + map.config().max_slope.tan() * flat;
            // Half of a tread belongs to each step.
            let slow = if is_step { 0.3 } else { 0.0 };
            flat / pace.level + slow * (1.0 / pace.steps - 1.0 / pace.level)
        });
        Some((time.sum(), way))
    };
    // The places, first the goal: how soon it is from there, and what to do first.
    let stops = lifts.iter().enumerate();
    let stops: Vec<(usize, usize, Point3D)> = stops
        .flat_map(|(l, lift)| {
            let each = lift.landings.iter().enumerate();
            each.map(move |(k, landing)| (l, k, landing.before))
        })
        .collect();
    let direct = on_foot(from, to);
    // From the start to each landing, and from each to the goal.
    let first: Vec<_> = stops.iter().map(|s| on_foot(from, s.2)).collect();
    let last: Vec<_> = stops.iter().map(|s| on_foot(s.2, to)).collect();
    let ride = |a: usize, b: usize| {
        let lift = &lifts[stops[a].0];
        (stops[a].0 == stops[b].0 && a != b)
            .then(|| lift.wait + lift.ride * stops[a].1.abs_diff(stops[b].1) as f64)
    };
    // Between landings of different lifts on foot, only if there are some.
    let n = stops.len();
    let mut between: Vec<Vec<Option<OnFoot>>> = vec![vec![None; n]; n];
    for a in 0..n {
        for b in 0..n {
            if stops[a].0 != stops[b].0 {
                between[a][b] = on_foot(stops[a].2, stops[b].2);
            }
        }
    }
    // `at[b]` is how soon it steps out of a lift at b, and `(a, w)`: by which landing it
    // got in, and where it got out before that.
    let mut at: Vec<(f64, usize, Option<usize>)> = vec![(f64::INFINITY, 0, None); n];
    for _ in 0..=n {
        let mut same = true;
        for a in 0..n {
            let by_foot = first[a].as_ref().map(|f| (f.0, None));
            let changed = (0..n).filter_map(|w| {
                let walk = between[w][a].as_ref()?;
                at[w].0.is_finite().then(|| (at[w].0 + walk.0, Some(w)))
            });
            let before = by_foot
                .into_iter()
                .chain(changed)
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((soon, came)) = before else { continue };
            for (b, best) in at.iter_mut().enumerate() {
                let there = ride(a, b).map_or(f64::INFINITY, |r| soon + r);
                if there < best.0 - 1e-9 {
                    *best = (there, a, came);
                    same = false;
                }
            }
        }
        if same {
            break;
        }
    }
    let by_lift = (0..n)
        .filter_map(|b| Some((at[b].0 + last[b].as_ref()?.0, b)))
        .filter(|found| found.0.is_finite())
        .min_by(|a, b| a.0.total_cmp(&b.0));
    match (direct, by_lift) {
        (Some((time, way)), best) if best.map_or(true, |b| time <= b.0) => Ok(Route {
            stages: vec![Stage::Go(way)],
            time,
        }),
        (_, Some((time, mut b))) => {
            let mut stages = Vec::new();
            stages.extend(last[b].as_ref().map(|l| Stage::Go(l.1.clone())));
            loop {
                let (_, a, came) = at[b];
                stages.push(Stage::Ride {
                    lift: stops[a].0,
                    from: stops[a].1,
                    to: stops[b].1,
                });
                let walk = match came {
                    Some(w) => between[w][a].as_ref(),
                    None => first[a].as_ref(),
                };
                stages.extend(walk.map(|w| Stage::Go(w.1.clone())));
                match came {
                    Some(w) => b = w,
                    None => break,
                }
            }
            stages.reverse();
            Ok(Route { stages, time })
        }
        _ => Err(RoboticsError::PlanningError(format!(
            "there is no way from ({:.2}, {:.2}, {:.2}) to ({:.2}, {:.2}, {:.2}), by lift either",
            from.x, from.y, from.z, to.x, to.y, to.z
        ))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface_map::SurfaceConfig;

    /// Three floors, 3 m above one another. Stairs only between the lower two, at y > 3.
    fn house(max_step: f64) -> SurfaceMap {
        let mut points = Vec::new();
        for i in 0..240 {
            for j in 0..100 {
                let (x, y) = (0.05 * f64::from(i) + 0.02, 0.05 * f64::from(j) + 0.02);
                let on_stairs = y > 3.0 && x > 4.0 && x < 4.0 + 18.0 * 0.29;
                points.push(Point3D::new(x, y, 0.0));
                if on_stairs {
                    let k = ((x - 4.0) / 0.29).floor() + 1.0;
                    points.push(Point3D::new(x, y, k * 3.0 / 18.0));
                } else {
                    points.push(Point3D::new(x, y, 3.0));
                }
                points.push(Point3D::new(x, y, 6.0));
            }
        }
        let config = SurfaceConfig {
            resolution: 0.05,
            max_step,
            ..Default::default()
        };
        SurfaceMap::from_points(points, config).unwrap()
    }

    fn lift(x: f64, floors: &[f64], wait: f64) -> Lift {
        let landing = |z: &f64| Landing {
            before: Point3D::new(x, 1.0, *z),
            inside: Point3D::new(x, -1.0, *z),
        };
        Lift {
            landings: floors.iter().map(landing).collect(),
            wait,
            ride: 5.0,
        }
    }

    fn rides(route: &Route) -> Vec<(usize, usize, usize)> {
        let all = route.stages.iter().filter_map(|s| match s {
            Stage::Ride { lift, from, to } => Some((*lift, *from, *to)),
            Stage::Go(_) => None,
        });
        all.collect()
    }

    #[test]
    fn takes_the_stairs_or_the_lift() {
        let (a, b) = (Point3D::new(2.0, 4.0, 0.0), Point3D::new(10.5, 4.0, 3.0));
        let find = |step: f64, lifts: &[Lift]| route(&house(step), lifts, a, b, Pace::default());
        let slow = [lift(6.0, &[0.0, 3.0, 6.0], 60.0)];
        let mut fast = [lift(6.0, &[0.0, 3.0, 6.0], 0.0)];
        fast[0].ride = 1.0;
        // About 9 m, 5 of it on steps.
        let on_foot = find(0.18, &slow).unwrap();
        assert_eq!(rides(&on_foot), []);
        assert!((on_foot.time - 28.0).abs() < 4.0, "{}", on_foot.time);
        assert_eq!(rides(&find(0.18, &fast).unwrap()), [(0, 0, 1)]);
        // Wheels have no choice, and without a lift no way.
        assert_eq!(rides(&find(0.04, &slow).unwrap()), [(0, 0, 1)]);
        assert!(find(0.04, &[]).is_err());
    }

    #[test]
    fn changes_from_one_lift_to_another() {
        let map = house(0.04);
        let lifts = [lift(2.0, &[0.0, 3.0], 10.0), lift(9.0, &[3.0, 6.0], 10.0)];
        let (a, b) = (Point3D::new(1.0, 2.0, 0.0), Point3D::new(10.5, 2.0, 6.0));
        let found = route(&map, &lifts, a, b, Pace::default()).unwrap();
        assert_eq!(rides(&found), [(0, 0, 1), (1, 0, 1)]);
        let Stage::Go(way) = &found.stages[2] else {
            panic!("{:?}", found.stages)
        };
        assert!(way.iter().all(|p| (p.z - 3.0).abs() < 0.01));
        assert_eq!(found.stages.len(), 5);
    }
}
