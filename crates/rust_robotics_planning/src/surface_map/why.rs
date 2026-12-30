//! Why there is no way over the ground, and what would open one.

use std::collections::HashSet;
use std::fmt;

use super::*;

/// Limits are tried as far as this: slope \[rad\], step \[m\], and the least radius
/// \[m\] and height above the step \[m\].
const STEEPEST: f64 = 0.8;
const HIGHEST: f64 = 0.22;
const THINNEST: f64 = 0.05;
const LOWEST: f64 = 0.1;
/// How closely the limit that is enough is looked for, as a share of the range.
const FINE: usize = 6;
/// How far from a goal without a place another one is looked for \[m\].
const NEARBY: f64 = 3.0;
/// The ground is tried smoothed by these \[m\], besides what was measured.
const SCATTERS: [f64; 2] = [0.05, 0.1];
/// Ground of which more cells have points is not in patches.
const FILLED: f64 = 0.9;

/// What a robot can do, or how large it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Limit {
    /// [`SurfaceConfig::max_slope`] \[rad\].
    Slope,
    /// [`SurfaceConfig::max_step`] \[m\].
    Step,
    /// [`SurfaceConfig::robot_height`] \[m\].
    Height,
    /// [`SurfaceConfig::robot_radius`] \[m\].
    Radius,
}

impl Limit {
    const ALL: [Self; 4] = [Self::Slope, Self::Step, Self::Height, Self::Radius];

    /// What it is in this configuration.
    pub fn of(self, config: &SurfaceConfig) -> f64 {
        match self {
            Self::Slope => config.max_slope,
            Self::Step => config.max_step,
            Self::Height => config.robot_height,
            Self::Radius => config.robot_radius,
        }
    }

    fn set(self, config: &mut SurfaceConfig, value: f64) {
        match self {
            Self::Slope => config.max_slope = value,
            Self::Step => config.max_step = value,
            Self::Height => config.robot_height = value,
            Self::Radius => config.robot_radius = value,
        }
    }

    /// As far as it is worth trying.
    fn furthest(self, config: &SurfaceConfig) -> f64 {
        let now = self.of(config);
        match self {
            Self::Slope => now.max(STEEPEST),
            Self::Step => now.max(HIGHEST.min(0.8 * config.robot_height)),
            Self::Height => now.min(config.max_step + LOWEST),
            Self::Radius => now.min(THINNEST),
        }
    }
}

/// A limit that is in the way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shortfall {
    pub limit: Limit,
    /// The worst place on the way that would be open otherwise.
    pub at: Point3D,
    /// What is there: the slope \[rad\], the height of the step, the room above the
    /// ground, or half the width of the passage \[m\].
    pub found: f64,
    /// The limit as it is.
    pub limited: f64,
    /// With this limit, and those of the others that are named, there is a way.
    pub enough: f64,
}

/// Why there is no way.
#[derive(Debug, Clone, PartialEq)]
pub enum NoWay {
    /// There is no ground where the robot is said to be, but there is at
    /// `nearest`.
    NoGroundAtStart {
        at: Point3D,
        nearest: Option<Point3D>,
    },
    /// The robot has no place at the goal. It has at `nearest`.
    NoPlaceAtGoal {
        at: Point3D,
        /// From there to where the ground ends \[m\], if there is ground.
        to_edge: Option<f64>,
        nearest: Option<Point3D>,
    },
    /// Something that is not on the map shuts the way there.
    Taken { at: Point3D },
    /// All of these limits are in the way. With those of `config` there is one;
    /// only take them if the robot can do that.
    Limits {
        short: Vec<Shortfall>,
        config: SurfaceConfig,
    },
    /// The ground that can be reached ends, whatever the limits, and that around
    /// the goal begins elsewhere. These are the closest places of both. Maybe
    /// points are missing between them.
    GroundEnds { at: Point3D, beyond: Point3D },
}

/// What the map itself may have to do with it: there is a way if the points are
/// taken otherwise. Each of these is enough alone, and was tried.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MapFault {
    /// With [all of the ground smoothed](SurfaceConfig::scatter), as `config` says.
    Rough {
        /// Where the way was shut before.
        at: Point3D,
        /// It has to be smoothed by so much \[m\].
        scatter: f64,
        /// The highest step that is smoothed away on the way, and where \[m\]. If that
        /// is a kerb, the robot cannot go there.
        step: f64,
        step_at: Point3D,
        config: SurfaceConfig,
    },
    /// In larger cells, as `config` says.
    Patchy {
        /// The worst place where the way was shut before.
        at: Point3D,
        /// The share of cells below the robot there that have a point of the ground.
        filled: f64,
        /// Side of the cells as they are \[m\].
        resolution: f64,
        config: SurfaceConfig,
    },
}

impl MapFault {
    /// With this there is a way, for [`SurfaceMap::with_config`].
    pub fn config(&self) -> &SurfaceConfig {
        match self {
            Self::Rough { config, .. } | Self::Patchy { config, .. } => config,
        }
    }
}

impl fmt::Display for MapFault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rough {
                at,
                scatter,
                step,
                step_at,
                ..
            } => write!(
                f,
                "or the map is rough: at {} the ground falls into parts, since its points are not at one height; with all of it smoothed by {:.0} cm there is a way. Only do that if there are no kerbs: at {} it goes over {:.0} cm",
                place(*at),
                100.0 * scatter,
                place(*step_at),
                100.0 * step
            ),
            Self::Patchy {
                at,
                filled,
                resolution,
                config,
            } => write!(
                f,
                "or the map is in patches: below the robot at {} only {:.0} % of the cells of {:.0} cm have points of the ground; in cells of {:.0} cm there is a way. Look at that place first: nobody knows what is there, and it may be a hole",
                place(*at),
                100.0 * filled,
                100.0 * resolution,
                100.0 * config.resolution
            ),
        }
    }
}

impl fmt::Display for Shortfall {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (found, limited, enough) = (self.found, self.limited, self.enough);
        match self.limit {
            Limit::Slope => write!(
                f,
                "the slope at {} is {:.1} degrees, the limit is {:.1}; {:.1} would do",
                place(self.at),
                found.to_degrees(),
                limited.to_degrees(),
                enough.to_degrees()
            ),
            Limit::Step => write!(
                f,
                "the step at {} is {:.1} cm high, the limit is {:.1}; {:.1} would do",
                place(self.at),
                100.0 * found,
                100.0 * limited,
                100.0 * enough
            ),
            Limit::Height => write!(
                f,
                "there is {found:.2} m of room above the ground at {}, the robot needs {limited:.2} m; one of {enough:.2} m fits",
                place(self.at)
            ),
            Limit::Radius => write!(
                f,
                "the passage at {} is about {:.2} m wide, the robot needs {:.2} m; one of {:.2} m fits",
                place(self.at),
                2.0 * found,
                2.0 * limited,
                2.0 * enough
            ),
        }
    }
}

impl fmt::Display for NoWay {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let instead = |f: &mut fmt::Formatter<'_>, p: &Option<Point3D>| match p {
            Some(p) => write!(f, "; the nearest place is {}", place(*p)),
            None => write!(f, ", nor near by"),
        };
        match self {
            Self::NoGroundAtStart { at, nearest } => {
                write!(f, "there is no ground at the robot, {}", place(*at))?;
                instead(f, nearest)
            }
            Self::NoPlaceAtGoal {
                at,
                to_edge,
                nearest,
            } => {
                match to_edge {
                    Some(away) => write!(
                        f,
                        "the robot does not fit at the goal {}, {away:.2} m from where the ground ends",
                        place(*at)
                    )?,
                    None => write!(
                        f,
                        "there is no ground with room for the robot at the goal {}",
                        place(*at)
                    )?,
                }
                instead(f, nearest)
            }
            Self::Taken { at } => write!(
                f,
                "something that is not on the map shuts the way at {}",
                place(*at)
            ),
            Self::Limits { short, .. } => {
                for (k, s) in short.iter().enumerate() {
                    write!(f, "{}{s}", if k == 0 { "" } else { ", and " })?;
                }
                Ok(())
            }
            Self::GroundEnds { at, beyond } => write!(
                f,
                "the ground ends at {} and goes on at {}, {:.2} m away and {:+.2} m in height; are points missing there?",
                place(*at),
                place(*beyond),
                (beyond.x - at.x).hypot(beyond.y - at.y),
                beyond.z - at.z
            ),
        }
    }
}

fn place(p: Point3D) -> String {
    format!("({:.2}, {:.2}, {:.2})", p.x, p.y, p.z)
}

impl SurfaceMap {
    /// Why [`plan_around`](Self::plan_around) finds no way, and nothing if it
    /// does. Everything named has to be put right, then there is a way, except
    /// where the [ground ends](NoWay::GroundEnds). Limits that would do were
    /// tried on the whole map, which takes some seconds on a large one.
    pub fn why_not(&self, from: Point3D, to: Point3D, blocked: &HashSet<SurfaceId>) -> Vec<NoWay> {
        let mut found = Vec::new();
        if self.plan_around(from, to, blocked).is_ok() {
            return found;
        }
        let reach = self.config.robot_height;
        let mut from = from;
        if self.surface_at(from, reach).is_none() {
            let nearest = self.nearest(from, |_| true);
            found.push(NoWay::NoGroundAtStart { at: from, nearest });
            let Some(p) = nearest else { return found };
            from = p;
        }
        let mut to = to;
        let at_goal = self.surface_at(to, reach);
        if !at_goal.is_some_and(|id| self.is_free(id)) {
            let free = |id: usize| self.is_free(id);
            let nearest = self
                .nearest(to, |id| {
                    free(id) && self.plan(from, self.surfaces[id].position).is_ok()
                })
                .or_else(|| self.nearest(to, free));
            found.push(NoWay::NoPlaceAtGoal {
                at: to,
                to_edge: at_goal.map(|id| self.surfaces[id].to_edge),
                nearest,
            });
            let Some(p) = nearest else { return found };
            to = p;
        }
        if self.plan_around(from, to, blocked).is_ok() {
            return found;
        }
        if let Ok(way) = self.plan_around(from, to, &HashSet::new()) {
            let taboo = self.around(blocked);
            let first = way.iter().find(|id| taboo.contains(id));
            let at = first.map_or(to, |id| self.surfaces[*id].position);
            found.push(NoWay::Taken { at });
            return found;
        }
        found.push(self.limits_between(from, to));
        found
    }

    /// Whether the map may be to blame that [`plan_around`](Self::plan_around) finds
    /// no way: other ways to take its points that open one, for the same robot.
    /// Nothing if there is one, or if none of them helps. This is as slow as
    /// [`why_not`](Self::why_not) and does not know what is taken.
    pub fn faults(&self, from: Point3D, to: Point3D) -> Vec<MapFault> {
        let mut found = Vec::new();
        if self.plan(from, to).is_ok() {
            return found;
        }
        let opens = |config: SurfaceConfig| {
            let map = self.with_config(config).ok()?;
            let way = map.plan_around(from, to, &HashSet::new()).ok()?;
            Some((map, way))
        };
        // Where it leaves what the robot could get to before, and goes on from there.
        let reached = self.reached(from);
        let near = self.config.max_step + self.scatter + 0.1;
        let shut = |map: &Self, way: &[SurfaceId]| -> Vec<Point3D> {
            let way: Vec<_> = way.iter().map(|id| map.surfaces[*id].position).collect();
            let before = |p: &Point3D| self.surface_at(*p, near).is_some_and(|id| reached[id]);
            let last = way.iter().rposition(before).unwrap_or(0);
            let on = way[last..].iter().copied();
            on.take_while(|p| p.distance(&way[last]) < NEARBY).collect()
        };
        let own = self.config.scatter;
        let more = SCATTERS.iter().copied().filter(|s| *s > self.scatter);
        let measured = Some(self.scatter).filter(|s| own.is_none() && *s > 0.0);
        for scatter in measured.into_iter().chain(more) {
            let config = SurfaceConfig {
                scatter: Some(scatter),
                ..self.config
            };
            let Some((map, way)) = opens(config) else {
                continue;
            };
            let places = shut(&map, &way);
            let (step, step_at) = map.smoothed_away(&way);
            // Else it is a real step.
            if Some(scatter) == measured || step <= self.config.max_step + scatter {
                found.push(MapFault::Rough {
                    at: places[0],
                    scatter,
                    step,
                    step_at,
                    config,
                });
            }
            break;
        }
        let resolution = self.config.resolution;
        for times in [2.0, 3.0] {
            // In whole tenths of a millimetre, so that 3 x 0.1 is 0.3.
            let larger = (1e4 * times * resolution).round() / 1e4;
            if larger > self.config.robot_radius + 1e-9 {
                break;
            }
            let config = SurfaceConfig {
                resolution: larger,
                fill_gaps: self.config.fill_gaps.max(2.0 * larger),
                ..self.config
            };
            if let Some((map, way)) = opens(config) {
                let places = shut(&map, &way).into_iter();
                let (filled, at) = places
                    .map(|p| (self.filled(p), p))
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .unwrap_or((1.0, to));
                // Else it only fits since the room is known less exactly.
                if filled < FILLED {
                    found.push(MapFault::Patchy {
                        at,
                        filled,
                        resolution,
                        config,
                    });
                }
                break;
            }
        }
        found
    }

    /// Where the robot can get to from here.
    fn reached(&self, from: Point3D) -> Vec<bool> {
        let mut reached = vec![false; self.surfaces.len()];
        let mut open = Vec::from_iter(self.surface_at(from, self.config.robot_height));
        let near = 2.0 * self.config.robot_radius;
        let inside = |id: usize| {
            let p = self.surfaces[id].position;
            self.is_free(id) || (p.x - from.x).hypot(p.y - from.y) <= near
        };
        for id in &open {
            reached[*id] = true;
        }
        while let Some(id) = open.pop() {
            for n in self.neighbours(id, inside) {
                if !std::mem::replace(&mut reached[n], true) {
                    open.push(n);
                }
            }
        }
        reached
    }

    /// The ground as it is without smoothing, not joined.
    fn raw(&self, scatter: f64) -> RoboticsResult<Self> {
        let (first, seen) = (self.first_seen.clone(), self.seen.clone());
        let size = (self.width, self.height);
        Self::spread_out(self.config, scatter, self.origin, size, first, seen)
    }

    /// The highest step in the points on this way, where the ground was smoothed.
    fn smoothed_away(&self, way: &[SurfaceId]) -> (f64, Point3D) {
        let start = way.first().map(|id| self.surfaces[*id].position);
        let none = (0.0, start.unwrap_or(Point3D::origin()));
        let Ok(raw) = self.raw(self.scatter) else {
            return none;
        };
        let rough: Vec<f64> = raw.surfaces.iter().map(|s| s.position.z).collect();
        let on: HashSet<SurfaceId> = way.iter().copied().collect();
        // A step goes on across the way, and points that scatter do not.
        let wide = (self.config.robot_radius / self.config.resolution).round() as usize;
        let beside = |id: SurfaceId, k: usize| {
            let all = [(k + 2) % 8, (k + 6) % 8].map(|k| {
                let next = move |id: &SurfaceId| Some(self.next[*id][k]).filter(|n| *n != NONE);
                let next = move |id: &SurfaceId| next(id).map(|n| n as usize);
                std::iter::successors(Some(id), next).skip(1).take(wide)
            });
            std::iter::once(id).chain(all.into_iter().flatten())
        };
        let steps = [0, 2].map(|k| {
            let near: HashSet<SurfaceId> = on.iter().flat_map(|id| beside(*id, k)).collect();
            let rises = self.rises(k, &rough, |id| near.contains(&id));
            let rises: HashMap<SurfaceId, f64> = rises.into_iter().collect();
            let rise = |id: &SurfaceId| {
                let here = rises.get(id)?;
                let (sum, n) = beside(*id, k)
                    .filter_map(|id| rises.get(&id))
                    .fold((0.0, 0.0), |(sum, n), v| (sum + v, n + 1.0));
                Some((here.abs().min((sum / n).abs()), *id))
            };
            way.iter()
                .filter_map(rise)
                .max_by(|a, b| a.0.total_cmp(&b.0))
        });
        let most = steps.into_iter().flatten();
        let most = most.max_by(|a, b| a.0.total_cmp(&b.0));
        most.map_or(none, |(rise, id)| (rise, self.surfaces[id].position))
    }

    /// Share of the cells below the robot that have a point near this height.
    fn filled(&self, p: Point3D) -> f64 {
        let radius = self.config.robot_radius;
        let n = (radius / self.config.resolution).floor() as i64;
        let reach = 0.1 + self.scatter + self.config.max_slope.tan() * radius;
        let (mut some, mut all) = (0, 0);
        for (dx, dy) in (-n..=n).flat_map(|y| (-n..=n).map(move |x| (x, y))) {
            let [x, y] = [dx, dy].map(|d| d as f64 * self.config.resolution);
            if x.hypot(y) > radius {
                continue;
            }
            all += 1;
            some += usize::from(self.cell_at(p.x + x, p.y + y).is_some_and(|cell| {
                let ends = [self.first_seen[cell], self.first_seen[cell + 1]];
                let seen = &self.seen[ends[0] as usize..ends[1] as usize];
                seen.iter().any(|s| (f64::from(s.0) - p.z).abs() < reach)
            }));
        }
        some as f64 / f64::from(all)
    }

    /// The nearest place that is good, tried from near to far. Those close to
    /// one tried in vain are left out.
    fn nearest(&self, p: Point3D, good: impl Fn(SurfaceId) -> bool) -> Option<Point3D> {
        let mut near: Vec<(f64, usize)> = Vec::new();
        let res = self.config.resolution;
        let cells = (NEARBY / res) as i64;
        for y in -cells..=cells {
            for x in -cells..=cells {
                if let Some(cell) = self.cell_at(p.x + x as f64 * res, p.y + y as f64 * res) {
                    near.extend(self.stack(cell).map(|id| {
                        let q = self.surfaces[id].position;
                        // Rather on the same storey.
                        let away = (q.x - p.x).hypot(q.y - p.y) + 2.0 * (q.z - p.z).abs();
                        (away, id)
                    }));
                }
            }
        }
        near.retain(|(away, id)| *away <= NEARBY && self.is_free(*id) || *away < res);
        near.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut vain: HashSet<usize> = HashSet::new();
        for (_, id) in near {
            if vain.contains(&id) {
                continue;
            }
            if good(id) {
                return Some(self.surfaces[id].position);
            }
            vain.extend(self.spread(&[id], 0.5).iter().map(|(n, _)| *n));
        }
        None
    }

    fn limits_between(&self, from: Point3D, to: Point3D) -> NoWay {
        let opens = |config: &SurfaceConfig| {
            let map = self.with_config(*config).ok()?;
            let way = map.plan_around(from, to, &HashSet::new()).ok()?;
            Some((map, way))
        };
        let with = |limits: &[Limit]| {
            let mut config = self.config;
            for limit in limits {
                limit.set(&mut config, limit.furthest(&self.config));
            }
            // A step has to stay below the height of the robot.
            if config.max_step + 0.5 * LOWEST > config.robot_height {
                let own = self.config;
                config.max_step = config.max_step.min(0.2).max(own.max_step);
                config.robot_height = own.robot_height.min(config.max_step + 0.5 * LOWEST);
            }
            config
        };
        let measure = |config: &SurfaceConfig| {
            let (map, way) = opens(config)?;
            let all = Limit::ALL.iter();
            let short = all.filter(|l| l.of(config) != l.of(&self.config));
            let short = short.map(|&limit| {
                let (at, found) = map.worst(&way, limit);
                // Known to a cell only, but it was too narrow.
                let found = match limit {
                    Limit::Radius => found.min(self.config.robot_radius),
                    _ => found,
                };
                Shortfall {
                    limit,
                    at,
                    found,
                    limited: limit.of(&self.config),
                    enough: limit.of(config),
                }
            });
            Some(short.collect::<Vec<_>>())
        };
        // As few as possible, and those that are missed by the least. Now and then
        // one opens a way round another, although nothing on it is beyond it.
        let missed = |s: &Shortfall| {
            let doubt = match s.limit {
                Limit::Slope | Limit::Step if s.found > s.limited => 0.0,
                Limit::Height | Limit::Radius if s.found < s.limited => 0.0,
                // The width is known to a cell only.
                Limit::Radius => 3.0,
                _ => 20.0,
            };
            (s.enough / s.limited).ln().abs() + doubt
        };
        for many in 1..=Limit::ALL.len() {
            let sets = (1u32..16).filter(|set| set.count_ones() as usize == many);
            let best = sets
                .filter_map(|set| {
                    let limits: Vec<Limit> = (0..4)
                        .filter(|k| set >> k & 1 == 1)
                        .map(|k| Limit::ALL[k])
                        .collect();
                    let most = with(&limits);
                    opens(&most)?;
                    let config = self.enough(most, &limits, &opens);
                    let short = measure(&config)?;
                    Some((short.iter().map(missed).sum::<f64>(), short, config))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((sum, short, config)) = best {
                if sum < 20.0 || many == Limit::ALL.len() {
                    return NoWay::Limits { short, config };
                }
            }
        }
        self.where_it_ends(from, to, with(&Limit::ALL))
    }

    /// Take the limits back as far as there still is a way.
    fn enough<T>(
        &self,
        mut config: SurfaceConfig,
        limits: &[Limit],
        opens: &impl Fn(&SurfaceConfig) -> Option<T>,
    ) -> SurfaceConfig {
        for limit in limits {
            let (mut shut, mut open) = (limit.of(&self.config), limit.of(&config));
            for _ in 0..FINE {
                let middle = 0.5 * (shut + open);
                let mut tried = config;
                limit.set(&mut tried, middle);
                if opens(&tried).is_some() {
                    open = middle;
                } else {
                    shut = middle;
                }
            }
            // Not so close that the ground there is in patches.
            let ease = match limit {
                Limit::Slope => 0.5f64.to_radians(),
                Limit::Step => 0.005,
                Limit::Height => -0.02,
                Limit::Radius => 0.0,
            };
            let mut eased = config;
            limit.set(&mut eased, open + ease);
            if opens(&eased).is_none() {
                limit.set(&mut eased, open);
            }
            config = eased;
        }
        config
    }

    /// Where on the way a limit counts most, and what is there.
    fn worst(&self, way: &[SurfaceId], limit: Limit) -> (Point3D, f64) {
        let at = |id: usize| self.surfaces[id].position;
        let around = |id: usize| self.spread(&[id], self.config.robot_radius);
        let most = |value: &dyn Fn(usize) -> f64| {
            let all = way.iter().map(|id| (at(*id), value(*id)));
            all.max_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap_or((Point3D::origin(), 0.0))
        };
        match limit {
            Limit::Slope => most(&|id| self.surfaces[id].slope),
            Limit::Step => most(&|id| (0..8).map(|k| self.step(id, k)).fold(0.0, f64::max)),
            Limit::Height => {
                let room = |id: usize| {
                    around(id)
                        .iter()
                        .map(|(n, _)| self.room(*n))
                        .fold(9.9, f64::min)
                };
                let (p, room) = most(&|id| -room(id));
                (p, -room)
            }
            Limit::Radius => {
                let (p, room) = most(&|id| -self.width(id));
                (p, -0.5 * room)
            }
        }
    }

    /// From one end of the ground to the other, the shortest way across \[m\].
    fn width(&self, id: SurfaceId) -> f64 {
        let far = (1.0 / self.config.resolution).ceil() as usize;
        let free = |mut at: usize, k: usize| {
            let mut n = 1;
            while n < far && self.next[at][k] != NONE {
                (at, n) = (self.next[at][k] as usize, n + 1);
            }
            n as f64
        };
        let across = |k: usize| {
            let cell = (AROUND[k].0 as f64).hypot(AROUND[k].1 as f64) * self.config.resolution;
            (free(id, k) + free(id, k + 4)) * cell
        };
        (0..4).map(across).fold(f64::INFINITY, f64::min)
    }

    /// Free height above the ground \[m\].
    fn room(&self, id: SurfaceId) -> f64 {
        let cell = self.cells[id] as usize;
        let z = self.surfaces[id].position.z;
        let seen = &self.seen[self.first_seen[cell] as usize..self.first_seen[cell + 1] as usize];
        seen.iter()
            .map(|p| f64::from(p.0) - z)
            .find(|above| *above > self.config.robot_height)
            .unwrap_or(f64::INFINITY)
    }

    /// The closest places of the ground around the robot and around the goal.
    fn where_it_ends(&self, from: Point3D, to: Point3D, most: SurfaceConfig) -> NoWay {
        let ends = NoWay::GroundEnds {
            at: from,
            beyond: to,
        };
        let Ok(map) = self.with_config(most) else {
            return ends;
        };
        let all = |p: Point3D| {
            let start = map.surface_at(p, self.config.robot_height)?;
            Some(map.spread(&[start], f64::INFINITY))
        };
        let (Some(here), Some(there)) = (all(from), all(to)) else {
            return ends;
        };
        // Cells of the one, and outwards from each of the other's.
        let mut near: HashMap<u32, Vec<usize>> = HashMap::new();
        for (id, _) in &here {
            near.entry(map.cells[*id]).or_default().push(*id);
        }
        let mut best: Option<(f64, usize, usize)> = None;
        let reach = (NEARBY / map.config.resolution) as i64;
        let edge = |id: &usize| map.next[*id].contains(&NONE);
        for b in there.iter().map(|(id, _)| *id).filter(edge) {
            let q = map.surfaces[b].position;
            let most = best.map_or(reach, |(d, ..)| (d / map.config.resolution).ceil() as i64);
            let most = most.min(reach);
            let (cx, cy) = (
                (map.cells[b] as usize % map.width) as i64,
                (map.cells[b] as usize / map.width) as i64,
            );
            for y in (cy - most).max(0)..=(cy + most).min(map.height as i64 - 1) {
                for x in (cx - most).max(0)..=(cx + most).min(map.width as i64 - 1) {
                    let Some(ids) = near.get(&((y * map.width as i64 + x) as u32)) else {
                        continue;
                    };
                    for a in ids {
                        let away = map.surfaces[*a].position.distance(&q);
                        if best.map_or(true, |(d, ..)| away < d) {
                            best = Some((away, *a, b));
                        }
                    }
                }
            }
        }
        best.map_or(ends, |(_, a, b)| NoWay::GroundEnds {
            at: map.surfaces[a].position,
            beyond: map.surfaces[b].position,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(points: &mut Vec<Point3D>, x: (f64, f64), y: (f64, f64), z: impl Fn(f64) -> f64) {
        let n = |r: (f64, f64)| ((r.1 - r.0) / 0.05).round() as usize;
        for i in 0..n(x) * n(y) {
            let px = x.0 + 0.05 * (i % n(x)) as f64 + 0.02;
            points.push(Point3D::new(
                px,
                y.0 + 0.05 * (i / n(x)) as f64 + 0.02,
                z(px),
            ));
        }
    }

    fn wall(points: &mut Vec<Point3D>, x: f64, y: (f64, f64), z: (f64, f64)) {
        for i in 0..((y.1 - y.0) / 0.05).round() as usize {
            for k in 0..=((z.1 - z.0) / 0.05).round() as usize {
                points.push(Point3D::new(
                    x,
                    y.0 + 0.05 * i as f64 + 0.02,
                    z.0 + 0.05 * k as f64,
                ));
            }
        }
    }

    /// From x = 1 to 7, and check that the limits named are enough.
    fn why(points: Vec<Point3D>, z: f64) -> Vec<NoWay> {
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let (from, to) = (Point3D::new(1.0, 1.0, 0.0), Point3D::new(7.0, 1.0, z));
        let found = map.why_not(from, to, &HashSet::new());
        if let Some(NoWay::Limits { config, .. }) = found.last() {
            assert!(map.with_config(*config).unwrap().plan(from, to).is_ok());
        }
        for f in &found {
            println!("{f}");
        }
        found
    }

    fn only(found: &[NoWay]) -> Shortfall {
        match found {
            [NoWay::Limits { short, .. }] if short.len() == 1 => short[0],
            _ => panic!("{found:?}"),
        }
    }

    /// Up to `rough` up or down.
    fn shaken(points: &mut [Point3D], rough: f64) {
        let mut k = 1u64;
        for p in points {
            k = k * 48271 % 2_147_483_647;
            p.z += rough * (2.0 * k as f64 / 2_147_483_647.0 - 1.0);
        }
    }

    /// What is said of the map from x = 1 to 7; each of it was tried.
    fn faults(points: Vec<Point3D>, z: f64) -> Vec<MapFault> {
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let (from, to) = (Point3D::new(1.0, 1.0, 0.0), Point3D::new(7.0, 1.0, z));
        let found = map.faults(from, to);
        for f in &found {
            println!("{f}");
            assert!(map.with_config(*f.config()).unwrap().plan(from, to).is_ok());
        }
        found
    }

    #[test]
    fn says_that_the_map_is_rough() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |_| 0.0);
        // Two layers in a part of it, as where a map was scanned twice.
        for p in &mut points {
            if (3.0..5.0).contains(&p.x) && ((p.x + p.y) / 0.1) as i64 % 2 == 0 {
                p.z = 0.09;
            }
        }
        let found = faults(points, 0.0);
        let [MapFault::Rough { at, .. }, ..] = found[..] else {
            panic!("{found:?}");
        };
        assert!((at.x - 3.0).abs() < 1.0, "{at}");
    }

    #[test]
    fn does_not_call_a_step_rough() {
        for (high, rough) in [(0.12, 0.0), (0.18, 0.0), (0.25, 0.03)] {
            let mut points = Vec::new();
            let up = |x: f64| if x > 4.0 { high } else { 0.0 };
            flat(&mut points, (0.0, 8.0), (0.0, 2.0), up);
            shaken(&mut points, rough);
            let found = faults(points, high);
            assert!(found.is_empty(), "{high}: {found:?}");
        }
    }

    #[test]
    fn says_that_the_map_is_in_patches() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |_| 0.0);
        points.retain(|p| !(4.0..4.38).contains(&p.x));
        let found = faults(points, 0.0);
        let [MapFault::Patchy { at, filled, .. }] = found[..] else {
            panic!("{found:?}");
        };
        assert!((at.x - 4.2).abs() < 0.4 && filled < 0.7, "{at} {filled}");
    }

    #[test]
    fn finds_no_fault_with_a_good_map() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |_| 0.0);
        assert!(faults(points.clone(), 0.0).is_empty());
        // A real gap.
        points.retain(|p| !(3.5..5.0).contains(&p.x));
        assert!(faults(points, 0.0).is_empty());
    }

    /// Larger cells from smaller ones are those that the points make.
    #[test]
    fn makes_larger_cells() {
        let mut points = Vec::new();
        flat(&mut points, (-3.13, 4.0), (-2.0, 1.27), |x| 0.1 * x);
        let small = SurfaceConfig::default();
        for times in [2.0, 3.0] {
            let config = SurfaceConfig {
                resolution: times * small.resolution,
                fill_gaps: 0.0,
                ..small
            };
            let made = SurfaceMap::from_points(points.clone(), small).unwrap();
            let made = made.with_config(config).unwrap();
            // The same corner, or the cells are others.
            let corner = made.origin();
            for s in made.surfaces() {
                let p = s.position;
                let half = 0.5 * config.resolution + 1e-9;
                let of_it = points
                    .iter()
                    .filter(|q| (q.x - p.x).abs() < half && (q.y - p.y).abs() < half);
                let z: Vec<f64> = of_it.map(|q| q.z).collect();
                let (low, high) = z
                    .iter()
                    .fold((9.9, -9.9), |(l, h): (f64, f64), z| (l.min(*z), h.max(*z)));
                assert!(
                    !z.is_empty() && p.z > low - 1e-3 && p.z < high + 1e-3,
                    "{p}"
                );
                let column = (p.x - corner.x) / config.resolution;
                assert!((column.fract() - 0.5).abs() < 1e-6);
            }
            let cell = |v: f64, from: f64| ((v - from) / config.resolution).floor() as i64;
            let cells: HashSet<_> = (points.iter())
                .map(|p| (cell(p.x, corner.x), cell(p.y, corner.y)))
                .collect();
            assert_eq!(cells.len(), made.surfaces().len());
        }
        let odd = SurfaceConfig {
            resolution: 0.15,
            ..small
        };
        let map = SurfaceMap::from_points(points, small).unwrap();
        assert!(map.with_config(odd).is_err());
    }

    #[test]
    fn names_a_steep_ramp() {
        let mut points = Vec::new();
        let tan = 20f64.to_radians().tan();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |x| {
            (x - 3.0).clamp(0.0, 2.0) * tan
        });
        let s = only(&why(points, 2.0 * tan));
        assert_eq!(s.limit, Limit::Slope);
        assert!((s.found.to_degrees() - 20.0).abs() < 1.0, "{s}");
        assert!(
            s.enough.to_degrees() > 19.0 && s.enough.to_degrees() < 22.0,
            "{s}"
        );
        assert!(s.at.x > 3.0 && s.at.x < 5.0, "{s}");
    }

    #[test]
    fn names_a_step() {
        for height in [0.06, 0.1, 0.17] {
            let mut points = Vec::new();
            flat(&mut points, (0.0, 4.0), (0.0, 2.0), |_| 0.0);
            wall(&mut points, 4.01, (0.0, 2.0), (0.0, height));
            flat(&mut points, (4.0, 8.0), (0.0, 2.0), |_| height);
            let s = only(&why(points, height));
            assert_eq!(s.limit, Limit::Step);
            assert!((s.found - height).abs() < 0.015, "{s}");
            assert!(
                s.enough > height - 0.015 && s.enough < height + 0.015,
                "{s}"
            );
            assert!((s.at.x - 4.0).abs() < 0.2, "{s}");
        }
    }

    #[test]
    fn names_the_steps_of_stairs() {
        let mut points = Vec::new();
        let up = |x: f64| 0.17 * (((x - 3.0) / 0.28).floor() + 1.0).clamp(0.0, 8.0);
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), up);
        let found = why(points, up(7.0));
        let [NoWay::Limits { short, .. }] = &found[..] else {
            panic!("{found:?}");
        };
        let step = short.iter().find(|s| s.limit == Limit::Step).unwrap();
        assert!((step.found - 0.17).abs() < 0.03, "{step}");
    }

    #[test]
    fn names_a_low_beam_and_a_narrow_door() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |_| 0.0);
        let floor = points.clone();
        flat(&mut points, (4.0, 4.2), (0.0, 2.0), |_| 0.42);
        let s = only(&why(points, 0.0));
        assert_eq!(s.limit, Limit::Height);
        assert!(
            (s.found - 0.42).abs() < 0.02 && s.enough > 0.38 && s.enough < 0.42,
            "{s}"
        );
        assert!((s.at.x - 4.1).abs() < 0.4, "{s}");

        let mut points = floor;
        wall(&mut points, 4.02, (0.0, 0.8), (0.0, 1.5));
        wall(&mut points, 4.02, (1.2, 2.0), (0.0, 1.5));
        let s = only(&why(points, 0.0));
        assert_eq!(s.limit, Limit::Radius);
        assert!(s.found > 0.14 && s.found < 0.28 && s.enough < 0.22, "{s}");
        assert!(
            (s.at.x - 4.0).abs() < 0.2 && (s.at.y - 1.0).abs() < 0.2,
            "{s}"
        );
    }

    #[test]
    fn names_two_limits_in_a_row() {
        let mut points = Vec::new();
        let tan = 20f64.to_radians().tan();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |x| {
            (x - 2.0).clamp(0.0, 1.0) * tan
        });
        flat(&mut points, (5.0, 5.2), (0.0, 2.0), |_| tan + 0.42);
        match &why(points, tan)[..] {
            [NoWay::Limits { short, .. }] => {
                let limits: Vec<Limit> = short.iter().map(|s| s.limit).collect();
                assert_eq!(limits, [Limit::Slope, Limit::Height]);
                assert!(short[0].at.x < 3.1 && short[1].at.x > 4.6);
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn names_where_the_ground_ends() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 3.5), (0.0, 2.0), |_| 0.0);
        flat(&mut points, (4.5, 8.0), (0.0, 2.0), |_| 0.0);
        match why(points, 0.0)[..] {
            [NoWay::GroundEnds { at, beyond }] => {
                assert!((at.x - 3.45).abs() < 0.06 && (beyond.x - 4.55).abs() < 0.06);
            }
            ref other => panic!("{other:?}"),
        }
    }

    #[test]
    fn names_what_is_wrong_with_the_places_and_what_was_seen() {
        let mut points = Vec::new();
        flat(&mut points, (0.0, 8.0), (0.0, 2.0), |_| 0.0);
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let (from, to) = (Point3D::new(1.0, 1.0, 0.0), Point3D::new(7.0, 1.0, 0.0));
        assert!(map.why_not(from, to, &HashSet::new()).is_empty());
        // Too close to the end of the ground, and too high.
        for goal in [Point3D::new(7.95, 1.0, 0.0), Point3D::new(7.0, 1.0, 0.9)] {
            match map.why_not(from, goal, &HashSet::new())[..] {
                [NoWay::NoPlaceAtGoal {
                    nearest: Some(p), ..
                }] => {
                    assert!(p.distance(&goal) < 1.0 && map.plan(from, p).is_ok());
                }
                ref other => panic!("{other:?}"),
            }
        }
        match map.why_not(Point3D::new(-0.5, 1.0, 0.0), to, &HashSet::new())[..] {
            [NoWay::NoGroundAtStart {
                nearest: Some(p), ..
            }] => assert!(p.x < 0.5),
            ref other => panic!("{other:?}"),
        }
        let shut: HashSet<usize> = (0..20)
            .filter_map(|k| map.surface_at(Point3D::new(4.05, 0.05 + 0.1 * k as f64, 0.0), 0.1))
            .collect();
        match map.why_not(from, to, &shut)[..] {
            [NoWay::Taken { at }] => assert!((at.x - 3.9).abs() < 0.2, "{at}"),
            ref other => panic!("{other:?}"),
        }
    }
}
