//! Where a robot on legs puts its feet, on stairs too.
//!
//! A [`Walker`] is told where the body is and how fast it goes, each period, for example
//! by a navigator. It lifts the feet in turns and puts each where it will be below its
//! hip in the middle of the time that it stands there, or as near by as all of the foot
//! has ground, so not on the edge of a step. Two, four or six legs, or any others, differ
//! only in the [`LegsConfig`].
//!
//! It says where the feet go, not how: what the joints have to do for that, and to keep
//! a robot from falling over, is left to the walking controller of the robot.
//!
//! ```
//! use rust_robotics_core::{Point3D, RoboticsResult};
//! use rust_robotics_planning::surface_map::{SurfaceConfig, SurfaceMap};
//! use rust_robotics_planning::walker::{LegsConfig, Speed, Stance, Walker};
//!
//! # fn main() -> RoboticsResult<()> {
//! // Three steps up, 16 cm high and 30 cm deep.
//! let height = |x: f64| 0.16 * ((x / 0.3).floor() + 1.0).clamp(0.0, 3.0);
//! let points = (0..200 * 60).map(|i| {
//!     let (x, y) = (0.02 * (i % 200) as f64 - 1.5, 0.03 * (i / 200) as f64);
//!     Point3D::new(x, y, height(x))
//! });
//! let config = SurfaceConfig { resolution: 0.05, max_step: 0.18, ..Default::default() };
//! let map = SurfaceMap::from_points(points, config)?;
//!
//! let mut at = Stance { position: Point3D::new(-0.8, 0.9, 0.0), yaw: 0.0 };
//! let mut walker = Walker::new(LegsConfig::quadruped(), &map, at)?;
//! let (speed, dt) = (0.25, 0.05);
//! while at.position.x < 1.5 {
//!     at.position.x += speed * dt;
//!     at.position.z = height(at.position.x);
//!     walker.update(&map, at, Speed::ahead(speed, 0.0), dt)?;
//! }
//! assert!(walker.feet().iter().all(|f| (f.position.z - 0.48).abs() < 0.1));
//! # Ok(())
//! # }
//! ```

use rust_robotics_core::{Point2D, Point3D, RoboticsError, RoboticsResult};

use crate::surface_map::{SurfaceId, SurfaceMap};

/// Rounds in a second at least, while a foot is in the air \[1/s\].
const SLOWEST: f64 = 1.0;
/// A foot is not lifted if more than this share of the time for it is over.
const LATE: f64 = 0.3;
/// A foot on its way can be told another place until this share of it.
const DECIDED: f64 = 0.6;
/// Further than this from below its hip a foot is taken up although the robot stands,
/// as a share of the stride.
const ASKEW: f64 = 0.25;

/// One leg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegPlace {
    /// Where its foot is when the robot stands, ahead of its middle and to the left
    /// \[m\].
    pub below: [f64; 2],
    /// When it is lifted, as a share of a round, from 0 to 1.
    pub turn: f64,
}

/// The legs of a robot, and how it walks.
#[derive(Debug, Clone, PartialEq)]
pub struct LegsConfig {
    pub legs: Vec<LegPlace>,
    /// How far the robot goes until each foot was lifted once \[m\].
    pub stride: f64,
    /// The same where there are steps.
    pub stride_on_steps: f64,
    /// How fast it walks at most, and where there are steps \[m/s\].
    pub speed: f64,
    pub speed_on_steps: f64,
    /// The share of a round for which a foot stands.
    pub stands: f64,
    /// Radius of a foot \[m\].
    pub foot: f64,
    /// How far from its place a foot may be put, to find ground \[m\].
    pub reach: f64,
    /// How high it is lifted over what lies between \[m\].
    pub lift: f64,
}

impl LegsConfig {
    /// Four legs, the size of a large dog, that trots: two feet across from each other are
    /// lifted at a time.
    pub fn quadruped() -> Self {
        let leg = |x: f64, y: f64, turn| LegPlace {
            below: [0.26 * x, 0.17 * y],
            turn,
        };
        Self {
            legs: vec![
                leg(1.0, 1.0, 0.0),
                leg(1.0, -1.0, 0.5),
                leg(-1.0, 1.0, 0.5),
                leg(-1.0, -1.0, 0.0),
            ],
            stride: 0.45,
            stride_on_steps: 0.29,
            speed: 0.8,
            speed_on_steps: 0.25,
            stands: 0.55,
            foot: 0.022,
            reach: 0.12,
            lift: 0.06,
        }
    }

    /// Two legs, the size of a child, one lifted at a time.
    pub fn biped() -> Self {
        let leg = |y: f64, turn| LegPlace {
            below: [0.0, y],
            turn,
        };
        Self {
            legs: vec![leg(0.1, 0.0), leg(-0.1, 0.5)],
            stride: 0.5,
            stride_on_steps: 0.29,
            speed: 0.6,
            speed_on_steps: 0.2,
            stands: 0.6,
            foot: 0.05,
            reach: 0.12,
            lift: 0.06,
        }
    }

    /// Six legs, of which three stand at any time.
    pub fn hexapod() -> Self {
        let leg = |x: f64, y: f64, turn| LegPlace {
            below: [0.22 * x, 0.2 * y],
            turn,
        };
        Self {
            legs: vec![
                leg(1.0, 1.0, 0.0),
                leg(0.0, 1.0, 0.5),
                leg(-1.0, 1.0, 0.0),
                leg(1.0, -1.0, 0.5),
                leg(0.0, -1.0, 0.0),
                leg(-1.0, -1.0, 0.5),
            ],
            stride: 0.3,
            stride_on_steps: 0.29,
            speed: 0.4,
            speed_on_steps: 0.2,
            stands: 0.55,
            foot: 0.02,
            reach: 0.12,
            lift: 0.06,
        }
    }

    fn validate(&self) -> RoboticsResult<()> {
        let fine = |v: f64| v.is_finite() && v > 0.0;
        for (name, value) in [
            ("stride", self.stride),
            ("stride_on_steps", self.stride_on_steps),
            ("speed", self.speed),
            ("speed_on_steps", self.speed_on_steps),
            ("foot", self.foot),
            ("reach", self.reach),
            ("lift", self.lift),
        ] {
            if !fine(value) {
                return Err(invalid(format!("{name} must be positive and finite")));
            }
        }
        if !(self.stands > 0.0 && self.stands < 1.0) {
            return Err(invalid("stands must be between 0 and 1".into()));
        }
        if self.legs.len() < 2 {
            return Err(invalid("a walking robot has two legs or more".into()));
        }
        for leg in &self.legs {
            let all = [leg.below[0], leg.below[1], leg.turn];
            if !all.iter().all(|v| v.is_finite()) || !(0.0..1.0).contains(&leg.turn) {
                return Err(invalid(
                    "the place of a leg must be finite, and its turn from 0 to below 1".into(),
                ));
            }
        }
        Ok(())
    }
}

/// Where the body is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stance {
    /// The ground below its middle, in map coordinates.
    pub position: Point3D,
    /// Heading as seen from above \[rad\].
    pub yaw: f64,
}

impl Stance {
    /// This far ahead and to the left of it, as seen from above.
    fn place(&self, [x, y]: [f64; 2]) -> Point2D {
        let (sin, cos) = self.yaw.sin_cos();
        let p = self.position;
        Point2D::new(p.x + x * cos - y * sin, p.y + x * sin + y * cos)
    }

    /// Where it will be if it goes on like that for `time` \[s\].
    pub fn after(&self, speed: Speed, time: f64) -> Self {
        // The heading half way there.
        let half = self.yaw + 0.5 * speed.turn * time;
        let (sin, cos) = half.sin_cos();
        let (ahead, left) = (speed.ahead * time, speed.left * time);
        let p = self.position;
        Self {
            position: Point3D::new(
                p.x + ahead * cos - left * sin,
                p.y + ahead * sin + left * cos,
                p.z,
            ),
            yaw: self.yaw + speed.turn * time,
        }
    }
}

/// How the body moves.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Speed {
    /// Along its heading, and to the left of that \[m/s\].
    pub ahead: f64,
    pub left: f64,
    /// \[rad/s\].
    pub turn: f64,
}

impl Speed {
    /// Only along its heading, as wheels go.
    pub fn ahead(ahead: f64, turn: f64) -> Self {
        let left = 0.0;
        Self { ahead, left, turn }
    }
}

/// One foot now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Foot {
    /// Of its sole.
    pub position: Point3D,
    /// Where it goes and the share of the way that is done, if it is in the air.
    pub going: Option<(Point3D, f64)>,
    /// Where it stood at last.
    from: Point3D,
    /// How high it is lifted.
    top: f64,
}

impl Foot {
    fn on(position: Point3D) -> Self {
        Self {
            position,
            going: None,
            from: position,
            top: position.z,
        }
    }

    /// Straight from one place to the other, for the pose of the body.
    fn level(&self) -> f64 {
        match self.going {
            Some((to, share)) => self.from.z + ease(share) * (to.z - self.from.z),
            None => self.position.z,
        }
    }

    fn go(&mut self, to: Point3D, top: f64, share: f64) {
        self.top = top;
        self.going = Some((to, share));
        let on = ease(share);
        // Up first, and then ahead, so that it does not hit the step.
        let side = if share < 0.5 { self.from.z } else { to.z };
        self.position = Point3D::new(
            self.from.x + on * (to.x - self.from.x),
            self.from.y + on * (to.y - self.from.y),
            side + (self.top - side) * (std::f64::consts::PI * share).sin(),
        );
    }
}

fn ease(q: f64) -> f64 {
    q * q * (3.0 - 2.0 * q)
}

/// The body over its feet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trunk {
    /// Height of the ground below its middle, as the feet have it \[m\].
    pub ground: f64,
    /// Rise ahead and to the left, as a slope: 1 for 45 degrees. 0 if no legs are ahead
    /// of others, or beside them.
    pub ahead: f64,
    pub left: f64,
}

/// Puts the feet of a robot, see the [module](self).
#[derive(Debug, Clone)]
pub struct Walker {
    config: LegsConfig,
    /// Rounds so far.
    round: f64,
    feet: Vec<Foot>,
    at: Stance,
}

impl Walker {
    /// Standing, with all feet on the ground. Fails if one of them finds none.
    pub fn new(config: LegsConfig, map: &SurfaceMap, at: Stance) -> RoboticsResult<Self> {
        config.validate()?;
        let ground = stand(map, at)?;
        let feet = config.legs.iter().map(|leg| {
            let wish = at.place(leg.below);
            let found = map.foothold(ground, wish, config.foot, config.reach);
            found.map(Foot::on).ok_or_else(|| nowhere(wish))
        });
        let feet = feet.collect::<RoboticsResult<_>>()?;
        Ok(Self {
            config,
            round: 0.0,
            feet,
            at,
        })
    }

    pub fn config(&self) -> &LegsConfig {
        &self.config
    }

    /// In the order of [`LegsConfig::legs`].
    pub fn feet(&self) -> &[Foot] {
        &self.feet
    }

    /// The command, slowed down to what the legs do there, along the same way.
    pub fn slow_down(&self, map: &SurfaceMap, speed: Speed) -> Speed {
        let most = match stand(map, self.at) {
            Ok(id) if self.is_by_a_step(map, id) => self.config.speed_on_steps,
            _ => self.config.speed,
        };
        let less = (most / self.fastest(speed).max(1e-9)).min(1.0);
        Speed {
            ahead: speed.ahead * less,
            left: speed.left * less,
            turn: speed.turn * less,
        }
    }

    /// The body is `at` now, and goes on with this speed. `dt` \[s\] have gone by since the last time. If a foot finds no ground, everything
    /// stays as it was: stop, or go another way.
    pub fn update(
        &mut self,
        map: &SurfaceMap,
        at: Stance,
        speed: Speed,
        dt: f64,
    ) -> RoboticsResult<()> {
        let all = [dt, speed.ahead, speed.left, speed.turn];
        if !all.iter().all(|v| v.is_finite()) || dt < 0.0 {
            return Err(invalid("time and speed must be finite".into()));
        }
        let ground = stand(map, at)?;
        let c = &self.config;
        let stride = if self.is_by_a_step(map, ground) {
            c.stride_on_steps
        } else {
            c.stride
        };
        let mut pace = self.fastest(speed) / stride;
        let askew = self.feet.iter().zip(&c.legs).any(|(foot, leg)| {
            let p = at.place(leg.below);
            let off = (foot.position.x - p.x).hypot(foot.position.y - p.y);
            off > ASKEW * stride + c.reach
        });
        if askew || self.feet.iter().any(|f| f.going.is_some()) {
            pace = pace.max(SLOWEST);
        }
        let round = self.round + pace * dt;
        let mut feet = self.feet.clone();
        for (foot, leg) in feet.iter_mut().zip(&c.legs) {
            let share = (round + leg.turn).fract();
            if share >= 1.0 - c.stands || pace == 0.0 {
                if let Some((to, _)) = foot.going {
                    *foot = Foot::on(to);
                }
                continue;
            }
            let share = share / (1.0 - c.stands);
            if foot.going.is_none() && share > LATE {
                // It missed its turn, as the robot stood.
                continue;
            }
            let (to, top) = match foot.going {
                Some((to, _)) if share > DECIDED => (to, foot.top),
                _ => {
                    // Below the hip when half of the time that it stands is over.
                    let left = (1.0 - share) * (1.0 - c.stands) + 0.5 * c.stands;
                    let wish = |part: f64| at.after(speed, part * left / pace).place(leg.below);
                    // Where there is no ground that far on, it will turn or stop before.
                    let mut nearer = [1.0, 0.5, 0.0].into_iter();
                    let to = nearer
                        .find_map(|part| map.foothold(ground, wish(part), c.foot, c.reach))
                        .ok_or_else(|| nowhere(wish(1.0)))?;
                    (to, map.highest_between(foot.from, to) + c.lift)
                }
            };
            // A foot that lands and is lifted in the same period.
            if foot.going.is_some_and(|(_, before)| before > share) {
                *foot = Foot::on(foot.going.map_or(foot.position, |g| g.0));
            }
            foot.go(to, top, share);
        }
        (self.feet, self.round, self.at) = (feet, round, at);
        Ok(())
    }

    /// The same with all of it that much higher, as in a lift \[m\].
    pub fn lifted(&self, up: f64) -> Self {
        let mut lifted = self.clone();
        lifted.at.position.z += up;
        for foot in &mut lifted.feet {
            foot.position.z += up;
            foot.from.z += up;
            foot.top += up;
            if let Some((to, _)) = &mut foot.going {
                to.z += up;
            }
        }
        lifted
    }

    /// The body as the feet carry it. It moves evenly, on stairs too.
    pub fn trunk(&self) -> Trunk {
        let legs = &self.config.legs;
        let n = legs.len() as f64;
        let mean = |f: &dyn Fn(usize) -> f64| (0..legs.len()).map(f).sum::<f64>() / n;
        let ground = mean(&|k| self.feet[k].level());
        let rise = |axis: usize| {
            let middle = mean(&|k| legs[k].below[axis]);
            let off = |k: usize| legs[k].below[axis] - middle;
            let spread = mean(&|k| off(k) * off(k));
            if spread < 1e-6 {
                return (0.0, middle);
            }
            let slope = mean(&|k| off(k) * self.feet[k].level()) / spread;
            (slope, middle)
        };
        let (ahead, left) = (rise(0), rise(1));
        // Of two legs one is always lower on stairs, and the body stays upright.
        let left = if ahead.0 == 0.0 && legs.len() == 2 {
            (0.0, 0.0)
        } else {
            left
        };
        Trunk {
            ground: ground - ahead.0 * ahead.1 - left.0 * left.1,
            ahead: ahead.0,
            left: left.0,
        }
    }

    /// How fast the fastest hip goes \[m/s\].
    fn fastest(&self, s: Speed) -> f64 {
        let legs = self.config.legs.iter().map(|leg| leg.below);
        legs.map(|[x, y]| (s.ahead - s.turn * y).hypot(s.left + s.turn * x))
            .fold(0.0, f64::max)
    }

    fn is_by_a_step(&self, map: &SurfaceMap, id: SurfaceId) -> bool {
        let legs = self.config.legs.iter();
        let far = legs.map(|l| l.below[0].hypot(l.below[1]));
        map.is_by_a_step(id, far.fold(0.0, f64::max) + 0.5 * self.config.stride)
    }
}

fn stand(map: &SurfaceMap, at: Stance) -> RoboticsResult<SurfaceId> {
    let p = at.position;
    let found = map.surface_at(p, map.config().robot_height);
    found.filter(|_| at.yaw.is_finite()).ok_or_else(|| {
        RoboticsError::PlanningError(format!(
            "there is no ground below the robot at ({:.2}, {:.2}, {:.2})",
            p.x, p.y, p.z
        ))
    })
}

fn nowhere(wish: Point2D) -> RoboticsError {
    RoboticsError::PlanningError(format!(
        "a foot finds no ground to stand on near ({:.2}, {:.2})",
        wish.x, wish.y
    ))
}

fn invalid(message: String) -> RoboticsError {
    RoboticsError::InvalidParameter(message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface_map::SurfaceConfig;

    const RISE: f64 = 0.17;
    const RUN: f64 = 0.29;
    const STEPS: f64 = 8.0;

    /// Stairs from x = 0 on, with a landing.
    fn height(x: f64) -> f64 {
        RISE * ((x / RUN).floor() + 1.0).clamp(0.0, STEPS)
    }

    fn stairs() -> SurfaceMap {
        let end = RUN * STEPS + 2.0;
        let points = (0..(150.0 + end / 0.02) as usize)
            .flat_map(|i| (0..70).map(move |j| (0.02 * i as f64 - 1.99, 0.03 * j as f64)))
            .filter(|(x, _)| *x < end)
            .map(|(x, y)| Point3D::new(x, y, height(x)));
        let config = SurfaceConfig {
            resolution: 0.05,
            max_step: 0.18,
            ..Default::default()
        };
        SurfaceMap::from_points(points, config).unwrap()
    }

    /// Up and over, or down again. Returns the most that the trunk moved up in a period.
    fn climb(config: LegsConfig, up: bool) -> f64 {
        const DT: f64 = 0.02;
        let map = stairs();
        let foot = config.foot;
        let (from, to, yaw) = if up {
            (-0.9, RUN * STEPS + 0.9, 0.0)
        } else {
            (RUN * STEPS + 0.9, -0.9, std::f64::consts::PI)
        };
        let on = |x: f64| Stance {
            position: Point3D::new(x, 1.0, height(x)),
            yaw,
        };
        let mut x: f64 = from;
        let mut walker = Walker::new(config, &map, on(x)).unwrap();
        let mut jolt = 0.0f64;
        let mut slowest = f64::INFINITY;
        while (x - from).abs() < (to - from).abs() {
            let speed = walker.slow_down(&map, Speed::ahead(0.6, 0.0));
            slowest = slowest.min(speed.ahead);
            x += speed.ahead * DT * (to - from).signum();
            let (before, trunk) = (walker.feet().to_vec(), walker.trunk());
            walker.update(&map, on(x), speed, DT).unwrap();
            jolt = jolt.max((walker.trunk().ground - trunk.ground).abs());
            let mut down = 0;
            for (now, before) in walker.feet().iter().zip(&before) {
                let p = now.position;
                if now.going.is_none() {
                    down += 1;
                    // It stands still, on the ground, and all of it on one step.
                    if before.going.is_none() {
                        assert_eq!(p, before.position);
                    }
                    for off in [-foot, foot] {
                        assert!((height(p.x + off) - p.z).abs() < 0.01, "{p}");
                    }
                } else {
                    // Not into the edge of a step.
                    assert!(p.z >= height(p.x) - 0.01, "{p} below {}", height(p.x));
                }
                assert!(p.distance(&before.position) < 0.15, "{p}");
            }
            assert!(down * 2 >= walker.feet().len(), "too few feet stand");
        }
        assert_eq!(slowest, walker.config().speed_on_steps);
        assert!((walker.trunk().ground - height(x)).abs() < 0.02);
        jolt
    }

    #[test]
    fn goes_up_and_down_stairs_on_any_number_of_legs() {
        for config in [
            LegsConfig::biped(),
            LegsConfig::quadruped(),
            LegsConfig::hexapod(),
        ] {
            for up in [true, false] {
                let n = config.legs.len();
                let jolt = climb(config.clone(), up);
                println!("{n} legs, up {up}: {:.1} mm", 1e3 * jolt);
                assert!(jolt < 0.02, "{jolt}");
            }
        }
    }

    #[test]
    fn stands_still_when_the_robot_does() {
        let map = stairs();
        let mut at = Stance {
            position: Point3D::new(-1.2, 1.0, 0.0),
            yaw: 0.0,
        };
        let mut walker = Walker::new(LegsConfig::quadruped(), &map, at).unwrap();
        for _ in 0..13 {
            at.position.x += 0.4 * 0.05;
            walker
                .update(&map, at, Speed::ahead(0.4, 0.0), 0.05)
                .unwrap();
        }
        assert!(walker.feet().iter().any(|f| f.going.is_some()));
        for _ in 0..40 {
            walker.update(&map, at, Speed::default(), 0.05).unwrap();
        }
        let feet = walker.feet().to_vec();
        assert!(feet.iter().all(|f| f.going.is_none()));
        walker.update(&map, at, Speed::default(), 0.05).unwrap();
        assert_eq!(walker.feet(), feet);
        // It turns on the spot too.
        for _ in 0..124 {
            at.yaw += 0.05;
            walker
                .update(&map, at, Speed::ahead(0.0, 1.0), 0.05)
                .unwrap();
        }
        // And steps aside.
        for _ in 0..40 {
            at.position.x -= 0.3 * 0.05 * at.yaw.sin();
            at.position.y += 0.3 * 0.05 * at.yaw.cos();
            let aside = Speed {
                left: 0.3,
                ..Default::default()
            };
            walker.update(&map, at, aside, 0.05).unwrap();
        }
        for (foot, leg) in walker.feet().iter().zip(&walker.config().legs) {
            let p = at.place(leg.below);
            assert!((foot.position.x - p.x).hypot(foot.position.y - p.y) < 0.2);
        }
    }

    #[test]
    fn says_where_a_foot_finds_no_ground() {
        let map = stairs();
        let mut at = Stance {
            position: Point3D::new(-1.6, 1.0, 0.0),
            yaw: std::f64::consts::PI,
        };
        let mut walker = Walker::new(LegsConfig::quadruped(), &map, at).unwrap();
        // The map ends at x = -2.
        let end = (0..60).find_map(|_| {
            at.position.x -= 0.02;
            walker.update(&map, at, Speed::ahead(0.4, 0.0), 0.05).err()
        });
        let end = end.unwrap().to_string();
        assert!(
            end.contains("a foot finds no ground to stand on near (-2."),
            "{end}"
        );
    }
}
