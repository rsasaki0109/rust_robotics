//! A made-up building of two storeys, and a robot with a 3D lidar in it.

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{Point3D, Pose2D};
use rust_robotics::navigation::terrain::record::TerrainRecorder;
use rust_robotics::navigation::terrain::{PointScan, TerrainNavigator, TerrainState};
use rust_robotics::navigation::{NavigationStatus, NavigationUpdate};

/// Height of the upper storey, and length of the ramps to it \[m\]: 10 degrees.
pub const STOREY: f64 = 2.5;
pub const RAMP: f64 = 14.2;
/// The upper storey goes from x = 0 to here, the hall below further \[m\].
pub const EDGE: f64 = 8.0;
pub const SIZE: [f64; 2] = [25.0, 12.0];
pub const RAMPS: [[f64; 2]; 2] = [[1.0, 3.0], [9.0, 11.0]];
const SENSOR: f64 = 0.45;
const RANGE: f64 = 12.0;

/// What drives: a navigator, recorded or not.
pub trait Drives {
    fn see(&mut self, scan: &PointScan);
    fn go(&mut self, state: &TerrainState) -> NavigationUpdate;
    fn navigator(&self) -> &TerrainNavigator;
}

impl Drives for TerrainNavigator {
    fn see(&mut self, scan: &PointScan) {
        self.observe_points(scan);
    }

    fn go(&mut self, state: &TerrainState) -> NavigationUpdate {
        self.update(state)
    }

    fn navigator(&self) -> &TerrainNavigator {
        self
    }
}

impl<W: std::io::Write> Drives for TerrainRecorder<W> {
    fn see(&mut self, scan: &PointScan) {
        self.observe_points(scan);
    }

    fn go(&mut self, state: &TerrainState) -> NavigationUpdate {
        self.update(state)
    }

    fn navigator(&self) -> &TerrainNavigator {
        self
    }
}

/// What a ray can hit: the inside of `normal * p <= limit` for each side.
#[derive(Debug, Clone)]
pub struct Solid(Vec<([f64; 3], f64)>);

impl Solid {
    pub fn block(low: [f64; 3], high: [f64; 3]) -> Self {
        let mut sides = Vec::new();
        for k in 0..3 {
            let mut n = [0.0; 3];
            n[k] = 1.0;
            sides.push((n, high[k]));
            n[k] = -1.0;
            sides.push((n, -low[k]));
        }
        Self(sides)
    }

    /// Down from the upper storey along x, 0.2 m thick.
    fn ramp(y: [f64; 2]) -> Self {
        let mut solid = Self::block([EDGE, y[0], -1.0], [EDGE + RAMP, y[1], STOREY]);
        let fall = STOREY / RAMP;
        let top = STOREY + fall * EDGE;
        solid.0.push(([fall, 0.0, 1.0], top));
        solid.0.push(([-fall, 0.0, -1.0], 0.2 - top));
        solid
    }

    /// Whether a robot of this radius and height, standing at `p`, touches it.
    fn touches(&self, p: Point3D, radius: f64, height: f64) -> bool {
        (0..36 * 5).any(|k| {
            let (sin, cos) = (f64::from(k % 36) * 10f64.to_radians()).sin_cos();
            // Not the ground that it stands on, which may be a slope.
            let z = p.z + 0.08 + (height - 0.08) * f64::from(k / 36) / 4.0;
            let q = [p.x + radius * cos, p.y + radius * sin, z];
            let out =
                |(n, limit): &([f64; 3], f64)| n[0] * q[0] + n[1] * q[1] + n[2] * q[2] > *limit;
            !self.0.iter().any(out)
        })
    }

    /// Distance along a ray from `p`.
    fn hit(&self, p: [f64; 3], d: [f64; 3]) -> f64 {
        let (mut enter, mut leave) = (0.0f64, f64::INFINITY);
        for (n, limit) in &self.0 {
            let dot = |v: [f64; 3]| n[0] * v[0] + n[1] * v[1] + n[2] * v[2];
            let (room, speed) = (limit - dot(p), dot(d));
            if speed.abs() < 1e-12 {
                if room < 0.0 {
                    return f64::INFINITY;
                }
            } else if speed > 0.0 {
                leave = leave.min(room / speed);
            } else {
                enter = enter.max(room / speed);
            }
        }
        if enter > 0.0 && enter < leave {
            enter
        } else {
            f64::INFINITY
        }
    }
}

/// The building as it is on the map.
pub fn building() -> Vec<Solid> {
    let [w, d] = SIZE;
    let mut all = vec![
        Solid::block([-0.2, -0.2, -0.2], [w + 0.2, d + 0.2, 0.0]),
        Solid::block([0.0, 0.0, STOREY - 0.2], [EDGE, d, STOREY]),
        // Outer walls.
        Solid::block([-0.2, -0.2, 0.0], [0.0, d + 0.2, 5.0]),
        Solid::block([w, -0.2, 0.0], [w + 0.2, d + 0.2, 5.0]),
        Solid::block([0.0, -0.2, 0.0], [w, 0.0, 5.0]),
        Solid::block([0.0, d, 0.0], [w, d + 0.2, 5.0]),
        // Below, a wall with a doorway of 1.2 m; above, one with two.
        Solid::block([5.0, 0.0, 0.0], [5.15, 5.4, STOREY - 0.2]),
        Solid::block([5.0, 6.6, 0.0], [5.15, d, STOREY - 0.2]),
        Solid::block([5.0, 3.4, STOREY], [5.15, 8.6, 5.0]),
        // A pipe across the hall, 0.8 m up, and a shelf.
        Solid::block([12.0, 3.0, 0.8], [12.2, 9.0, 0.95]),
        Solid::block([15.0, 5.0, 0.0], [17.0, 6.0, 1.6]),
    ];
    all.extend(RAMPS.map(Solid::ramp));
    all
}

/// Height of the ground at the storey that `z` belongs to.
pub fn ground(x: f64, y: f64, z: f64) -> f64 {
    let mut found = 0.0;
    if x < EDGE {
        if z > STOREY - 0.5 {
            found = STOREY;
        }
    } else if RAMPS.iter().any(|r| y > r[0] && y < r[1]) {
        let ramp = STOREY * (1.0 - (x - EDGE) / RAMP);
        if ramp > 0.0 && z > ramp - 0.5 {
            found = ramp;
        }
    }
    found
}

/// Somebody who walks to and fro.
#[allow(dead_code)]
pub fn person(at: [f64; 3]) -> Solid {
    let [x, y, z] = at;
    Solid::block([x - 0.2, y - 0.2, z], [x + 0.2, y + 0.2, z + 1.7])
}

/// Even noise of about a centimetre, always the same.
struct Noise(u64);

impl Noise {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        0.03 * ((self.0 >> 40) as f64 / (1u64 << 24) as f64 - 0.5)
    }
}

/// One turn of a lidar: `rings` between two elevations, tilted uphill by `pitch`
/// along `yaw`.
fn lidar(
    solids: &[Solid],
    sensor: Point3D,
    (yaw, pitch): (f64, f64),
    (rings, low, high): (usize, f64, f64),
    around: usize,
    noise: &mut Noise,
) -> Vec<Point3D> {
    let mut points = Vec::new();
    let from = [sensor.x, sensor.y, sensor.z];
    for ring in 0..rings {
        let up = (low + (high - low) * ring as f64 / (rings - 1) as f64).to_radians();
        for k in 0..around {
            let turn = k as f64 * std::f64::consts::TAU / around as f64;
            let (x, y, z) = (up.cos() * turn.cos(), up.cos() * turn.sin(), up.sin());
            let (x, z) = (
                x * pitch.cos() - z * pitch.sin(),
                x * pitch.sin() + z * pitch.cos(),
            );
            let d = [
                x * yaw.cos() - y * yaw.sin(),
                x * yaw.sin() + y * yaw.cos(),
                z,
            ];
            let away = solids
                .iter()
                .map(|s| s.hit(from, d))
                .fold(f64::INFINITY, f64::min);
            if away < RANGE {
                let r = away + noise.next();
                points.push(Point3D::new(
                    from[0] + r * d[0],
                    from[1] + r * d[1],
                    from[2] + r * d[2],
                ));
            }
        }
    }
    points
}

/// The points of a map, as somebody with a scanner on a stick would take them, `around` for each
/// turn and ring.
pub fn survey(solids: &[Solid], around: usize) -> Vec<Point3D> {
    let mut noise = Noise(1);
    let mut points = Vec::new();
    let mut take = |x: f64, y: f64, z: f64| {
        let sensor = Point3D::new(x, y, z + 1.3);
        points.extend(lidar(
            solids,
            sensor,
            (0.0, 0.0),
            (90, -89.0, 60.0),
            around,
            &mut noise,
        ));
    };
    for i in 0..12 {
        for y in [2.0, 4.5, 7.5, 10.0] {
            let x = 1.0 + 2.0 * i as f64;
            take(x, y, 0.0);
            if ground(x, y, 9.0) > 0.0 {
                take(x, y, ground(x, y, 9.0));
            }
        }
    }
    points
}

/// Where the robot was, and what it was doing.
#[derive(Debug, Clone, Copy)]
#[allow(dead_code)]
pub struct Step {
    pub time: f64,
    pub position: Point3D,
    pub yaw: f64,
    pub speed: f64,
    pub status: NavigationStatus,
    /// The command that came back.
    pub sent: (f64, f64),
}

/// Drive until it arrives or gives up. `things` are those that the map does not
/// show, at a time. Fails if the robot drives off an edge or into something.
pub fn drive(
    navigator: &mut impl Drives,
    from: Point3D,
    things: impl Fn(f64) -> Vec<Solid>,
    longest: f64,
) -> Result<Vec<Step>, String> {
    drive_in(&building(), navigator, from, things, longest, |_, _| ())
}

/// The same in a building with other things in it. `watch` is told of each step
/// and what the lidar saw last.
pub fn drive_in(
    known: &[Solid],
    navigator: &mut impl Drives,
    from: Point3D,
    things: impl Fn(f64) -> Vec<Solid>,
    longest: f64,
    mut watch: impl FnMut(&TerrainNavigator, &[Point3D]),
) -> Result<Vec<Step>, String> {
    let mut trip = Trip::from(from);
    let mut steps = Vec::new();
    for _ in 0..(longest / navigator.navigator().period()) as usize {
        let Some(step) = trip.step(known, navigator, &things)? else {
            break;
        };
        watch(navigator.navigator(), &trip.seen);
        steps.push(step);
    }
    Ok(steps)
}

/// A drive, step by step.
pub struct Trip {
    k: usize,
    pose: Pose2D,
    z: f64,
    v: f64,
    w: f64,
    /// By the lidar at last.
    seen: Vec<Point3D>,
    noise: Noise,
    over: bool,
}

impl Trip {
    pub fn from(from: Point3D) -> Self {
        Self {
            k: 0,
            pose: Pose2D::new(from.x, from.y, 0.0),
            z: from.z,
            v: 0.0,
            w: 0.0,
            seen: Vec::new(),
            noise: Noise(7),
            over: false,
        }
    }

    /// `None` once it has arrived or given up. Fails if it falls or hits something.
    pub fn step(
        &mut self,
        known: &[Solid],
        navigator: &mut impl Drives,
        things: impl Fn(f64) -> Vec<Solid>,
    ) -> Result<Option<Step>, String> {
        if self.over {
            return Ok(None);
        }
        let dt = navigator.navigator().period();
        let limits = (3.0 * dt, 3.5 * dt);
        let (pose, z, v, w) = (self.pose, self.z, self.v, self.w);
        let time = self.k as f64 * dt;
        let ahead = ground(
            pose.x + 0.1 * pose.yaw.cos(),
            pose.y + 0.1 * pose.yaw.sin(),
            z,
        );
        let pitch = ((ahead - z) / 0.1).atan();
        if self.k % 4 == 0 {
            let solids: Vec<Solid> = known.iter().cloned().chain(things(time)).collect();
            let sensor = Point3D::new(pose.x, pose.y, z + SENSOR);
            let points = lidar(
                &solids,
                sensor,
                (pose.yaw, pitch),
                (24, -30.0, 10.0),
                240,
                &mut self.noise,
            );
            self.seen.clone_from(&points);
            navigator.see(&PointScan {
                sensor,
                time,
                points,
            });
        }
        self.k += 1;
        let position = Point3D::new(pose.x, pose.y, z);
        let update = navigator.go(&TerrainState {
            position,
            yaw: pose.yaw,
            linear: v,
            angular: w,
            time,
        });
        let step = Step {
            time,
            position,
            yaw: pose.yaw,
            speed: v,
            status: update.status,
            sent: (update.linear, update.angular),
        };
        self.over = matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        );
        if self.over {
            return Ok(Some(step));
        }
        let v = v + (update.linear - v).clamp(-limits.0, limits.0);
        let w = w + (update.angular - w).clamp(-limits.1, limits.1);
        let pose = unicycle_step(pose, v * pitch.cos(), w, dt);
        let below = ground(pose.x, pose.y, z);
        if z - below > 0.1 {
            return Err(format!("it fell at ({:.2}, {:.2}, {z:.2})", pose.x, pose.y));
        }
        (self.pose, self.z, self.v, self.w) = (pose, below, v, w);
        let now = Point3D::new(pose.x, pose.y, below);
        let near = known.iter().cloned().chain(things(time + dt));
        let touched = near.enumerate().find(|(_, s)| s.touches(now, 0.2, 0.5));
        // Whoever walks into a robot that stands is to blame.
        if let Some((k, _)) = touched.filter(|_| v.abs() > 0.05) {
            return Err(format!(
                "it touched {} at {now} after {time:.1} s, at {v:.2} m/s",
                match k.checked_sub(known.len()) {
                    Some(thing) => format!("thing {thing}"),
                    None => "the building".into(),
                }
            ));
        }
        Ok(Some(step))
    }
}
