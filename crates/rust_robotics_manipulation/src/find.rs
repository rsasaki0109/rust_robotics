//! Finds things to take hold of in the points of a depth camera: flat surfaces, and what
//! stands on them or out of them, such as a box on a table, a button on a wall or the handle
//! of a door.
//!
//! No training and no picture of the thing is needed, only its size. It has to stand on, or
//! in front of, something flat that is seen around it.
//!
//! ```
//! use nalgebra::{Point3, Vector3};
//! use rust_robotics_manipulation::find::{surfaces, FindConfig};
//!
//! // A table, and a box of 6 x 10 x 8 cm on it, seen from above.
//! let mut points = Vec::new();
//! for i in -60..=60 {
//!     for j in -60..=60 {
//!         let (x, y) = (f64::from(i) * 0.005, f64::from(j) * 0.005);
//!         let on_box = (x - 0.1).abs() <= 0.03 && y.abs() <= 0.05;
//!         points.push(Point3::new(x, y, if on_box { 0.08 } else { 0.0 }));
//!     }
//! }
//! let eye = Point3::new(0.0, 0.0, 1.0);
//! let found = surfaces(&eye, &points, &FindConfig::default());
//! let size = Vector3::new(0.06, 0.10, 0.08);
//! let pose = found[0].bodies.iter().find_map(|b| b.as_box(&size, 0.01)).unwrap();
//! assert!((pose.translation.vector - Vector3::new(0.1, 0.0, 0.04)).norm() < 0.005);
//! ```

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{
    Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector2, Vector3,
};

#[derive(Debug, Clone)]
pub struct FindConfig {
    /// How far points of a flat surface are from it at most \[m\].
    pub flat: f64,
    /// Points further from each other than about this are not of the same thing \[m\].
    /// Has to be larger than what is between two pixels.
    pub apart: f64,
    /// What stands out less than this from a surface is a part of it \[m\].
    pub least: f64,
    /// And what stands out more does not belong to it \[m\].
    pub most: f64,
    /// Points that a surface has at least, and a thing on it.
    pub surface_points: usize,
    pub body_points: usize,
    /// Surfaces to look for at most.
    pub surfaces: usize,
}

impl Default for FindConfig {
    fn default() -> Self {
        Self {
            flat: 0.008,
            apart: 0.02,
            least: 0.012,
            most: 0.4,
            surface_points: 300,
            body_points: 12,
            surfaces: 10,
        }
    }
}

/// A flat piece that hangs together.
#[derive(Debug, Clone)]
pub struct Surface {
    /// Its middle. z points out of it to where it was seen from, x along its longer side.
    pub pose: Isometry3<f64>,
    /// Of the rectangle around it, along x and y \[m\].
    pub size: [f64; 2],
    pub points: usize,
    /// What stands on it or out of it, the largest first.
    pub bodies: Vec<Body>,
}

/// Something on or in front of a surface, as the box around it.
#[derive(Debug, Clone)]
pub struct Body {
    /// The middle, turned as the surface that it is on is in z, with x along its longer side.
    pub pose: Isometry3<f64>,
    /// Along x, y and z \[m\]. Taken to be solid down to the surface.
    pub size: Vector3<f64>,
    /// From the surface to the lowest point that was seen \[m\], e.g. below a handle.
    pub gap: f64,
    pub points: usize,
}

impl Body {
    /// Where a box of this size is, if this can be one: no side is off by more than
    /// `tolerance` \[m\]. A box looks the same from both ends, so it may be turned about.
    pub fn as_box(&self, size: &Vector3<f64>, tolerance: f64) -> Option<Isometry3<f64>> {
        let mut best: Option<(f64, [usize; 3])> = None;
        for axes in [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ] {
            // Axis k of the box lies along axis `axes[k]` of this.
            let off = (0..3).map(|k| (size[k] - self.size[axes[k]]).abs());
            let off = off.fold(0.0, f64::max);
            if off <= tolerance && best.map_or(true, |b| off < b.0) {
                best = Some((off, axes));
            }
        }
        let (_, axes) = best?;
        let axis = |k: usize| Vector3::ith(axes[k], 1.0);
        let turn = Matrix3::from_columns(&[axis(0), axis(1), axis(0).cross(&axis(1))]);
        let turn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(turn));
        // It stands on the surface.
        let up = (0..3).find(|k| axes[*k] == 2)?;
        let higher = 0.5 * (size[up] - self.size.z);
        let mut pose = self.pose * Translation3::new(0.0, 0.0, higher);
        pose.rotation *= turn;
        Some(pose)
    }
}

/// Picks points evenly at random, the same ones each time.
struct Dice(u64);

impl Dice {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }
}

/// n and d for all points p with n·p = d.
type Plane = (Vector3<f64>, f64);

/// Flat pieces in what was seen from `eye`, the largest planes first, with what is on them.
/// In the frame of the points, z of each towards the eye.
pub fn surfaces(eye: &Point3<f64>, points: &[Point3<f64>], config: &FindConfig) -> Vec<Surface> {
    let finite = |p: &&Point3<f64>| p.coords.iter().all(|v| v.is_finite());
    let all: Vec<Point3<f64>> = points.iter().filter(finite).copied().collect();
    let mut left = all.clone();
    let mut dice = Dice(0x9e37_79b9_7f4a_7c15);
    let mut found = Vec::new();
    for _ in 0..config.surfaces {
        let Some((mut normal, mut at)) = largest_plane(&left, config, &mut dice) else {
            break;
        };
        if normal.dot(&eye.coords) < at {
            (normal, at) = (-normal, -at);
        }
        let away = |p: &Point3<f64>| (normal.dot(&p.coords) - at).abs();
        let near = |p: &&Point3<f64>| away(p) <= config.flat;
        let on: Vec<Point3<f64>> = left.iter().filter(near).copied().collect();
        // Those a little further off are of the same one, or it would be found once more.
        left.retain(|p| away(p) > 2.0 * config.flat);
        for patch in clusters(&on, config.apart) {
            if patch.len() < config.surface_points {
                continue;
            }
            let (pose, size) = rectangle(&patch, &normal);
            // From the plane, not from its points one by one.
            let away = at - normal.dot(&pose.translation.vector);
            let pose = Translation3::from(normal * away) * pose;
            found.push(Surface {
                pose,
                size: [size.x, size.y],
                points: patch.len(),
                bodies: bodies(&all, &pose, [size.x, size.y], config),
            });
        }
    }
    found
}

/// What stands out of a surface.
fn bodies(
    all: &[Point3<f64>],
    surface: &Isometry3<f64>,
    size: [f64; 2],
    config: &FindConfig,
) -> Vec<Body> {
    let above = |p: &&Point3<f64>| {
        let p = surface.inverse_transform_point(p);
        let inside = 2.0 * p.x.abs() <= size[0] && 2.0 * p.y.abs() <= size[1];
        inside && p.z > config.least && p.z < config.most
    };
    let above: Vec<Point3<f64>> = all.iter().filter(above).copied().collect();
    let normal = surface.rotation * Vector3::z();
    let mut found = Vec::new();
    for body in clusters(&above, config.apart) {
        if body.len() < config.body_points {
            continue;
        }
        let (mut pose, size) = rectangle(&body, &normal);
        let heights = body.iter().map(|p| surface.inverse_transform_point(p).z);
        let (low, high) = extent(heights.collect());
        let here = surface
            .inverse_transform_point(&pose.translation.vector.into())
            .z;
        pose.translation.vector += normal * (0.5 * high - here);
        found.push(Body {
            pose,
            size: Vector3::new(size.x, size.y, high),
            gap: low,
            points: body.len(),
        });
    }
    found.sort_by_key(|b| std::cmp::Reverse(b.points));
    found
}

/// The plane with the most points on it.
fn largest_plane(points: &[Point3<f64>], config: &FindConfig, dice: &mut Dice) -> Option<Plane> {
    if points.len() < config.surface_points.max(3) {
        return None;
    }
    // Enough of them to compare planes by.
    let some: Vec<Point3<f64>> = (0..1000)
        .map(|_| points[dice.below(points.len())])
        .collect();
    // Points right on it count for more. Otherwise a plane askew through two that are only a
    // little apart, such as a wall and a door in it, would win.
    let on = |(n, d): &Plane| {
        let off = some
            .iter()
            .map(|p| (n.dot(&p.coords) - d) / (0.5 * config.flat));
        off.map(|off| (1.0 - off * off).max(0.0)).sum::<f64>()
    };
    let mut best: Option<(f64, Plane)> = None;
    for _ in 0..400 {
        let [a, b, c] = [0; 3].map(|_| some[dice.below(some.len())]);
        let Some(n) = (b - a).cross(&(c - a)).try_normalize(1e-6) else {
            continue;
        };
        let plane = (n, n.dot(&a.coords));
        let count = on(&plane);
        if best.map_or(true, |b| count > b.0) {
            best = Some((count, plane));
        }
    }
    let mut plane = best?.1;
    // Through the middle of all that is near.
    for _ in 0..3 {
        let (n, d) = plane;
        let near = |p: &&Point3<f64>| (n.dot(&p.coords) - d).abs() <= 0.6 * config.flat;
        let near: Vec<&Point3<f64>> = points.iter().filter(near).collect();
        if near.len() < 3 {
            return None;
        }
        let sum: Vector3<f64> = near.iter().map(|p| p.coords).sum();
        let middle = sum / near.len() as f64;
        let mut spread = Matrix3::zeros();
        for p in &near {
            let off = p.coords - middle;
            spread += off * off.transpose();
        }
        let axes = spread.symmetric_eigen();
        let n: Vector3<f64> = axes.eigenvectors.column(axes.eigenvalues.imin()).into();
        plane = (n, n.dot(&middle));
    }
    Some(plane)
}

/// Points that hang together, without those that have hardly any others around them, as
/// cameras give at edges. The largest first.
fn clusters(points: &[Point3<f64>], cell: f64) -> Vec<Vec<Point3<f64>>> {
    let mut cells: BTreeMap<[i64; 3], Vec<Point3<f64>>> = BTreeMap::new();
    for p in points {
        let key = [p.x, p.y, p.z].map(|v| (v / cell).floor() as i64);
        cells.entry(key).or_default().push(*p);
    }
    let around = |[x, y, z]: [i64; 3]| {
        (0..27).map(move |k| [x + k % 3 - 1, y + k / 3 % 3 - 1, z + k / 9 - 1])
    };
    let alone = |key: &[i64; 3]| {
        let near = around(*key).filter_map(|c| cells.get(&c));
        near.map(Vec::len).sum::<usize>() < 4
    };
    let mut to_do: BTreeSet<[i64; 3]> = cells.keys().filter(|k| !alone(k)).copied().collect();
    let mut found = Vec::new();
    while let Some(first) = to_do.pop_first() {
        let mut next = vec![first];
        let mut cluster = Vec::new();
        while let Some(key) = next.pop() {
            cluster.extend(&cells[&key]);
            next.extend(around(key).filter(|c| to_do.remove(c)));
        }
        found.push(cluster);
    }
    found.sort_by_key(|c| std::cmp::Reverse(c.len()));
    found
}

/// From where to where they go, but for the few that are far off.
fn extent(mut values: Vec<f64>) -> (f64, f64) {
    values.sort_unstable_by(f64::total_cmp);
    let few = values.len() / 100;
    (values[few], values[values.len() - 1 - few])
}

/// The smallest rectangle around points as seen along `normal`: its middle with x along the
/// longer side, and its size.
fn rectangle(points: &[Point3<f64>], normal: &Vector3<f64>) -> (Isometry3<f64>, Vector2<f64>) {
    let flat = UnitQuaternion::rotation_between(&Vector3::z(), normal)
        .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI));
    // As many as it takes.
    let every = points.len().div_ceil(1500);
    let points = points.iter().step_by(every);
    let points: Vec<Point3<f64>> = points.map(|p| flat.inverse_transform_point(p)).collect();
    let around = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        let x = extent(points.iter().map(|p| p.x * cos + p.y * sin).collect());
        let y = extent(points.iter().map(|p| p.y * cos - p.x * sin).collect());
        (x, y)
    };
    let area = |angle: f64| {
        let (x, y) = around(angle);
        (x.1 - x.0) * (y.1 - y.0)
    };
    let smallest = |angles: &mut dyn Iterator<Item = f64>| {
        let each = angles.map(|a| (area(a), a));
        each.min_by(|a, b| a.0.total_cmp(&b.0)).map_or(0.0, |a| a.1)
    };
    let step = 3.0_f64.to_radians();
    let rough = smallest(&mut (0..30).map(|k| f64::from(k) * step));
    let mut angle = smallest(&mut (-10..=10).map(|k| rough + 0.1 * f64::from(k) * step));
    let (x, y) = around(angle);
    let (sin, cos) = angle.sin_cos();
    let (u, v) = (0.5 * (x.0 + x.1), 0.5 * (y.0 + y.1));
    let z = points.iter().map(|p| p.z).sum::<f64>() / points.len() as f64;
    let middle = flat * Vector3::new(u * cos - v * sin, u * sin + v * cos, z);
    let mut size = Vector2::new(x.1 - x.0, y.1 - y.0);
    if size.y > size.x {
        angle += FRAC_PI_2;
        size = Vector2::new(size.y, size.x);
    }
    let turn = flat * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle);
    (Isometry3::from_parts(middle.into(), turn), size)
}

/// Whether a box that was found before is still there, by later points of the camera, from
/// wherever that is now. `None` if too little of its place is seen: it may be out of the
/// picture, or something is in front of it. Points may be `off` by so much \[m\].
///
/// It costs a fraction of [`surfaces`], so it can be asked all the time on the way there.
pub fn still_there(
    eye: &Point3<f64>,
    points: &[Point3<f64>],
    pose: &Isometry3<f64>,
    size: &Vector3<f64>,
    off: f64,
) -> Option<bool> {
    // Without its edges, as it may be a little beside its place.
    let half = 0.4 * size;
    let to_box = pose.inverse();
    let from = to_box * eye;
    let (mut seen, mut through) = (0, 0);
    for p in points {
        let ray = to_box * p - from;
        let long = ray.norm();
        let (mut near, mut far) = (0.0_f64, f64::INFINITY);
        for k in 0..3 {
            let (a, b) = ((-half[k] - from[k]) / ray[k], (half[k] - from[k]) / ray[k]);
            if ray[k].abs() > 1e-9 {
                (near, far) = (near.max(a.min(b)), far.min(a.max(b)));
            } else if from[k].abs() > half[k] {
                far = -1.0;
            }
        }
        if near > far || long.is_nan() || long <= 0.0 {
            continue;
        }
        // The point is at 1 along the ray. Its real front is a tenth of its size nearer.
        let behind = (1.0 - near) * long;
        if behind > off {
            through += 1;
        } else if behind > -off - 0.2 * size.max() {
            seen += 1;
        }
    }
    // Beside its place by a little, a thin one covers only a part of that.
    (seen + through >= 12).then_some(3 * seen >= through)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Any box: half its size, and where it is.
    type Solid = (Vector3<f64>, Isometry3<f64>);

    fn away(from: &Point3<f64>, ray: &Vector3<f64>, (half, pose): &Solid) -> Option<f64> {
        let (p, d) = (
            pose.inverse_transform_point(from),
            pose.inverse_transform_vector(ray),
        );
        let (mut near, mut far) = (0.0_f64, f64::INFINITY);
        for k in 0..3 {
            let (a, b) = ((-half[k] - p[k]) / d[k], (half[k] - p[k]) / d[k]);
            (near, far) = (near.max(a.min(b)), far.min(a.max(b)));
        }
        (near < far).then_some(near)
    }

    /// The points of a camera of 160 x 120 pixels. They are off by more the further they are,
    /// and at edges some float between what is in front and behind.
    fn seen(eye: &Isometry3<f64>, solids: &[Solid], dice: &mut Dice) -> Vec<Point3<f64>> {
        let from = Point3::from(eye.translation.vector);
        let mut even = || dice.below(1 << 20) as f64 / f64::from(1 << 20);
        let ray = |u: f64, v: f64| {
            eye.rotation * Vector3::new((u - 80.0) / 107.0, (v - 60.0) / 107.0, 1.0)
        };
        let depth = |ray: &Vector3<f64>| {
            let hits = solids.iter().filter_map(|s| away(&from, ray, s));
            hits.min_by(f64::total_cmp)
        };
        let mut points = Vec::new();
        for k in 0..160 * 120 {
            let (u, v) = (f64::from(k % 160) + 0.5, f64::from(k / 160) + 0.5);
            let (Some(z), beside) = (depth(&ray(u, v)), depth(&ray(u + 1.0, v))) else {
                continue;
            };
            let edge = beside.filter(|b| (b - z).abs() > 0.02 && even() < 0.3);
            let z = edge.map_or(z, |b| z + (b - z) * even());
            let off = (0..12).map(|_| even()).sum::<f64>() - 6.0;
            points.push(from + ray(u, v) * (z + off * (0.001 + 0.002 * z * z)));
        }
        points
    }

    fn looking(from: Point3<f64>, at: Point3<f64>) -> Isometry3<f64> {
        let turn = UnitQuaternion::face_towards(&(at - from), &Vector3::new(0.1, 0.2, 1.0));
        Isometry3::from_parts(from.coords.into(), turn)
    }

    fn floor() -> Solid {
        let half = Vector3::new(5.0, 5.0, 0.1);
        (half, Isometry3::translation(0.0, 0.0, -0.1))
    }

    #[test]
    fn finds_a_box_among_others_on_a_table() {
        let mut dice = Dice(7);
        let size = Vector3::new(0.05, 0.16, 0.12);
        let table = (
            Vector3::new(0.8, 0.3, 0.02),
            Isometry3::translation(0.0, 0.0, 0.58),
        );
        let (mut found, mut worst) = (0, [0.0_f64; 2]);
        for _ in 0..40 {
            let mut even = |a: f64, b: f64| a + (b - a) * dice.below(1000) as f64 / 1000.0;
            let (x, y, yaw) = (even(-0.35, 0.35), even(-0.15, 0.1), even(-1.5, 1.5));
            let place = |x: f64, y: f64, high: f64, yaw: f64| {
                Isometry3::translation(x, y, 0.6 + 0.5 * high)
                    * UnitQuaternion::from_euler_angles(0.0, 0.0, yaw)
            };
            let truth = place(x, y, size.z, yaw);
            let other = Vector3::new(0.1, 0.1, 0.2);
            let beside = place(if x > 0.0 { x - 0.32 } else { x + 0.32 }, y, other.z, 0.3);
            let solids = [floor(), table, (0.5 * size, truth), (0.5 * other, beside)];
            let eye = looking(Point3::new(0.0, -0.7, 1.15), Point3::new(0.0, 0.0, 0.6));
            let points = seen(&eye, &solids, &mut dice);
            let eye = Point3::from(eye.translation.vector);
            let all = surfaces(&eye, &points, &FindConfig::default());
            let boxes = all.iter().flat_map(|s| &s.bodies);
            let boxes: Vec<_> = boxes.filter_map(|b| b.as_box(&size, 0.015)).collect();
            assert!(boxes.len() <= 1, "{boxes:?}");
            let Some(pose) = boxes.first() else {
                continue;
            };
            found += 1;
            let off = (pose.translation.vector - truth.translation.vector).norm();
            // It looks the same from both ends.
            let turned = pose.rotation.angle_to(&truth.rotation);
            let ends = [Vector3::x_axis(), Vector3::y_axis(), Vector3::z_axis()].map(|axis| {
                let end = UnitQuaternion::from_axis_angle(&axis, PI);
                (pose.rotation * end).angle_to(&truth.rotation)
            });
            let turned = ends.into_iter().fold(turned, f64::min);
            worst = [worst[0].max(off), worst[1].max(turned)];
        }
        println!("{found} of 40, off by {worst:?}");
        assert!(
            found >= 38 && worst[0] < 0.01 && worst[1] < 0.1,
            "{found}, {worst:?}"
        );
    }

    #[test]
    fn finds_the_handle_of_a_door_and_a_button() {
        let mut dice = Dice(3);
        let block = |low: [f64; 3], high: [f64; 3]| -> Solid {
            let (low, high) = (Vector3::from(low), Vector3::from(high));
            (0.5 * (high - low), Isometry3::from(0.5 * (high + low)))
        };
        // A door 3 cm behind the wall around it, with gaps, and a room behind.
        let solids = [
            floor(),
            block([-0.1, -2.0, 0.0], [0.0, -0.5, 3.0]),
            block([-0.1, 0.5, 0.0], [0.0, 2.0, 3.0]),
            block([-0.07, -0.45, 0.01], [-0.03, 0.48, 2.05]),
            block([0.015, 0.36, 0.75], [0.035, 0.38, 1.05]),
            block([0.0, 0.62, 0.95], [0.02, 0.68, 1.01]),
        ];
        let eye = looking(Point3::new(0.95, 0.1, 1.0), Point3::new(0.0, 0.1, 0.95));
        let points = seen(&eye, &solids, &mut dice);
        let from = Point3::from(eye.translation.vector);
        let all = surfaces(&from, &points, &FindConfig::default());
        let handle = Vector3::new(0.3, 0.02, 0.065);
        let (door, handle) = all
            .iter()
            .find_map(|s| Some((s, s.bodies.iter().find_map(|b| b.as_box(&handle, 0.02))?)))
            .unwrap();
        // The side of the hinge, away from the handle.
        let edge = [0.5, -0.5].map(|k| {
            let across = if door.pose.rotation.transform_vector(&Vector3::x()).y.abs() > 0.7 {
                Vector3::new(k * door.size[0], 0.0, 0.0)
            } else {
                Vector3::new(0.0, k * door.size[1], 0.0)
            };
            (door.pose * Point3::from(across)).y
        });
        let hinge = edge[0].min(edge[1]);
        assert!((hinge + 0.45).abs() < 0.015, "{hinge} {door:?}");
        assert!((door.pose.translation.x + 0.03).abs() < 0.005);
        let off = handle.translation.vector - Vector3::new(0.0025, 0.37, 0.9);
        assert!(off.norm() < 0.015, "{off}");
        let button = Vector3::new(0.06, 0.06, 0.02);
        let bodies = all.iter().flat_map(|s| &s.bodies);
        let button: Vec<_> = bodies.filter_map(|b| b.as_box(&button, 0.012)).collect();
        assert_eq!(button.len(), 1);
        let off = button[0].translation.vector - Vector3::new(0.01, 0.65, 0.98);
        assert!(off.norm() < 0.01, "{off}");
    }

    #[test]
    fn tells_two_planes_apart_that_are_hardly_apart() {
        // A wall and a door 2 cm behind it, with a button near the edge between them.
        let mut dice = Dice(5);
        let block = |low: [f64; 3], high: [f64; 3]| -> Solid {
            let (low, high) = (Vector3::from(low), Vector3::from(high));
            (0.5 * (high - low), Isometry3::from(0.5 * (high + low)))
        };
        let size = Vector3::new(0.02, 0.06, 0.06);
        for off in [0.12, 0.1, 0.05] {
            let solids = [
                block([-0.1, 0.0, 0.0], [0.0, 1.0, 2.0]),
                block([-0.1, -1.0, 0.0], [-0.02, 0.0, 2.0]),
                block([0.0, off, 0.95], [0.02, off + 0.06, 1.01]),
            ];
            let eye = looking(
                Point3::new(0.42, off + 0.03, 0.98),
                Point3::new(0.0, off + 0.03, 0.98),
            );
            let points = seen(&eye, &solids, &mut dice);
            let from = Point3::from(eye.translation.vector);
            let all = surfaces(&from, &points, &FindConfig::default());
            let bodies = all.iter().flat_map(|s| &s.bodies);
            let found: Vec<_> = bodies.filter_map(|b| b.as_box(&size, 0.012)).collect();
            assert_eq!(found.len(), 1, "{off}: {all:?}");
            let off = found[0].translation.vector - Vector3::new(0.01, off + 0.03, 0.98);
            assert!(off.norm() < 0.005, "{off}");
        }
    }

    #[test]
    fn notices_that_something_is_gone() {
        let mut dice = Dice(3);
        let size = Vector3::new(0.05, 0.16, 0.12);
        let table = (
            Vector3::new(0.5, 0.5, 0.05),
            Isometry3::translation(0.0, 0.0, -0.05),
        );
        let at = |x: f64, y: f64| Isometry3::translation(x, y, 0.06);
        let place = at(0.0, 0.0);
        let near = |pose| (0.5 * size, pose);
        for from in [[0.6, 0.1, 0.6], [0.25, 0.0, 0.3], [0.05, 0.05, 0.4]] {
            let eye = looking(Point3::from(from), Point3::new(0.0, 0.0, 0.05));
            let from = Point3::from(eye.translation.vector);
            let mut there = |solids: &[Solid]| {
                still_there(&from, &seen(&eye, solids, &mut dice), &place, &size, 0.015)
            };
            assert_eq!(there(&[table, near(place)]), Some(true));
            // A little beside where it was thought to be.
            assert_eq!(there(&[table, near(at(0.008, -0.008))]), Some(true));
            assert_eq!(there(&[table]), Some(false));
            assert_eq!(there(&[table, near(at(0.0, 0.3))]), Some(false));
            // Something else in front.
            let middle = nalgebra::center(&from, &Point3::origin());
            let hides = (Vector3::repeat(0.08), Isometry3::from(middle.coords));
            assert_eq!(there(&[table, hides]), None);
        }
        // The camera looks elsewhere.
        let away = looking(Point3::new(0.6, 0.1, 0.6), Point3::new(0.6, 5.0, 0.5));
        let from = Point3::from(away.translation.vector);
        let points = seen(&away, &[table, near(place)], &mut dice);
        assert_eq!(still_there(&from, &points, &place, &size, 0.015), None);
    }

    #[test]
    fn takes_what_it_gets() {
        let eye = Point3::origin();
        let config = FindConfig::default();
        assert!(surfaces(&eye, &[], &config).is_empty());
        let nothing = vec![Point3::new(f64::NAN, 0.0, 0.0); 1000];
        assert!(surfaces(&eye, &nothing, &config).is_empty());
        assert!(surfaces(&eye, &[Point3::new(1.0, 0.0, 0.0); 1000], &config).len() <= 1);
        let line: Vec<_> = (0..1000)
            .map(|k| Point3::new(1.0, 0.001 * f64::from(k), 0.0))
            .collect();
        assert!(surfaces(&eye, &line, &config).len() <= 1);
    }
}
