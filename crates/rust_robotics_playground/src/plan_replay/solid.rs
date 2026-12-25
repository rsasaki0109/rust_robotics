//! Triangles of all that collision checks know, for drawing.

use std::f32::consts::{PI, TAU};

use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::robot_model::Geometry;
use rust_robotics::manipulation::Shape;

pub type Point = Vector3<f32>;
pub type Triangle = [Point; 3];

/// Sides of what is round.
const SIDES: usize = 28;
/// Steps from one end of a cap to its rim.
const RINGS: usize = 7;

pub fn moved(triangles: &[Triangle], pose: &Isometry3<f64>) -> Vec<Triangle> {
    let pose: Isometry3<f32> = pose.cast();
    let to = |p: &Point| pose.rotation * p + pose.translation.vector;
    let each = triangles.iter();
    each.map(|t| [to(&t[0]), to(&t[1]), to(&t[2])]).collect()
}

pub fn of_geometry(geometry: &Geometry) -> Vec<Triangle> {
    match geometry {
        Geometry::Sphere { radius } => pill(0.0, *radius),
        Geometry::Box { size } => cuboid(&Vector3::zeros(), &(size / 2.0)),
        Geometry::Cylinder { radius, length } => {
            let (r, h) = (*radius as f32, *length as f32 / 2.0);
            turned(&[(0.0, -h), (r, -h), (r, h), (0.0, h)])
        }
        Geometry::Capsule { radius, length } => pill(length / 2.0, *radius),
        Geometry::Mesh { mesh, .. } => match mesh {
            Some(mesh) => mesh.triangles().iter().map(cast).collect(),
            None => Vec::new(),
        },
    }
}

pub fn of_shape(shape: &Shape) -> Vec<Triangle> {
    match shape {
        Shape::Sphere { radius } => pill(0.0, *radius),
        Shape::Capsule {
            half_length,
            radius,
        } => pill(*half_length, *radius),
        Shape::Box { half_extents } => cuboid(&Vector3::zeros(), half_extents),
        Shape::Mesh(mesh) => mesh.triangles().iter().map(cast).collect(),
        Shape::Voxels(voxels) => {
            let half = Vector3::repeat(voxels.size() / 2.0);
            let cubes = voxels.centres().map(|c| cuboid(&c.coords, &half));
            cubes.flatten().collect()
        }
    }
}

fn cast(t: &[Vector3<f64>; 3]) -> Triangle {
    t.map(|p| p.cast())
}

fn cuboid(middle: &Vector3<f64>, half: &Vector3<f64>) -> Vec<Triangle> {
    let (middle, half): (Point, Point) = (middle.cast(), half.cast());
    let corner = |k: usize| {
        let sign = |i: usize| if k >> i & 1 == 1 { 1.0 } else { -1.0 };
        middle + half.component_mul(&Vector3::new(sign(0), sign(1), sign(2)))
    };
    let sides = [
        [0, 1, 3, 2],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 3, 7, 6],
        [0, 2, 6, 4],
        [1, 3, 7, 5],
    ];
    let halves = sides.map(|s| {
        let [a, b, c, d] = s.map(corner);
        [[a, b, c], [a, c, d]]
    });
    halves.into_iter().flatten().collect()
}

/// Sphere, or capsule along z.
fn pill(half_length: f64, radius: f64) -> Vec<Triangle> {
    let (h, r) = (half_length as f32, radius as f32);
    let cap = |k: usize| (k as f32 / RINGS as f32 * PI / 2.0).sin_cos();
    let low = (0..=RINGS).map(|k| (r * cap(k).0, -h - r * cap(k).1));
    let high = (0..=RINGS).rev().map(|k| (r * cap(k).0, h + r * cap(k).1));
    turned(&low.chain(high).collect::<Vec<_>>())
}

/// What a line of radii and heights sweeps when it goes around z.
fn turned(line: &[(f32, f32)]) -> Vec<Triangle> {
    let at = |(r, z): (f32, f32), k: usize| {
        let (sin, cos) = (TAU * k as f32 / SIDES as f32).sin_cos();
        Vector3::new(r * cos, r * sin, z)
    };
    let mut triangles = Vec::new();
    for pair in line.windows(2) {
        for k in 0..SIDES {
            let [a, b] = [at(pair[0], k), at(pair[0], k + 1)];
            let [c, d] = [at(pair[1], k), at(pair[1], k + 1)];
            triangles.extend([[a, b, d], [a, d, c]]);
        }
    }
    let flat = |t: &Triangle| (t[1] - t[0]).cross(&(t[2] - t[0])).norm() <= 1e-12;
    triangles.retain(|t| !flat(t));
    triangles
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solids_have_their_size() {
        let most = |t: &[Triangle], axis: usize| {
            let all = t.iter().flatten().map(|p| p[axis].abs());
            all.fold(0.0, f32::max)
        };
        let cylinder = of_geometry(&Geometry::Cylinder {
            radius: 0.1,
            length: 0.4,
        });
        assert!((most(&cylinder, 0) - 0.1).abs() < 1e-6 && (most(&cylinder, 2) - 0.2).abs() < 1e-6);
        let capsule = of_shape(&Shape::Capsule {
            half_length: 0.2,
            radius: 0.1,
        });
        assert!((most(&capsule, 0) - 0.1).abs() < 1e-6 && (most(&capsule, 2) - 0.3).abs() < 1e-6);
        let half_extents = Vector3::new(0.1, 0.2, 0.3);
        let cuboid = of_shape(&Shape::Box { half_extents });
        assert_eq!(cuboid.len(), 12);
        let area = |t: &Triangle| (t[1] - t[0]).cross(&(t[2] - t[0])).norm() / 2.0;
        assert!((cuboid.iter().map(area).sum::<f32>() - 0.88).abs() < 1e-5);
    }
}
