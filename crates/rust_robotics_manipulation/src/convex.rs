//! Distance between convex shapes (Gilbert, Johnson and Keerthi, 1988).

use nalgebra::Vector3;

/// Distances are this close to the exact ones \[m\], and never above them.
const TOLERANCE: f64 = 1e-6;
const ITERATIONS: usize = 64;

/// What a distance is wanted for, which saves working it out in full.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Need {
    /// Up to here it does not matter by how much two things are too close.
    pub padding: f64,
    /// Between this and `enough` it does not matter how far apart they are,
    /// only that they are so far.
    pub least: f64,
    /// From here on it does not matter how far apart they are.
    pub enough: f64,
}

impl Need {
    /// The distance itself.
    pub const EXACT: Self = Self {
        padding: f64::INFINITY,
        least: f64::INFINITY,
        enough: f64::INFINITY,
    };

    /// The same for a distance that is larger by `by`.
    pub fn plus(self, by: f64) -> Self {
        Self {
            padding: self.padding + by,
            least: self.least + by,
            enough: self.enough + by,
        }
    }

    /// Whether this distance settles it that two things are too close.
    pub fn touching(&self, distance: f64) -> bool {
        distance
            <= if self.padding.is_finite() {
                self.padding
            } else {
                0.0
            }
    }
}

/// Point of the convex hull of `points` closest to the origin, where the last
/// of them has brought it closer. Drops those that it does not depend on.
fn closest_to_origin(points: &mut Vec<Vector3<f64>>) -> Vector3<f64> {
    let mut best = (f64::INFINITY, 0usize, Vector3::zeros());
    let last = 1 << (points.len() - 1);
    for subset in last..2 * last {
        let mut chosen = [Vector3::zeros(); 4];
        let mut n = 0;
        for (k, p) in points.iter().enumerate() {
            if subset >> k & 1 == 1 {
                chosen[n] = *p;
                n += 1;
            }
        }
        // Weights of the point of the plane through them, by Cramer's rule.
        let a = chosen[0];
        let (u, v, w) = (chosen[1] - a, chosen[2] - a, chosen[3] - a);
        let weights = match n {
            1 => [1.0, 0.0, 0.0, 0.0],
            2 => {
                let t = -a.dot(&u) / u.norm_squared();
                [1.0 - t, t, 0.0, 0.0]
            }
            3 => {
                let normal = u.cross(&v);
                let area = normal.norm_squared();
                let s = -a.cross(&v).dot(&normal) / area;
                let t = -u.cross(&a).dot(&normal) / area;
                [1.0 - s - t, s, t, 0.0]
            }
            _ => {
                let volume = u.cross(&v).dot(&w);
                let r = -a.cross(&v).dot(&w) / volume;
                let s = -u.cross(&a).dot(&w) / volume;
                let t = -u.cross(&v).dot(&a) / volume;
                [1.0 - r - s - t, r, s, t]
            }
        };
        // False for those that are not a number, of flat subsets, as well.
        if !weights[..n].iter().all(|&w| w >= 0.0) {
            continue;
        }
        let point: Vector3<f64> = (0..n).map(|k| chosen[k] * weights[k]).sum();
        if point.norm_squared() < best.0 {
            best = (point.norm_squared(), subset, point);
        }
    }
    let mut k = 0;
    points.retain(|_| {
        k += 1;
        best.1 >> (k - 1) & 1 == 1
    });
    best.2
}

/// Distance between two convex shapes, given the point of each that is
/// furthest in a direction, and a vector from the second to the first. Of what
/// is beyond the padding, a tenth may be missing.
pub(crate) fn distance(
    first: impl Fn(&Vector3<f64>) -> Vector3<f64>,
    second: impl Fn(&Vector3<f64>) -> Vector3<f64>,
    between: Vector3<f64>,
    need: Need,
) -> f64 {
    nearest_points(first, second, between, need).0
}

/// The same, and the way from the nearest point of the second to that of the
/// first, as far as it was worked out.
pub(crate) fn nearest_points(
    first: impl Fn(&Vector3<f64>) -> Vector3<f64>,
    second: impl Fn(&Vector3<f64>) -> Vector3<f64>,
    between: Vector3<f64>,
    need: Need,
) -> (f64, Vector3<f64>) {
    let furthest = |way: &Vector3<f64>| first(way) - second(&-way);
    let mut nearest = furthest(&-between);
    let mut points = Vec::with_capacity(4);
    points.push(nearest);
    let mut proven = 0.0f64;
    for _ in 0..ITERATIONS {
        let length = nearest.norm();
        if length < TOLERANCE {
            return (0.0, nearest);
        }
        if need.touching(length) {
            return (length, nearest);
        }
        let point = furthest(&-nearest);
        // Nothing of the difference is nearer than the plane through here.
        proven = proven.max(point.dot(&nearest) / length);
        let enough = TOLERANCE.max(0.1 * (length - need.padding));
        if length - proven < enough
            || proven >= need.enough
            || (proven >= need.least && length < need.enough)
            || points.contains(&point)
            || points.len() == 4
        {
            break;
        }
        points.push(point);
        nearest = closest_to_origin(&mut points);
    }
    (proven, nearest)
}
