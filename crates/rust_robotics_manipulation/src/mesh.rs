//! Triangle meshes for collision checks: reading them from STL, OBJ and DAE files,
//! and exact distances from their surfaces.
//!
//! Most checks need only the convex hull, for which a mesh is prepared once.
//! Where that comes close to something and the mesh is not convex, the
//! triangles themselves are searched with a tree of boxes. Something inside a
//! mesh without touching the surface counts as touching.

use std::collections::HashSet;
use std::sync::OnceLock;

use nalgebra::{Matrix3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::dae;

use crate::convex::{self, Need};
use crate::robot_model::Frame;

/// A mesh all of whose triangles are this close to the surface of its convex
/// hull is taken for convex \[m\].
const FLAT: f64 = 1e-4;

/// Share of the distance beyond the padding that is proven if more is not
/// asked for.
const PROVEN: f64 = 0.6;

type Triangle = [Vector3<f64>; 3];

/// The ends of the core and the radius.
type Capsule = (Vector3<f64>, Vector3<f64>, f64);

/// Triangles of a surface, in metres.
#[derive(Debug, Clone)]
pub struct Mesh {
    triangles: Vec<Triangle>,
    /// Tree over the triangles, the root first.
    nodes: Vec<Node>,
    hull: Hull,
    convex: bool,
    /// See [`Mesh::capsule`]; worked out once.
    capsule: OnceLock<Capsule>,
}

#[derive(Debug, Clone, PartialEq)]
struct Hull {
    corners: Vec<Vector3<f64>>,
    /// Outward normal of each side, and its distance from the origin along
    /// that. None if the points are in a plane, or rounding gets in the way:
    /// then the corners are all points.
    planes: Vec<Plane>,
    /// Corners next to each corner, one after the other, and where they start.
    neighbours: Vec<usize>,
    starts: Vec<usize>,
    /// Furthest corners towards some directions, see [`Hull::sector`].
    furthest: Vec<usize>,
}

/// With no more corners than this, looking at all of them is fastest.
const FEW: usize = 24;

impl Hull {
    /// Which of 24 directions is about the same: the main axis and the signs.
    fn sector(way: &Vector3<f64>) -> usize {
        let signs = [way.x, way.y, way.z].map(|v| usize::from(v > 0.0));
        way.iamax() * 8 + signs[0] + 2 * signs[1] + 4 * signs[2]
    }

    fn furthest(&self, way: &Vector3<f64>) -> Vector3<f64> {
        if self.furthest.is_empty() {
            return furthest(&self.corners, way);
        }
        // From corner to corner uphill: on a convex shape that ends at the top.
        let mut at = self.furthest[Self::sector(way)];
        let mut height = self.corners[at].dot(way);
        loop {
            let from = at;
            for &k in &self.neighbours[self.starts[from]..self.starts[from + 1]] {
                let along = self.corners[k].dot(way);
                if along > height {
                    (at, height) = (k, along);
                }
            }
            if at == from {
                return self.corners[at];
            }
        }
    }

    fn encloses(&self, p: &Vector3<f64>) -> bool {
        !self.planes.is_empty() && self.planes.iter().all(|(normal, d)| normal.dot(p) < *d)
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Node {
    centre: Vector3<f64>,
    half: Vector3<f64>,
    radius: f64,
    content: Content,
}

#[derive(Debug, Clone, PartialEq)]
enum Content {
    Triangle(usize),
    /// The first follows its parent.
    Children(usize),
}

/// The one of `points` furthest in a direction.
fn furthest(points: &[Vector3<f64>], way: &Vector3<f64>) -> Vector3<f64> {
    let mut best = (f64::NEG_INFINITY, 0);
    for (k, p) in points.iter().enumerate() {
        let along = p.dot(way);
        if along > best.0 {
            best = (along, k);
        }
    }
    points[best.1]
}

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

impl PartialEq for Mesh {
    /// All else follows from the triangles.
    fn eq(&self, other: &Self) -> bool {
        self.triangles == other.triangles
    }
}

impl Mesh {
    /// Mesh of the given triangles \[m\]. Those without an area are left out.
    pub fn new(triangles: Vec<[Vector3<f64>; 3]>) -> RoboticsResult<Self> {
        let finite = |t: &Triangle| t.iter().all(|p| p.iter().all(|v| v.is_finite()));
        if !triangles.iter().all(finite) {
            return Err(invalid("a mesh has corners that are not finite"));
        }
        let area = |t: &Triangle| (t[1] - t[0]).cross(&(t[2] - t[0])).norm();
        let mut triangles = triangles;
        triangles.retain(|t| area(t) > 1e-14);
        if triangles.is_empty() {
            return Err(invalid("a mesh needs triangles that have an area"));
        }
        let mut seen = HashSet::new();
        let points: Vec<Vector3<f64>> = triangles
            .iter()
            .flatten()
            .filter(|p| seen.insert([p.x, p.y, p.z].map(|v| (v + 0.0).to_bits())))
            .copied()
            .collect();
        let hull = convex_hull(&points);
        let on_hull = |t: &Triangle| {
            let on = |(normal, d): &(Vector3<f64>, f64)| t.iter().all(|p| normal.dot(p) > d - FLAT);
            hull.planes.iter().any(on)
        };
        let convex = triangles.iter().all(on_hull);
        let mut nodes = Vec::with_capacity(2 * triangles.len());
        let mut order: Vec<usize> = (0..triangles.len()).collect();
        build(&triangles, &mut order, &mut nodes);
        Ok(Self {
            triangles,
            nodes,
            hull,
            convex,
            capsule: OnceLock::new(),
        })
    }

    /// Read an STL file, binary or text.
    pub fn from_stl(data: &[u8]) -> RoboticsResult<Self> {
        // Binary files may start with "solid" too; their length gives them away.
        let count = data
            .get(80..84)
            .map(|n| u32::from_le_bytes([n[0], n[1], n[2], n[3]]) as usize);
        if let Some(count) = count {
            if count.checked_mul(50).and_then(|n| n.checked_add(84)) == Some(data.len()) {
                let corner = |bytes: &[u8]| {
                    let at = |k: usize| {
                        let b = &bytes[4 * k..4 * k + 4];
                        f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                    };
                    Vector3::new(at(0), at(1), at(2))
                };
                // The normal comes first.
                let triangle = |t: &[u8]| [corner(&t[12..]), corner(&t[24..]), corner(&t[36..])];
                return Self::new(data[84..].chunks_exact(50).map(triangle).collect());
            }
        }
        let text = std::str::from_utf8(data).map_err(|_| invalid("not an STL file"))?;
        if !text.trim_start().starts_with("solid") {
            return Err(invalid("not an STL file"));
        }
        let mut words = text.split_whitespace();
        let mut points = Vec::new();
        while let Some(word) = words.next() {
            if word == "vertex" {
                points.push(parse_point(&mut words)?);
            }
        }
        if points.len() % 3 != 0 {
            return Err(invalid("an STL file ends within a triangle"));
        }
        Self::new(points.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect())
    }

    /// Read the faces of a Wavefront OBJ file.
    pub fn from_obj(text: &str) -> RoboticsResult<Self> {
        let mut points: Vec<Vector3<f64>> = Vec::new();
        let mut triangles = Vec::new();
        for line in text.lines() {
            let mut words = line.split_whitespace();
            match words.next() {
                Some("v") => points.push(parse_point(&mut words)?),
                Some("f") => {
                    let corner = |word: &str| {
                        // Position, texture and normal; from the end if negative.
                        let index: i64 = word.split('/').next()?.parse().ok()?;
                        let index = match index < 0 {
                            true => points.len() as i64 + index,
                            false => index - 1,
                        };
                        points.get(usize::try_from(index).ok()?).copied()
                    };
                    let face: Option<Vec<_>> = words.map(corner).collect();
                    let face = face.ok_or_else(|| invalid(format!("bad OBJ face '{line}'")))?;
                    for k in 2..face.len() {
                        triangles.push([face[0], face[k - 1], face[k]]);
                    }
                }
                _ => {}
            }
        }
        Self::new(triangles)
    }

    /// Read a file whose name ends in `.stl` or `.obj`.
    pub fn from_named(name: &str, data: &[u8]) -> RoboticsResult<Self> {
        let lower = name.to_ascii_lowercase();
        let mesh = if lower.ends_with(".stl") {
            Self::from_stl(data)
        } else if lower.ends_with(".obj") {
            Self::from_obj(&String::from_utf8_lossy(data))
        } else if lower.ends_with(".dae") {
            Self::from_dae(&String::from_utf8_lossy(data))
        } else {
            Err(invalid("only STL, OBJ and DAE meshes can be read"))
        };
        mesh.map_err(|e| invalid(format!("mesh '{name}': {e}")))
    }

    /// Read the surfaces of a COLLADA file where its scene puts them, in metres.
    /// As in RViz and MoveIt, it does not matter which axis it calls up.
    pub fn from_dae(text: &str) -> RoboticsResult<Self> {
        Self::new(dae::triangles(text)?)
    }

    /// The mesh with its coordinates multiplied by `scale`.
    pub fn scaled(&self, scale: &Vector3<f64>) -> RoboticsResult<Self> {
        let point = |p: &Vector3<f64>| p.component_mul(scale);
        let triangles = self.triangles.iter();
        Self::new(triangles.map(|t| t.each_ref().map(point)).collect())
    }

    pub fn triangles(&self) -> &[[Vector3<f64>; 3]] {
        &self.triangles
    }

    /// Whether the mesh is its convex hull, give or take 0.1 mm.
    pub fn is_convex(&self) -> bool {
        self.convex
    }

    /// Corners of the convex hull.
    pub(crate) fn corners(&self) -> &[Vector3<f64>] {
        &self.hull.corners
    }

    /// Point of the convex hull furthest in a direction.
    pub(crate) fn furthest(&self, way: &Vector3<f64>) -> Vector3<f64> {
        self.hull.furthest(way)
    }

    /// A thin capsule around the mesh: the ends of its core and its radius.
    pub(crate) fn capsule(&self) -> Capsule {
        *self.capsule.get_or_init(|| self.thin_capsule())
    }

    fn thin_capsule(&self) -> Capsule {
        let n = self.corners().len() as f64;
        let mean = self.corners().iter().sum::<Vector3<f64>>() / n;
        let spread: Matrix3<f64> = self
            .corners()
            .iter()
            .map(|p| (p - mean) * (p - mean).transpose())
            .sum();
        let main = spread.symmetric_eigen().eigenvectors;
        let axes = (0..3).flat_map(|k| [Vector3::ith(k, 1.0), main.column(k).into_owned()]);
        let around = |axis: Vector3<f64>| {
            let side = axis.cross(&Vector3::ith(axis.iamin(), 1.0)).normalize();
            let turn = Matrix3::from_columns(&[side, axis.cross(&side), axis]);
            let turned = || self.corners().iter().map(|p| turn.tr_mul(p));
            let first = turn.tr_mul(&self.corners()[0]);
            let (low, high) = turned().fold((first, first), |(l, h), p| (l.inf(&p), h.sup(&p)));
            let centre = (low + high) / 2.0;
            let from_centre = || turned().map(|p| p - centre);
            let radius = from_centre().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max);
            let core = from_centre()
                .map(|p| p.z.abs() - (radius * radius - p.x * p.x - p.y * p.y).max(0.0).sqrt())
                .fold(0.0, f64::max);
            let end = |side: f64| turn * (centre + Vector3::z() * (side * core));
            // Rounding must not leave a corner outside.
            (end(-1.0), end(1.0), radius + 1e-9)
        };
        let volume =
            |(a, b, radius): &Capsule| radius * radius * ((a - b).norm() + radius * 4.0 / 3.0);
        axes.map(around)
            .min_by(|a, b| volume(a).total_cmp(&volume(b)))
            .expect("six axes")
    }

    /// The mesh made smaller about its middle, so that its flat sides are `by`
    /// further in.
    pub(crate) fn shrunk(&self, by: f64) -> RoboticsResult<Self> {
        let Node { centre, half, .. } = &self.nodes[0];
        let share = half.map(|h| ((h - by) / h).clamp(0.01, 1.0));
        let point = |p: &Vector3<f64>| centre + (p - centre).component_mul(&share);
        let triangles = self.triangles.iter();
        Self::new(triangles.map(|t| t.each_ref().map(point)).collect())
    }

    /// Whether a point is inside: the triangles go once around it.
    fn encloses(&self, p: &Vector3<f64>) -> bool {
        if !self.hull.encloses(p) {
            return false;
        }
        let mut angle = 0.0;
        for t in &self.triangles {
            let [a, b, c] = t.each_ref().map(|corner| corner - p);
            let (x, y, z) = (a.norm(), b.norm(), c.norm());
            let across = x * y * z + a.dot(&b) * z + b.dot(&c) * x + c.dot(&a) * y;
            angle += 2.0 * a.dot(&b.cross(&c)).atan2(across);
        }
        angle.abs() > 2.0 * std::f64::consts::PI
    }

    /// Distance to a convex shape, both in the coordinates of the mesh, given
    /// its point furthest in a direction, a lower bound on its distance from a
    /// point and a point of it. Of what is beyond the padding, a part may be
    /// missing.
    pub(crate) fn distance_to_convex(
        &self,
        support: impl Fn(&Vector3<f64>) -> Vector3<f64>,
        from_point: impl Fn(&Vector3<f64>) -> f64,
        within: &Vector3<f64>,
        need: Need,
        mut note: impl FnMut(usize),
    ) -> f64 {
        let mut nearest = Nearest::new(need);
        let mut stack = vec![(0.0, 0.0, 0)];
        while let Some((bound, _, k)) = stack.pop() {
            if !nearest.could_be(bound) {
                continue;
            }
            match self.nodes[k].content {
                Content::Triangle(index) => {
                    let t = &self.triangles[index];
                    let between = self.nodes[k].centre - within;
                    let distance = convex::distance(
                        |way| furthest(t, way),
                        &support,
                        between,
                        nearest.nearer(),
                    );
                    if nearest.could_be(distance) {
                        note(index);
                    }
                    if nearest.found(distance) {
                        return nearest.distance;
                    }
                }
                Content::Children(second) => {
                    let near = |k: usize| {
                        let node = &self.nodes[k];
                        let apart = from_point(&node.centre);
                        ((apart - node.radius).max(0.0), apart, k)
                    };
                    push_nearer_last(&mut stack, near(k + 1), near(second));
                }
            }
        }
        match self.encloses(within) {
            true => 0.0,
            false => nearest.proven(),
        }
    }

    /// Distance to another mesh, whose pose in the coordinates of this one is
    /// given.
    pub(crate) fn distance_to_mesh(
        &self,
        other: &Self,
        pose: &Frame,
        need: Need,
        mut note: impl FnMut(usize, usize),
    ) -> f64 {
        let to_other = pose.inverse();
        // How far a box of the one reaches along the axes of the other.
        let (reach_a, reach_b) = (to_other.spread(), pose.spread());
        let near = |k: usize, l: usize| {
            let (a, b) = (&self.nodes[k], &other.nodes[l]);
            let centre = pose.transform(&b.centre);
            let gap = |apart: Vector3<f64>, half: Vector3<f64>| {
                (apart.abs() - half).sup(&Vector3::zeros()).norm_squared()
            };
            let from_a = gap(centre - a.centre, a.half + reach_b * b.half);
            let back = to_other.transform(&a.centre) - b.centre;
            let from_b = gap(back, b.half + reach_a * a.half);
            let apart = (centre - a.centre).norm();
            (from_a.max(from_b).sqrt(), apart, (k, l))
        };
        let mut nearest = Nearest::new(need);
        let mut stack = vec![near(0, 0)];
        while let Some((bound, _, (k, l))) = stack.pop() {
            if !nearest.could_be(bound) {
                continue;
            }
            let (a, b) = (&self.nodes[k], &other.nodes[l]);
            match (&a.content, &b.content) {
                (Content::Triangle(first), Content::Triangle(second)) => {
                    let s = &self.triangles[*first];
                    let t = other.triangles[*second]
                        .each_ref()
                        .map(|p| pose.transform(p));
                    let between = a.centre - t[0];
                    let distance = convex::distance(
                        |way| furthest(s, way),
                        |way| furthest(&t, way),
                        between,
                        nearest.nearer(),
                    );
                    if nearest.could_be(distance) {
                        note(*first, *second);
                    }
                    if nearest.found(distance) {
                        return nearest.distance;
                    }
                }
                (Content::Children(second), other)
                    if a.radius >= b.radius || matches!(other, Content::Triangle(_)) =>
                {
                    push_nearer_last(&mut stack, near(k + 1, l), near(*second, l));
                }
                (_, Content::Children(second)) => {
                    push_nearer_last(&mut stack, near(k, l + 1), near(k, *second));
                }
                (_, Content::Triangle(_)) => unreachable!("covered by the arm before"),
            }
        }
        let inside = self.encloses(&pose.transform(&other.triangles[0][0]))
            || other.encloses(&to_other.transform(&self.triangles[0][0]));
        match inside {
            true => 0.0,
            false => nearest.proven(),
        }
    }
}

fn parse_point<'a>(words: &mut impl Iterator<Item = &'a str>) -> RoboticsResult<Vector3<f64>> {
    let mut next = || words.next().and_then(|w| w.parse::<f64>().ok());
    match (next(), next(), next()) {
        (Some(x), Some(y), Some(z)) => Ok(Vector3::new(x, y, z)),
        _ => Err(invalid("a corner of a mesh needs three numbers")),
    }
}

/// Adds two parts to look at: a lower bound on the distance of each, and that
/// of their middles, which decides if the bounds are the same.
fn push_nearer_last<T>(stack: &mut Vec<(f64, f64, T)>, a: (f64, f64, T), b: (f64, f64, T)) {
    if (a.0, a.1) < (b.0, b.1) {
        stack.extend([b, a]);
    } else {
        stack.extend([a, b]);
    }
}

/// The smallest distance found so far.
pub(crate) struct Nearest {
    pub(crate) distance: f64,
    need: Need,
}

impl Nearest {
    pub(crate) fn new(need: Need) -> Self {
        Self {
            distance: f64::INFINITY,
            need,
        }
    }

    /// What a further distance is needed for: only a smaller one matters.
    pub(crate) fn nearer(&self) -> Need {
        Need {
            enough: self.proven(),
            ..self.need
        }
    }

    /// Notes a distance worked out for [`Self::nearer`]. Whether no other
    /// needs to be looked at.
    pub(crate) fn found(&mut self, distance: f64) -> bool {
        if self.could_be(distance) {
            self.distance = distance;
        }
        self.need.touching(self.distance)
    }

    pub(crate) fn proven(&self) -> f64 {
        let Need {
            padding,
            least,
            enough,
        } = self.need;
        if self.distance >= enough {
            enough
        } else if self.distance >= least {
            least
        } else if padding.is_finite() {
            padding + PROVEN * (self.distance - padding)
        } else {
            self.distance
        }
    }

    pub(crate) fn could_be(&self, bound: f64) -> bool {
        bound < self.proven()
    }
}

/// Appends the tree over the triangles in `order`.
fn build(triangles: &[Triangle], order: &mut [usize], nodes: &mut Vec<Node>) {
    let points = || order.iter().flat_map(|&t| &triangles[t]);
    let first = triangles[order[0]][0];
    let (low, high) = points().fold((first, first), |(l, h), p| (l.inf(p), h.sup(p)));
    let centre = (low + high) / 2.0;
    let radius = points().map(|p| (p - centre).norm()).fold(0.0, f64::max);
    let index = nodes.len();
    nodes.push(Node {
        centre,
        half: (high - low) / 2.0,
        radius,
        content: Content::Triangle(order[0]),
    });
    if order.len() > 1 {
        let axis = (high - low).imax();
        let along = |t: &usize| triangles[*t].iter().map(|p| p[axis]).sum::<f64>();
        let middle = order.len() / 2;
        order.select_nth_unstable_by(middle, |a, b| along(a).total_cmp(&along(b)));
        let (left, right) = order.split_at_mut(middle);
        build(triangles, left, nodes);
        nodes[index].content = Content::Children(nodes.len());
        build(triangles, right, nodes);
    }
}

type Plane = (Vector3<f64>, f64);

fn convex_hull(points: &[Vector3<f64>]) -> Hull {
    let exact = points;
    let everything = || Hull {
        corners: exact.to_vec(),
        planes: Vec::new(),
        neighbours: Vec::new(),
        starts: Vec::new(),
        furthest: Vec::new(),
    };
    // Many points in a plane or on a line, give or take the last digit of the
    // file, make faces of which it is anyone's guess where they look. So close
    // ones become one, and all move by less than is of interest.
    let first = points.first().copied().unwrap_or_default();
    let (low, high) = points
        .iter()
        .fold((first, first), |(l, h), p| (l.inf(p), h.sup(p)));
    let size = (high - low).norm();
    let mut cells = HashSet::new();
    let mut rng = StdRng::seed_from_u64(0);
    let cell = |p: &Vector3<f64>| [0, 1, 2].map(|i| ((p[i] - low[i]) / (1e-6 * size)) as i64);
    let (kept, points): (Vec<usize>, Vec<Vector3<f64>>) = (points.iter().enumerate())
        .filter(|(_, p)| cells.insert(cell(p)))
        .map(|(k, p)| {
            let by = Vector3::from_fn(|_, _| rng.random_range(-1e-7..1e-7));
            (k, p + by * size)
        })
        .unzip();
    let by = |score: &dyn Fn(&Vector3<f64>) -> f64| {
        let best = |a: &usize, b: &usize| score(&points[*a]).total_cmp(&score(&points[*b]));
        (0..points.len()).max_by(best).unwrap_or(0)
    };
    // Four corners far apart.
    let a = by(&|p| -p.x);
    let b = by(&|p| (p - points[a]).norm_squared());
    let edge = points[b] - points[a];
    let c = by(&|p| (p - points[a]).cross(&edge).norm_squared());
    let normal = edge.cross(&(points[c] - points[a]));
    let d = by(&|p| (p - points[a]).dot(&normal).abs());
    let slack = 1e-11 * size;
    let height = (points[d] - points[a]).dot(&normal).abs();
    if normal.norm() < 1e-12 || height < 1e-6 * size * normal.norm() {
        return everything();
    }
    let plane = |[i, j, k]: [usize; 3]| {
        let normal = (points[j] - points[i]).cross(&(points[k] - points[i]));
        let normal = normal / normal.norm();
        (normal, normal.dot(&points[i]))
    };
    /// A face, with the points outside it that no other face has.
    struct Face {
        corners: [usize; 3],
        plane: Plane,
        outside: Vec<usize>,
    }
    let above = |(normal, d): &Plane, k: usize| normal.dot(&points[k]) - d;
    let mut faces: Vec<Face> = Vec::new();
    for ([i, j, k], opposite) in [
        ([a, b, c], d),
        ([a, b, d], c),
        ([a, c, d], b),
        ([b, c, d], a),
    ] {
        let corners = match above(&plane([i, j, k]), opposite) < 0.0 {
            true => [i, j, k],
            false => [i, k, j],
        };
        faces.push(Face {
            corners,
            plane: plane(corners),
            outside: Vec::new(),
        });
    }
    // Points go to the first face that they are outside of; those that are
    // outside of none are inside for good.
    let hand_out = |points: Vec<usize>, faces: &mut [Face]| {
        for k in points {
            let mut outer = faces.iter_mut();
            if let Some(face) = outer.find(|f| above(&f.plane, k) > slack) {
                face.outside.push(k);
            }
        }
    };
    hand_out((0..points.len()).collect(), &mut faces);
    while let Some(face) = faces.iter().rev().find(|face| !face.outside.is_empty()) {
        let height = |k: &usize| above(&face.plane, *k);
        let highest = |a: &usize, b: &usize| height(a).total_cmp(&height(b));
        let Some(new) = face.outside.iter().copied().max_by(highest) else {
            break;
        };
        let (seen, kept): (Vec<Face>, Vec<Face>) = std::mem::take(&mut faces)
            .into_iter()
            .partition(|face| above(&face.plane, new) > slack);
        faces = kept;
        let mut edges: Vec<(usize, usize)> = Vec::with_capacity(3 * seen.len());
        for face in &seen {
            let [i, j, k] = face.corners;
            edges.extend([(i, j), (j, k), (k, i)]);
        }
        edges.sort_unstable();
        // Those between two such faces go.
        let rim = |&&(from, to): &&(usize, usize)| edges.binary_search(&(to, from)).is_err();
        let first = faces.len();
        for &(from, to) in edges.iter().filter(rim) {
            let corners = [from, to, new];
            faces.push(Face {
                corners,
                plane: plane(corners),
                outside: Vec::new(),
            });
        }
        let mut free: Vec<usize> = seen.into_iter().flat_map(|face| face.outside).collect();
        free.retain(|&k| k != new);
        if faces.len() > 2 * points.len() {
            // More than a hull can have.
            return everything();
        }
        hand_out(free, &mut faces[first..]);
    }
    let faces: Vec<([usize; 3], Plane)> = faces.iter().map(|f| (f.corners, f.plane)).collect();
    let planes: Vec<Plane> = faces.iter().map(|&(_, plane)| plane).collect();
    let inside = |p: &Vector3<f64>| planes.iter().all(|(n, d)| n.dot(p) <= d + 3e-6 * size);
    if !exact.iter().all(inside) {
        return everything();
    }
    // Each edge comes once in either direction.
    let mut edges: Vec<(usize, usize)> = faces
        .iter()
        .flat_map(|&([i, j, k], _)| [(i, j), (j, k), (k, i)])
        .collect();
    edges.sort_unstable();
    let mut used: Vec<usize> = edges.iter().map(|&(from, _)| from).collect();
    used.dedup();
    let corners: Vec<Vector3<f64>> = used.iter().map(|&k| exact[kept[k]]).collect();
    let mut hull = Hull {
        planes,
        neighbours: Vec::new(),
        starts: Vec::new(),
        furthest: Vec::new(),
        corners,
    };
    if hull.corners.len() > FEW {
        let index = |k: usize| used.partition_point(|&u| u < k);
        hull.neighbours = edges.iter().map(|&(_, to)| index(to)).collect();
        let start = |k: &usize| edges.partition_point(|&(from, _)| from < *k);
        hull.starts = used.iter().map(start).chain([edges.len()]).collect();
        hull.furthest = (0..24)
            .map(|sector| {
                let signs = |i: usize| if sector >> i & 1 == 1 { 1.0 } else { -1.0 };
                let main = |i: usize| if sector / 8 == i { 1.0 } else { 0.5 };
                let way = Vector3::from_fn(|i, _| signs(i) * main(i));
                let height = |k: &usize| hull.corners[*k].dot(&way);
                let all = 0..hull.corners.len();
                all.max_by(|a, b| height(a).total_cmp(&height(b)))
                    .unwrap_or(0)
            })
            .collect();
    }
    hull
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use nalgebra::Isometry3;

    const ROUGH: Need = Need {
        padding: 0.0,
        least: f64::INFINITY,
        enough: f64::INFINITY,
    };

    /// Surface of a box between two corners.
    pub(crate) fn boxed(low: [f64; 3], high: [f64; 3]) -> Vec<Triangle> {
        let corner =
            |k: usize| Vector3::from_fn(|i, _| if k >> i & 1 == 1 { high[i] } else { low[i] });
        let sides = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let halves = |[a, b, c, d]: [usize; 4]| [[a, b, c], [a, c, d]];
        let triangles = sides.into_iter().flat_map(halves);
        triangles.map(|t| t.map(corner)).collect()
    }

    /// An L of two boxes, the notch towards +x and +z.
    pub(crate) fn angle() -> Mesh {
        let mut triangles = boxed([0.0, 0.0, 0.0], [0.4, 0.1, 0.1]);
        triangles.extend(boxed([0.0, 0.0, 0.1], [0.1, 0.1, 0.4]));
        Mesh::new(triangles).unwrap()
    }

    fn box_distance(p: &Vector3<f64>, low: [f64; 3], high: [f64; 3]) -> f64 {
        let q = Vector3::from_fn(|i, _| p[i].clamp(low[i], high[i]));
        (p - q).norm()
    }

    #[test]
    fn knows_what_is_convex() {
        let cube = Mesh::new(boxed([0.0; 3], [1.0, 2.0, 3.0])).unwrap();
        assert!(cube.is_convex());
        assert_eq!(cube.corners().len(), 8);
        let angle = angle();
        assert!(!angle.is_convex());
        assert!(!angle.hull.planes.is_empty());
        // Points on a sphere are all corners.
        let mut rng = StdRng::seed_from_u64(1);
        let points: Vec<Vector3<f64>> = (0..400)
            .map(|_| Vector3::from_fn(|_, _| rng.random_range(-1.0..1.0)))
            .map(|p| p.normalize())
            .collect();
        let hull = convex_hull(&points);
        assert_eq!((hull.corners.len(), hull.planes.len()), (400, 796));
        for way in &points {
            let height = furthest(&points, way).dot(way);
            assert!((hull.furthest(way).dot(way) - height).abs() < 1e-8);
        }
    }

    #[test]
    fn capsule_holds_every_corner() {
        for mesh in [
            angle(),
            angle().scaled(&Vector3::new(3.0, 0.2, 1.0)).unwrap(),
        ] {
            let (a, b, radius) = mesh.capsule();
            for p in mesh.triangles().iter().flatten() {
                let along = b - a;
                let t = ((p - a).dot(&along) / along.norm_squared().max(1e-30)).clamp(0.0, 1.0);
                assert!((p - a - along * t).norm() <= radius);
            }
        }
    }

    #[test]
    fn distance_from_a_point_with_a_notch() {
        let mesh = angle();
        let mut rng = StdRng::seed_from_u64(2);
        let mut in_notch = 0;
        for _ in 0..3000 {
            let p = Vector3::from_fn(|_, _| rng.random_range(-0.2..0.6));
            let expected = box_distance(&p, [0.0; 3], [0.4, 0.1, 0.1]).min(box_distance(
                &p,
                [0.0, 0.0, 0.1],
                [0.1, 0.1, 0.4],
            ));
            let from = |need| mesh.distance_to_convex(|_| p, |q| (p - q).norm(), &p, need, |_| ());
            let found = from(Need::EXACT);
            assert!((found - expected).abs() < 1e-5, "{found} {expected}");
            let rough = from(ROUGH);
            assert!(rough <= expected + 1e-9 && rough >= 0.9 * PROVEN * expected - 1e-5);
            let hull = mesh.hull.encloses(&p);
            in_notch += usize::from(hull && expected > 0.0);
        }
        assert!(in_notch > 15, "{in_notch}");
    }

    #[test]
    fn distance_between_meshes_is_that_of_the_nearest_triangles() {
        let (a, b) = (
            angle(),
            angle().scaled(&Vector3::new(0.7, 1.0, 1.2)).unwrap(),
        );
        let mut rng = StdRng::seed_from_u64(3);
        let mut touching = 0;
        for _ in 0..200 {
            let mut draw = |r: f64| Vector3::from_fn(|_, _| rng.random_range(-r..r));
            let pose = Frame::new(&Isometry3::new(draw(0.5), draw(2.0)));
            let mut expected = f64::INFINITY;
            for s in a.triangles() {
                for t in b.triangles() {
                    let t = t.each_ref().map(|p| pose.transform(p));
                    let between = s[0] - t[0];
                    let (s, t) = (|w: &_| furthest(s, w), |w: &_| furthest(&t, w));
                    expected = expected.min(convex::distance(s, t, between, Need::EXACT));
                }
            }
            let there = a.distance_to_mesh(&b, &pose, Need::EXACT, |_, _| ());
            let back = b.distance_to_mesh(&a, &pose.inverse(), Need::EXACT, |_, _| ());
            assert!((there - back).abs() < 1e-5, "{there} {back}");
            // Or one is inside the other, which has no nearest triangles.
            assert!((there - expected).abs() < 1e-5 || there == 0.0);
            touching += usize::from(there == 0.0);
        }
        assert!(touching > 10 && touching < 190, "{touching}");
    }

    #[test]
    fn inside_counts_as_touching() {
        let mesh = angle();
        for (p, inside) in [([0.05, 0.05, 0.3], true), ([0.2, 0.05, 0.2], false)] {
            let mut small = boxed([-0.01; 3], [0.01; 3]);
            for corner in small.iter_mut().flatten() {
                *corner += Vector3::from(p);
            }
            let small = Mesh::new(small).unwrap();
            let same = Frame::new(&Isometry3::identity());
            for need in [ROUGH, Need::EXACT] {
                assert_eq!(
                    mesh.distance_to_mesh(&small, &same, need, |_, _| ()) == 0.0,
                    inside
                );
                assert_eq!(
                    small.distance_to_mesh(&mesh, &same, need, |_, _| ()) == 0.0,
                    inside
                );
            }
        }
    }

    #[test]
    fn reads_both_kinds_of_stl_and_obj() {
        let mesh = angle();
        let mut binary = b"solid, or so it says".to_vec();
        binary.resize(80, b' ');
        binary.extend((mesh.triangles().len() as u32).to_le_bytes());
        let mut text = String::from("solid angle\n");
        let mut obj = String::from("# angle\n");
        for t in mesh.triangles() {
            binary.extend([0u8; 12]);
            text += "facet normal 0 0 0\nouter loop\n";
            for p in t {
                for v in p.iter() {
                    binary.extend((*v as f32).to_le_bytes());
                }
                text += &format!("vertex {} {} {:e}\n", p.x, p.y, p.z);
                obj += &format!("v {} {} {}\n", p.x, p.y, p.z);
            }
            binary.extend([0u8; 2]);
            text += "endloop\nendfacet\n";
            obj += "f -3/1/1 -2//1 -1\n";
        }
        text += "endsolid angle\n";
        assert_eq!(Mesh::from_named("a.STL", text.as_bytes()).unwrap(), mesh);
        assert_eq!(Mesh::from_named("a.obj", obj.as_bytes()).unwrap(), mesh);
        let read = Mesh::from_stl(&binary).unwrap();
        for (a, b) in read.triangles().iter().zip(mesh.triangles()) {
            assert!(a.iter().zip(b).all(|(p, q)| (p - q).norm() < 1e-7));
        }
        assert!(Mesh::from_stl(&binary[..200]).is_err());
        assert!(Mesh::from_named("a.dae", b"").is_err());
        assert!(Mesh::from_obj("v 0 0 0\nf 1 2 3").is_err());
        let square = Mesh::from_obj("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4").unwrap();
        assert_eq!(square.triangles().len(), 2);
    }
}
