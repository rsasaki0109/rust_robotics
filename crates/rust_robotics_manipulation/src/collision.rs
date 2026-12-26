//! Planning scene: the robot, world objects and an allowed collision
//! matrix, with self- and world-collision checks.
//!
//! The boxes, cylinders, capsules and spheres of the robot's links are taken
//! as they are, and so are meshes once they have been read
//! ([`RobotModel::load_meshes`](crate::RobotModel::load_meshes)). World objects
//! may be spheres, capsules, boxes, meshes or what a sensor has seen
//! ([`crate::voxels`]).
//!
//! Objects can be attached to a link ([`PlanningScene::attach_object`]) and
//! then move with it.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;
use web_time::Instant;

use nalgebra::{Isometry3, Point3, Translation3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::convex::{self, Need};
use crate::load::Load;
use crate::mesh::Mesh;
use crate::robot_model::{Follows, Frame, Geometry, KinematicChain, RobotModel};
use crate::voxels::Voxels;

mod never;
pub(crate) use never::overlooked;
pub use never::Overlooked;

/// World object shape, centred on its pose.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    Sphere {
        radius: f64,
    },
    /// Along local z; `half_length` excludes the caps.
    Capsule {
        half_length: f64,
        radius: f64,
    },
    Box {
        half_extents: Vector3<f64>,
    },
    /// In coordinates relative to the pose.
    Mesh(Arc<Mesh>),
    /// In coordinates relative to the pose.
    Voxels(Arc<Voxels>),
}

impl Shape {
    pub(crate) fn is_convex(&self) -> bool {
        match self {
            Shape::Mesh(mesh) => mesh.is_convex(),
            Shape::Voxels(voxels) => voxels.len() < 2,
            _ => true,
        }
    }
}

/// A named obstacle in the planning frame (the chain's base link).
#[derive(Debug, Clone, PartialEq)]
pub struct WorldObject {
    pub name: String,
    pub shape: Shape,
    pub pose: Isometry3<f64>,
}

impl WorldObject {
    pub fn new(name: impl Into<String>, shape: Shape, pose: Isometry3<f64>) -> Self {
        Self {
            name: name.into(),
            shape,
            pose,
        }
    }
}

/// Capsule between `a` and `b`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Capsule {
    a: Point3<f64>,
    b: Point3<f64>,
    radius: f64,
}

/// A body of the robot: a capsule rigidly attached to a chain link, in the
/// coordinates of the link's [`Frame`].
#[derive(Debug, Clone, PartialEq)]
struct Body {
    link: usize,
    local: Capsule,
    /// The shape itself, in the same coordinates, if it is not the capsule.
    solid: Option<Solid>,
    /// Index into the held objects.
    held: Option<usize>,
    /// The link that the shape belongs to, which may be one carried by
    /// `link`. For held objects their name.
    owner: String,
}

/// Where only the padding matters, a shape counts as the capsule or the convex
/// hull around it as long as that is this much further away \[m\].
const CLOSE: f64 = 0.02;

/// The same for a convex hull, which is quicker and fits better.
const NEAR: f64 = 0.005;

impl Need {
    /// From here on, a distance from something larger will do.
    fn far(&self) -> f64 {
        self.enough.min(self.padding + CLOSE)
    }

    /// What the distance of the hulls of hollow shapes is needed for: up to
    /// [`NEAR`], that of the shapes themselves is worked out.
    fn of_hulls(self) -> Self {
        Self {
            least: self.least.max(self.padding + NEAR),
            ..self
        }
    }
}

/// A shape that its capsule only encloses.
#[derive(Debug, Clone, PartialEq)]
enum Form {
    /// Half extents.
    Box(Vector3<f64>),
    /// Along z.
    Cylinder {
        half_length: f64,
        radius: f64,
    },
    Mesh(Arc<Mesh>),
    /// One of a mesh.
    Triangle([Vector3<f64>; 3]),
    /// Always checked voxel by voxel, see [`Placed::voxel_distance`].
    Voxels(Arc<Voxels>),
}

#[derive(Debug, Clone, PartialEq)]
struct Solid {
    pose: Frame,
    form: Form,
}

impl Solid {
    /// Its point furthest in a direction.
    fn furthest(&self, way: &Vector3<f64>) -> Vector3<f64> {
        let [x, y, z] = self.pose.components(way);
        self.pose.transform(&match &self.form {
            Form::Box(half) => {
                Vector3::new(half.x.copysign(x), half.y.copysign(y), half.z.copysign(z))
            }
            Form::Cylinder {
                half_length,
                radius,
            } => {
                let share = radius / x.hypot(y).max(f64::MIN_POSITIVE);
                Vector3::new(x * share, y * share, half_length.copysign(z))
            }
            Form::Mesh(mesh) => mesh.furthest(&Vector3::new(x, y, z)),
            Form::Triangle(corners) => {
                let along = |p: &Vector3<f64>| p.dot(&Vector3::new(x, y, z));
                let [a, b, c] = corners;
                let ab = if along(a) >= along(b) { a } else { b };
                if along(ab) >= along(c) {
                    *ab
                } else {
                    *c
                }
            }
            Form::Voxels(voxels) => {
                let (middle, half) = voxels.bounds().unwrap_or_default();
                let corner =
                    Vector3::new(half.x.copysign(x), half.y.copysign(y), half.z.copysign(z));
                middle + corner
            }
        })
    }

    /// Distance of its furthest point from the origin, at most.
    fn extent(&self) -> f64 {
        let around = match &self.form {
            Form::Box(half) => half.norm(),
            Form::Cylinder {
                half_length,
                radius,
            } => half_length.hypot(*radius),
            Form::Voxels(voxels) => {
                let (middle, half) = voxels.bounds().unwrap_or_default();
                middle.norm() + half.norm()
            }
            Form::Triangle(corners) => corners.iter().map(|p| p.norm()).fold(0.0, f64::max),
            Form::Mesh(mesh) => {
                let corners = mesh.corners().iter();
                let far = corners.map(|p| self.pose.transform(p).norm());
                return far.fold(0.0, f64::max);
            }
        };
        self.pose.origin.norm() + around
    }

    /// Distance from a point; not for meshes and voxels.
    fn point_distance(&self, p: &Vector3<f64>) -> f64 {
        let [x, y, z] = self.pose.components(&(p - self.pose.origin));
        match &self.form {
            Form::Box(half) => point_box_distance(&Point3::new(x, y, z), half),
            Form::Cylinder {
                half_length,
                radius,
            } => {
                let beside = (x.hypot(y) - radius).max(0.0);
                beside.hypot((z.abs() - half_length).max(0.0))
            }
            Form::Mesh(_) | Form::Triangle(_) | Form::Voxels(_) => 0.0,
        }
    }

    /// The mesh if it is one that is not convex.
    fn concave(&self) -> Option<&Mesh> {
        match &self.form {
            Form::Mesh(mesh) if !mesh.is_convex() => Some(mesh),
            _ => None,
        }
    }

    /// The distance, and by `note` the triangles of each, if they are hollow
    /// meshes, that are the nearest so far.
    fn distance(&self, other: &Self, need: Need, mut note: impl FnMut([Option<usize>; 2])) -> f64 {
        if let (Form::Box(a), Form::Box(b)) = (&self.form, &other.form) {
            return box_box_distance(&(self.pose, *a), &(other.pose, *b));
        }
        let hollow = self.concave().is_some() || other.concave().is_some();
        let hulls = convex::distance(
            |way| self.furthest(way),
            |way| other.furthest(way),
            self.pose.origin - other.pose.origin,
            if hollow { need.of_hulls() } else { need },
        );
        if hulls >= need.enough.min(need.padding + NEAR) {
            return hulls;
        }
        let (mesh, one, other, turned) = match (self.concave(), other.concave()) {
            (Some(mesh), _) => (mesh, self, other, false),
            (_, Some(mesh)) => (mesh, other, self, true),
            _ => return hulls,
        };
        let pose = one.pose.inverse().then(&other.pose);
        let mut note = |one, other| note(if turned { [other, one] } else { [one, other] });
        hulls.max(match &other.form {
            Form::Mesh(second) => mesh.distance_to_mesh(second, &pose, need, |one, other| {
                note(Some(one), Some(other))
            }),
            form => {
                let form = form.clone();
                let other = Solid { pose, form };
                mesh.distance_to_convex(
                    |way| other.furthest(way),
                    |p| other.point_distance(p),
                    &other.pose.origin,
                    need,
                    |one| note(Some(one), None),
                )
            }
        })
    }

    fn capsule_distance(&self, c: &Capsule, need: Need, note: impl FnMut(usize)) -> f64 {
        let inverse = self.pose.inverse();
        let a: Point3<f64> = inverse.transform(&c.a.coords).into();
        let b: Point3<f64> = inverse.transform(&c.b.coords).into();
        if let Form::Box(half) = &self.form {
            return (segment_box_distance(&a, &b, half) - c.radius).max(0.0);
        }
        let need = need.plus(c.radius);
        let end = |way: &Vector3<f64>| match way.dot(&(c.b - c.a)) > 0.0 {
            true => c.b.coords,
            false => c.a.coords,
        };
        let between = self.pose.origin - c.centre().coords;
        let hulls = match self.concave() {
            Some(_) => need.of_hulls(),
            None => need,
        };
        let mut apart = convex::distance(|way| self.furthest(way), end, between, hulls);
        if let (Some(mesh), true) = (self.concave(), apart < need.enough.min(need.padding + NEAR)) {
            apart = apart.max(mesh.distance_to_convex(
                |way| match way.dot(&(b - a)) > 0.0 {
                    true => b.coords,
                    false => a.coords,
                },
                |p| segment_segment_distance(&a, &b, &(*p).into(), &(*p).into()),
                &nalgebra::center(&a, &b).coords,
                need,
                note,
            ));
        }
        (apart - c.radius).max(0.0)
    }

    /// Whether the capsule around it is only used far away.
    fn is_box(&self) -> bool {
        matches!(self.form, Form::Box(_))
    }
}

/// A body or a world object in the planning frame.
#[derive(Debug, Clone)]
struct Placed {
    capsule: Capsule,
    solid: Option<Solid>,
}

impl Body {
    fn placed(&self, frame: &Frame) -> Placed {
        let solid = self.solid.as_ref();
        Placed {
            capsule: Capsule {
                a: frame.transform(&self.local.a.coords).into(),
                b: frame.transform(&self.local.b.coords).into(),
                radius: self.local.radius,
            },
            solid: solid.map(|solid| Solid {
                pose: frame.then(&solid.pose),
                form: solid.form.clone(),
            }),
        }
    }
}

/// Something the robot holds.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Held {
    pub(crate) name: String,
    pub(crate) shape: Shape,
    pub(crate) link: usize,
    /// Pose in the coordinates of the link.
    pub(crate) grip: Isometry3<f64>,
}

/// Clearance beyond the padding below which a motion counts as touching.
/// It bounds the number of steps of the continuous motion check \[m\].
pub(crate) const MOTION_MARGIN: f64 = 1e-4;

impl Capsule {
    fn centre(&self) -> Point3<f64> {
        nalgebra::center(&self.a, &self.b)
    }

    /// Radius of the sphere around the centre that contains the capsule.
    fn outer_radius(&self) -> f64 {
        nalgebra::distance(&self.a, &self.b) / 2.0 + self.radius
    }

    /// Lower bound on the distance to anything inside a sphere.
    fn sphere_gap(&self, centre: &Point3<f64>, radius: f64) -> f64 {
        nalgebra::distance(&self.centre(), centre) - self.outer_radius() - radius
    }
}

fn bounding_capsule(geometry: &Geometry, origin: &Isometry3<f64>) -> Option<Capsule> {
    let along = |half: f64, axis: Vector3<f64>, radius: f64| Capsule {
        a: origin * Point3::from(axis * -half),
        b: origin * Point3::from(axis * half),
        radius,
    };
    match geometry {
        Geometry::Sphere { radius } => Some(along(0.0, Vector3::z(), *radius)),
        Geometry::Cylinder { radius, length } => {
            // As thick as the cylinder, which counts where it is close.
            Some(along(length / 2.0, Vector3::z(), *radius))
        }
        Geometry::Capsule { radius, length } => Some(along(length / 2.0, Vector3::z(), *radius)),
        Geometry::Box { size } => {
            let half = size / 2.0;
            let (axis, long, a, b) = if half.x >= half.y && half.x >= half.z {
                (Vector3::x(), half.x, half.y, half.z)
            } else if half.y >= half.z {
                (Vector3::y(), half.y, half.x, half.z)
            } else {
                (Vector3::z(), half.z, half.x, half.y)
            };
            let radius = a.hypot(b);
            let core = (long - radius).max(0.0);
            let rim = (long - core).hypot(radius);
            Some(along(core, axis, rim))
        }
        Geometry::Mesh { mesh, .. } => mesh.as_ref().map(|mesh| {
            let (a, b, radius) = mesh.capsule();
            Capsule {
                a: origin * Point3::from(a),
                b: origin * Point3::from(b),
                radius,
            }
        }),
    }
}

fn solid_of(shape: &Shape, pose: Frame) -> Option<Solid> {
    match shape {
        Shape::Box { half_extents } => Some(Solid {
            pose,
            form: Form::Box(*half_extents),
        }),
        Shape::Mesh(mesh) => Some(Solid {
            pose,
            form: Form::Mesh(mesh.clone()),
        }),
        Shape::Voxels(voxels) => Some(Solid {
            pose,
            form: Form::Voxels(voxels.clone()),
        }),
        _ => None,
    }
}

/// The capsule around an object.
fn enclose(shape: &Shape, pose: &Isometry3<f64>) -> Capsule {
    let bounds = match shape {
        Shape::Sphere { radius } => Geometry::Sphere { radius: *radius },
        Shape::Capsule {
            half_length,
            radius,
        } => Geometry::Capsule {
            length: 2.0 * half_length,
            radius: *radius,
        },
        Shape::Box { half_extents } => Geometry::Box {
            size: 2.0 * half_extents,
        },
        Shape::Mesh(mesh) => Geometry::Mesh {
            filename: String::new(),
            scale: Vector3::repeat(1.0),
            mesh: Some(mesh.clone()),
        },
        Shape::Voxels(voxels) => {
            let (middle, half) = voxels.bounds().unwrap_or_default();
            let pose = pose * Translation3::from(middle);
            let size = 2.0 * half;
            return bounding_capsule(&Geometry::Box { size }, &pose).expect("not a mesh");
        }
    };
    bounding_capsule(&bounds, pose).expect("the mesh is there")
}

/// Squared distance between segments `p1q1` and `p2q2` (Ericson,
/// Real-Time Collision Detection, 5.1.9).
fn segment_segment_distance(
    p1: &Point3<f64>,
    q1: &Point3<f64>,
    p2: &Point3<f64>,
    q2: &Point3<f64>,
) -> f64 {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.norm_squared();
    let e = d2.norm_squared();
    let f = d2.dot(&r);
    let eps = 1e-14;
    let (s, t) = if a <= eps && e <= eps {
        (0.0, 0.0)
    } else if a <= eps {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(&r);
        if e <= eps {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(&d2);
            let denom = a * e - b * b;
            let mut s = if denom > eps {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1 - c2).norm()
}

fn point_box_distance(p: &Point3<f64>, half: &Vector3<f64>) -> f64 {
    let d = Vector3::new(
        (p.x.abs() - half.x).max(0.0),
        (p.y.abs() - half.y).max(0.0),
        (p.z.abs() - half.z).max(0.0),
    );
    d.norm()
}

/// Distance from segment `ab` (in the box frame) to an axis-aligned box. Half
/// the derivative of its square along the segment rises, linearly between the
/// places where the segment crosses the plane of a face; its zero is the
/// nearest point.
fn segment_box_distance(a: &Point3<f64>, b: &Point3<f64>, half: &Vector3<f64>) -> f64 {
    let d = b - a;
    let slope = |t: f64| -> f64 {
        let along = |i: usize| {
            let p = a[i] + t * d[i];
            d[i] * (p - p.clamp(-half[i], half[i]))
        };
        along(0) + along(1) + along(2)
    };
    let at = |t: f64| point_box_distance(&(a + d * t), half);
    let (mut lo, mut hi) = ((0.0, slope(0.0)), (1.0, slope(1.0)));
    if lo.1 >= 0.0 {
        return at(0.0);
    }
    if hi.1 <= 0.0 {
        return at(1.0);
    }
    for i in 0..3 {
        for face in [-half[i], half[i]] {
            // Never within the range if it is parallel to the face.
            let t = (face - a[i]) / d[i];
            if t > lo.0 && t < hi.0 {
                let there = (t, slope(t));
                if there.1 < 0.0 {
                    lo = there;
                } else {
                    hi = there;
                }
            }
        }
    }
    at(lo.0 + (hi.0 - lo.0) * lo.1 / (lo.1 - hi.1))
}

fn capsule_capsule_distance(c1: &Capsule, c2: &Capsule) -> f64 {
    (segment_segment_distance(&c1.a, &c1.b, &c2.a, &c2.b) - c1.radius - c2.radius).max(0.0)
}

/// Distance between two boxes given by their poses and half extents. Where
/// they are closest, or meet, an edge of one takes part.
fn box_box_distance(first: &(Frame, Vector3<f64>), second: &(Frame, Vector3<f64>)) -> f64 {
    let edges = |a: &(Frame, Vector3<f64>), b: &(Frame, Vector3<f64>)| {
        let to_b = b.0.inverse().then(&a.0);
        let mut best = f64::INFINITY;
        for k in 0..3 {
            for (u, v) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                let mut end = a.1;
                end[(k + 1) % 3] *= u;
                end[(k + 2) % 3] *= v;
                let mut other = end;
                other[k] = -end[k];
                let (p, q) = (to_b.transform(&end), to_b.transform(&other));
                best = best.min(segment_box_distance(&p.into(), &q.into(), &b.1));
            }
        }
        best
    };
    edges(first, second).min(edges(second, first))
}

impl Placed {
    fn object(object: &WorldObject) -> Self {
        Self {
            capsule: enclose(&object.shape, &object.pose),
            solid: solid_of(&object.shape, Frame::new(&object.pose)),
        }
    }

    /// Distance if everything but a box counts as its capsule.
    fn capsule_distance(&self, other: &Self) -> f64 {
        fn boxed(body: &Placed) -> Option<&Solid> {
            body.solid.as_ref().filter(|solid| solid.is_box())
        }
        match (boxed(self), boxed(other)) {
            (None, None) => capsule_capsule_distance(&self.capsule, &other.capsule),
            (Some(a), Some(b)) => a.distance(b, Need::EXACT, |_| ()),
            (Some(a), None) => a.capsule_distance(&other.capsule, Need::EXACT, |_| ()),
            (None, Some(b)) => b.capsule_distance(&self.capsule, Need::EXACT, |_| ()),
        }
    }

    /// The same if one of them is made of voxels.
    fn voxel_distance(
        &self,
        other: &Self,
        need: Need,
        note: impl FnMut(&Vector3<f64>, &Vector3<f64>),
    ) -> Option<f64> {
        let voxels = |body: &Self| match &body.solid {
            Some(Solid {
                form: Form::Voxels(voxels),
                pose,
            }) => Some((voxels.clone(), *pose)),
            _ => None,
        };
        let (other, (voxels, pose)) = match (voxels(self), voxels(other)) {
            (Some(voxels), _) => (other, voxels),
            (_, Some(voxels)) => (self, voxels),
            _ => return None,
        };
        let to_voxels = pose.inverse();
        let a = to_voxels.transform(&other.capsule.a.coords);
        let b = to_voxels.transform(&other.capsule.b.coords);
        let from_box = |middle: &Vector3<f64>, half: &Vector3<f64>| {
            let (a, b) = ((a - middle).into(), (b - middle).into());
            (segment_box_distance(&a, &b, half) - other.capsule.radius).max(0.0)
        };
        let from_voxel = |middle: &Vector3<f64>, half: &Vector3<f64>, need| {
            let mut pose = pose;
            pose.origin = pose.transform(middle);
            let cube = Placed {
                capsule: Capsule {
                    a: pose.origin.into(),
                    b: pose.origin.into(),
                    radius: half.norm(),
                },
                solid: Some(Solid {
                    pose,
                    form: Form::Box(*half),
                }),
            };
            other.distance(&cube, need)
        };
        Some(voxels.distance(from_box, from_voxel, need, note))
    }

    /// Distance, or a lower one that does as well for what it is needed for.
    fn distance(&self, other: &Self, need: Need) -> f64 {
        if let Some(distance) = self.voxel_distance(other, need, |_, _| ()) {
            return distance;
        }
        let least = self.capsule_distance(other);
        let exact = |body: &Self| body.solid.as_ref().map_or(true, Solid::is_box);
        if least >= need.far() || (exact(self) && exact(other)) {
            return least;
        }
        least.max(match (&self.solid, &other.solid) {
            (None, None) => least,
            (Some(a), Some(b)) => a.distance(b, need, |_| ()),
            (Some(a), None) => a.capsule_distance(&other.capsule, need, |_| ()),
            (None, Some(b)) => b.capsule_distance(&self.capsule, need, |_| ()),
        })
    }
}

/// The part of a shape that is nearest to another one: a triangle or a voxel,
/// and where it is in the coordinates of the shape.
type Part = (Frame, Form);

impl Placed {
    /// What is nearest of each of them, if they are not to be looked at as a
    /// whole. Distances between those parts are quick to work out.
    fn nearest_parts(&self, other: &Self, need: Need) -> [Option<Part>; 2] {
        let voxels = |body: &Self| match &body.solid {
            Some(solid) => matches!(solid.form, Form::Voxels(_)),
            None => false,
        };
        if voxels(self) || voxels(other) {
            let mut best = None;
            self.voxel_distance(other, need, |middle, half| {
                let mut pose = Frame::new(&Isometry3::identity());
                pose.origin = *middle;
                best = Some((pose, Form::Box(*half)));
            });
            if best.is_none() {
                return [None, None];
            }
            // The other one may be hollow.
            if voxels(self) {
                let [_, second] = self.only(&best).nearest_parts(other, need);
                return [best, second];
            }
            let [first, _] = self.nearest_parts(&other.only(&best), need);
            return [first, best];
        }
        let mut nearest = [None, None];
        match (&self.solid, &other.solid) {
            (None, None) => {}
            (Some(a), Some(b)) => {
                a.distance(b, need, |both| nearest = both);
            }
            (Some(a), None) => {
                a.capsule_distance(&other.capsule, need, |one| nearest[0] = Some(one));
            }
            (None, Some(b)) => {
                b.capsule_distance(&self.capsule, need, |one| nearest[1] = Some(one));
            }
        }
        let part = |body: &Self, index: Option<usize>| {
            let mesh = body.solid.as_ref()?.concave()?;
            let form = Form::Triangle(mesh.triangles()[index?]);
            Some((Frame::new(&Isometry3::identity()), form))
        };
        [part(self, nearest[0]), part(other, nearest[1])]
    }

    /// Its point furthest in a direction, which has a length of 1, if it is
    /// convex.
    fn furthest(&self, way: &Vector3<f64>) -> Vector3<f64> {
        if let Some(solid) = &self.solid {
            return solid.furthest(way);
        }
        let Capsule { a, b, radius } = &self.capsule;
        let end = if way.dot(&(b - a)) > 0.0 { b } else { a };
        end.coords + way * *radius
    }

    /// The direction from the other one to this one where they are nearest.
    fn way_from(&self, other: &Self) -> Vector3<f64> {
        let core = |body: &Self, way: &Vector3<f64>| match body.solid {
            Some(_) => body.furthest(way),
            None => body.furthest(way) - way * body.capsule.radius,
        };
        let (_, way) = convex::nearest_points(
            |way| core(self, way),
            |way| core(other, way),
            self.capsule.centre() - other.capsule.centre(),
            Need::EXACT,
        );
        way.try_normalize(0.0).unwrap_or_default()
    }

    /// Only this part of it.
    fn only(&self, part: &Option<Part>) -> Self {
        let solid = match (&self.solid, part) {
            (Some(solid), Some((pose, form))) => Some(Solid {
                pose: solid.pose.then(pose),
                form: form.clone(),
            }),
            (solid, _) => solid.clone(),
        };
        Self {
            capsule: self.capsule,
            solid,
        }
    }
}

/// Pair of things in contact (or closer than the padding).
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    pub first: String,
    pub second: String,
    pub distance: f64,
}

/// See [`PlanningScene::sampled_pairs`].
pub(crate) struct SampledPair {
    pub links: (usize, usize),
    /// In how many of the random states they touch.
    pub hits: usize,
    /// Whether they come close in any of them.
    pub close: bool,
    pub at_zero: bool,
}

/// Why the allowed collision matrix disables a pair, as in the MoveIt Setup
/// Assistant's SRDF `disable_collisions` reasons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DisableReason {
    Adjacent,
    Default,
    Never,
    User,
}

/// Robot model, world objects and allowed collision matrix.
#[derive(Debug, Clone)]
pub struct PlanningScene {
    chain: KinematicChain,
    bodies: Vec<Body>,
    objects: Vec<WorldObject>,
    held: Vec<Held>,
    allowed_links: HashSet<(usize, usize)>,
    allowed_reasons: Vec<((usize, usize), DisableReason)>,
    allowed_objects: HashSet<(usize, String)>,
    /// Pairs of objects, either of which may be held.
    allowed_between: HashSet<(String, String)>,
    padding: f64,
    /// Body index pairs to check, derived from the fields above.
    link_pairs: Vec<(usize, usize)>,
    /// (body, object) index pairs to check, derived likewise.
    object_pairs: Vec<(usize, usize)>,
    /// The objects as they are placed, derived likewise, and the way from the
    /// planning frame to that of each.
    placed_objects: Vec<Placed>,
    to_objects: Vec<Frame>,
    /// Per body, the bound on its motion per unit of each joint.
    levers: Vec<Vec<f64>>,
    /// The same for the outer body of each link pair, seen from the inner
    /// one: only the joints between them count.
    pair_levers: Vec<Vec<f64>>,
}

/// See [`PlanningScene::parts`].
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Parts {
    pub(crate) chain: KinematicChain,
    pub(crate) objects: Vec<WorldObject>,
    pub(crate) held: Vec<Held>,
    pub(crate) allowed_links: Vec<((usize, usize), DisableReason)>,
    pub(crate) allowed_objects: Vec<(usize, String)>,
    pub(crate) allowed_between: Vec<(String, String)>,
    pub(crate) padding: f64,
}

/// Memory for checking one state after the other.
#[derive(Default)]
struct Workspace {
    frames: Vec<Frame>,
    bodies: Vec<Placed>,
}

impl Body {
    /// Largest distance between where a point of it is here and in `other`,
    /// the same body elsewhere on its link; at least that.
    fn moved_from(&self, other: &Self) -> f64 {
        let (Some(here), Some(there)) = (&self.solid, &other.solid) else {
            let (a, b) = (&self.local, &other.local);
            return (a.a - b.a).norm().max((a.b - b.b).norm());
        };
        let moved = |p: Vector3<f64>| here.pose.transform(&p) - there.pose.transform(&p);
        let origin = moved(Vector3::zeros());
        let turned = (0..3).map(|k| (moved(Vector3::ith(k, 1.0)) - origin).norm_squared());
        let reach = here.extent() + here.pose.transform(&Vector3::zeros()).norm();
        origin.norm() + turned.sum::<f64>().sqrt() * reach
    }
}

/// The bodies of the links and of what they carry.
/// The shape itself, if it is not a capsule.
fn form_of(geometry: &Geometry) -> Option<Form> {
    match geometry {
        Geometry::Mesh { mesh, .. } => mesh.clone().map(Form::Mesh),
        Geometry::Box { size } => Some(Form::Box(size / 2.0)),
        Geometry::Cylinder { radius, length } => Some(Form::Cylinder {
            half_length: length / 2.0,
            radius: *radius,
        }),
        _ => None,
    }
}

/// Looks at parts of these states at the same time.
fn in_threads<T: Send>(states: &[Vec<f64>], look: impl Fn(&[Vec<f64>]) -> T + Sync) -> Vec<T> {
    // Not all systems have threads, and too few states are not worth them.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let share = states.len().div_ceil(threads).max(100);
    if share >= states.len() {
        return vec![look(states)];
    }
    let look = &look;
    std::thread::scope(|scope| {
        let parts = states.chunks(share);
        let parts: Vec<_> = parts
            .map(|part| (part, scope.spawn(move || look(part))))
            .collect();
        let each = parts.into_iter();
        each.map(|(part, thread)| thread.join().unwrap_or_else(|_| look(part)))
            .collect()
    })
}

fn link_bodies(chain: &KinematicChain) -> Vec<Body> {
    let mut bodies = Vec::new();
    for link in 0..chain.link_names().len() {
        let owners = chain.shape_owners(link).iter();
        for (geometry, owner) in chain.link_geometry(link).iter().zip(owners) {
            if let Some(local) = bounding_capsule(&geometry.geometry, &geometry.origin) {
                let turned = |p: Point3<f64>| chain.in_frame(link, &p.coords).into();
                let local = Capsule {
                    a: turned(local.a),
                    b: turned(local.b),
                    ..local
                };
                bodies.push(Body {
                    link,
                    local,
                    solid: form_of(&geometry.geometry).map(|form| Solid {
                        pose: chain.pose_in_frame(link, &geometry.origin),
                        form,
                    }),
                    held: None,
                    owner: owner.clone(),
                });
            }
        }
    }
    bodies
}

impl PlanningScene {
    /// Scene with no world objects. Collisions between adjacent links (and
    /// between bodies of the same link) are allowed from the start. Meshes
    /// that were not read have no shape here, see
    /// [`RobotModel::unread_meshes`](crate::RobotModel::unread_meshes).
    pub fn new(chain: KinematicChain) -> Self {
        let bodies = link_bodies(&chain);
        let mut scene = Self {
            chain,
            bodies,
            objects: Vec::new(),
            held: Vec::new(),
            allowed_links: HashSet::new(),
            allowed_reasons: Vec::new(),
            allowed_objects: HashSet::new(),
            allowed_between: HashSet::new(),
            padding: 0.0,
            link_pairs: Vec::new(),
            object_pairs: Vec::new(),
            placed_objects: Vec::new(),
            to_objects: Vec::new(),
            levers: Vec::new(),
            pair_levers: Vec::new(),
        };
        scene.levers = scene.bodies.iter().map(|b| scene.levers_of(b)).collect();
        for link in 1..scene.chain.link_names().len() {
            scene.allow_pair(link - 1, link, DisableReason::Adjacent);
        }
        scene.update_pairs();
        scene
    }

    fn levers_of(&self, body: &Body) -> Vec<f64> {
        let Capsule { a, b, radius } = &body.local;
        let extent = match &body.solid {
            Some(solid) => solid.extent(),
            None => a.coords.norm().max(b.coords.norm()) + radius,
        };
        self.chain.motion_levers(body.link, extent)
    }

    fn allow_pair(&mut self, a: usize, b: usize, reason: DisableReason) {
        let key = (a.min(b), a.max(b));
        if self.allowed_links.insert(key) {
            self.allowed_reasons.push((key, reason));
        }
    }

    pub fn chain(&self) -> &KinematicChain {
        &self.chain
    }

    /// See [`KinematicChain::set_jerk_limits`].
    pub fn set_jerk_limits(&mut self, limits: &[f64]) -> RoboticsResult<()> {
        self.chain.set_jerk_limits(limits)
    }

    /// See [`KinematicChain::set_acceleration_limits`].
    pub fn set_acceleration_limits(&mut self, limits: &[f64]) -> RoboticsResult<()> {
        self.chain.set_acceleration_limits(limits)
    }

    /// See [`KinematicChain::set_load`].
    pub fn set_load(&mut self, load: Option<Load>) -> RoboticsResult<()> {
        self.chain.set_load(load)
    }

    pub fn objects(&self) -> &[WorldObject] {
        &self.objects
    }

    /// Treat bodies closer than `padding` \[m\] as colliding.
    pub fn set_padding(&mut self, padding: f64) {
        self.padding = padding.max(0.0);
    }

    pub fn padding(&self) -> f64 {
        self.padding
    }

    /// Sorts the points of a scan into those that are news and those that are
    /// known: no further than `margin` \[m\] from the robot at `q`, from what it
    /// holds or from a world object other than voxels. The margin covers errors
    /// of the sensor and of the robot model, and the diagonal of a voxel if
    /// points are to become voxels that keep clear of the robot. Points that
    /// are not finite are left out.
    pub fn sort_points(
        &self,
        q: &[f64],
        points: &[Point3<f64>],
        margin: f64,
    ) -> (Vec<Point3<f64>>, Vec<Point3<f64>>) {
        let bodies = self.world_bodies(q);
        let shapes = self.objects.iter().zip(&self.placed_objects);
        let objects = shapes.filter(|(o, _)| !matches!(o.shape, Shape::Voxels(_)));
        let known: Vec<&Placed> = bodies
            .iter()
            .chain(objects.map(|(_, there)| there))
            .collect();
        let need = Need {
            padding: margin,
            least: margin + MOTION_MARGIN,
            enough: margin + MOTION_MARGIN,
        };
        let is_news = |p: &Point3<f64>| {
            let point = Placed {
                capsule: Capsule {
                    a: *p,
                    b: *p,
                    radius: 0.0,
                },
                solid: None,
            };
            known.iter().all(|body| {
                body.capsule.sphere_gap(p, 0.0) > margin || body.distance(&point, need) > margin
            })
        };
        let finite = points.iter().filter(|p| p.iter().all(|v| v.is_finite()));
        finite.copied().partition(is_news)
    }

    /// Names of the other world objects closer than `within` to this one.
    pub(crate) fn objects_near(&self, object: &WorldObject, within: f64) -> Vec<String> {
        let placed = Placed::object(object);
        let others = self.objects.iter().zip(&self.placed_objects);
        others
            .filter(|(o, there)| {
                o.name != object.name && placed.distance(there, Need::EXACT) < within
            })
            .map(|(o, _)| o.name.clone())
            .collect()
    }

    /// Add or replace a world object by name. If the robot holds one of that
    /// name, it no longer does.
    pub fn add_object(&mut self, object: WorldObject) {
        self.let_go(&object.name);
        self.remove_object(&object.name);
        self.objects.push(object);
        self.update_pairs();
    }

    pub fn remove_object(&mut self, name: &str) -> Option<WorldObject> {
        let index = self.objects.iter().position(|o| o.name == name)?;
        let removed = self.objects.remove(index);
        self.update_pairs();
        Some(removed)
    }

    /// Move joints that are not on the chain, such as those of fingers. Objects
    /// that are held stay where they are in the hand.
    pub fn move_others(
        &mut self,
        model: &RobotModel,
        joints: &[(&str, f64)],
    ) -> RoboticsResult<()> {
        self.chain.move_others(model, joints)?;
        let mut bodies = link_bodies(&self.chain);
        bodies.extend(self.bodies.drain(..).filter(|b| b.held.is_some()));
        self.bodies = bodies;
        self.levers = self.bodies.iter().map(|b| self.levers_of(b)).collect();
        self.update_pairs();
        Ok(())
    }

    /// How far the bodies of the arm are from where they are in `other`, the
    /// same scene with other joints moved: the largest distance.
    pub(crate) fn moved_from(&self, other: &Self) -> f64 {
        let each = self.bodies.iter().zip(&other.bodies);
        each.map(|(a, b)| a.moved_from(b)).fold(0.0, f64::max)
    }

    /// The links whose bodies are elsewhere than in `other`, likewise, with
    /// their distances from an object at `q`, up to `enough`.
    pub(crate) fn moved_links_near(
        &self,
        other: &Self,
        object: &str,
        q: &[f64],
        enough: f64,
    ) -> Vec<(&str, f64)> {
        let Some(k) = self.objects.iter().position(|o| o.name == object) else {
            return Vec::new();
        };
        let need = Need {
            enough,
            ..Need::EXACT
        };
        let mut near: Vec<(&str, f64)> = Vec::new();
        let placed = self.world_bodies(q);
        for ((body, before), at) in self.bodies.iter().zip(&other.bodies).zip(&placed) {
            if body.moved_from(before) < 1e-9 {
                continue;
            }
            let distance = at.distance(&self.placed_objects[k], need);
            match near.iter_mut().find(|(name, _)| *name == body.owner) {
                Some(link) => link.1 = link.1.min(distance),
                None => near.push((&body.owner, distance)),
            }
        }
        near
    }

    /// Whether every pair at `q` is further apart than the padding and `margin`.
    pub(crate) fn has_clearance(&self, q: &[f64], margin: f64) -> bool {
        self.is_clear(q, margin, &mut Workspace::default())
    }

    /// Attach a world object to a link, where it is at `q`: from then on it
    /// moves with the link. Links that may touch it, such as the fingers, are
    /// those for which [`Self::allow_object_collision`] was called.
    pub fn attach_object(&mut self, name: &str, link: &str, q: &[f64]) -> RoboticsResult<()> {
        let link = self.link_index(link)?;
        if q.len() != self.chain.dof() {
            return Err(RoboticsError::InvalidParameter(format!(
                "state has {} values for a {}-DOF chain",
                q.len(),
                self.chain.dof()
            )));
        }
        let object = self.remove_object(name).ok_or_else(|| {
            RoboticsError::InvalidParameter(format!("no object '{name}' in the scene"))
        })?;
        let grip = self.chain.link_poses(q)[link].inverse() * object.pose;
        self.hold(Held {
            name: object.name,
            shape: object.shape,
            link,
            grip,
        });
        self.update_pairs();
        Ok(())
    }

    fn hold(&mut self, held: Held) {
        let link = held.link;
        let mut local = enclose(&held.shape, &held.grip);
        for end in [&mut local.a, &mut local.b] {
            *end = self.chain.in_frame(link, &end.coords).into();
        }
        let body = Body {
            link,
            local,
            solid: solid_of(&held.shape, self.chain.pose_in_frame(link, &held.grip)),
            held: Some(self.held.len()),
            owner: held.name.clone(),
        };
        self.levers.push(self.levers_of(&body));
        self.bodies.push(body);
        self.held.push(held);
    }

    /// The objects that the robot holds, where they are at `q`.
    pub fn held_objects(&self, q: &[f64]) -> Vec<WorldObject> {
        let links = self.chain.link_poses(q);
        let each = self.held.iter();
        each.map(|h| WorldObject::new(h.name.clone(), h.shape.clone(), links[h.link] * h.grip))
            .collect()
    }

    /// All that the rest follows from.
    pub(crate) fn parts(&self) -> Parts {
        fn sorted<T: Ord + Clone>(set: &HashSet<T>) -> Vec<T> {
            let mut all: Vec<T> = set.iter().cloned().collect();
            all.sort_unstable();
            all
        }
        Parts {
            chain: self.chain.clone(),
            objects: self.objects.clone(),
            held: self.held.clone(),
            allowed_links: self.allowed_reasons.clone(),
            allowed_objects: sorted(&self.allowed_objects),
            allowed_between: sorted(&self.allowed_between),
            padding: self.padding,
        }
    }

    pub(crate) fn from_parts(parts: Parts) -> Self {
        let mut scene = Self::new(parts.chain);
        scene.objects = parts.objects;
        parts.held.into_iter().for_each(|held| scene.hold(held));
        for ((a, b), reason) in parts.allowed_links {
            scene.allow_pair(a, b, reason);
        }
        scene.allowed_objects = parts.allowed_objects.into_iter().collect();
        scene.allowed_between = parts.allowed_between.into_iter().collect();
        scene.padding = parts.padding;
        scene.update_pairs();
        scene
    }

    /// Joints that follow others, by their segments, as a record has them apart
    /// from the rest. Whether there are such segments.
    pub(crate) fn set_follows(&mut self, follows: Vec<(usize, Follows)>) -> bool {
        for (k, follows) in follows {
            match self.chain.segments.get_mut(k) {
                Some(segment) if segment.joint.is_some() => segment.follows = Some(follows),
                _ => return false,
            }
        }
        self.levers = self.bodies.iter().map(|b| self.levers_of(b)).collect();
        self.update_pairs();
        true
    }

    /// Leave a held object in the world, where it is at `q`.
    pub fn detach_object(&mut self, name: &str, q: &[f64]) -> RoboticsResult<()> {
        if q.len() != self.chain.dof() {
            return Err(RoboticsError::InvalidParameter(format!(
                "state has {} values for a {}-DOF chain",
                q.len(),
                self.chain.dof()
            )));
        }
        let held = self.let_go(name).ok_or_else(|| {
            RoboticsError::InvalidParameter(format!("the robot does not hold '{name}'"))
        })?;
        let pose = self.chain.link_poses(q)[held.link] * held.grip;
        self.add_object(WorldObject::new(held.name, held.shape, pose));
        Ok(())
    }

    fn let_go(&mut self, name: &str) -> Option<Held> {
        let index = self.held.iter().position(|h| h.name == name)?;
        let body = self.bodies.iter().position(|b| b.held == Some(index))?;
        self.bodies.remove(body);
        self.levers.remove(body);
        for body in &mut self.bodies {
            body.held = body.held.map(|h| if h > index { h - 1 } else { h });
        }
        let held = self.held.remove(index);
        self.update_pairs();
        Some(held)
    }

    /// Names of the objects that the robot holds, and of the links they are
    /// attached to.
    pub fn attached_objects(&self) -> impl Iterator<Item = (&str, &str)> {
        let names = self.chain.link_names();
        let each = self.held.iter();
        each.map(move |h| (&h.name[..], &names[h.link][..]))
    }

    /// Allow two objects to touch, of which the robot holds one or both, e.g.
    /// a part and the table it stands on. Two that it does not hold are never
    /// checked against each other.
    pub fn allow_objects_touching(&mut self, a: &str, b: &str) {
        self.allowed_between.insert((a.to_string(), b.to_string()));
        self.update_pairs();
    }

    fn may_touch(&self, a: &str, b: &str) -> bool {
        let pair = |a: &str, b: &str| (a.to_string(), b.to_string());
        self.allowed_between.contains(&pair(a, b)) || self.allowed_between.contains(&pair(b, a))
    }

    /// Name of the link or the held object that a body stands for.
    fn body_name(&self, body: usize) -> &str {
        let body = &self.bodies[body];
        match body.held {
            Some(held) => &self.held[held].name,
            None => &self.chain.link_names()[body.link],
        }
    }

    fn link_index(&self, name: &str) -> RoboticsResult<usize> {
        self.chain
            .link_index(name)
            .ok_or_else(|| RoboticsError::InvalidParameter(format!("unknown link '{name}'")))
    }

    /// Allow collisions between two links.
    pub fn allow_link_collision(&mut self, a: &str, b: &str) -> RoboticsResult<()> {
        let (a, b) = (self.link_index(a)?, self.link_index(b)?);
        self.allow_pair(a, b, DisableReason::User);
        self.update_pairs();
        Ok(())
    }

    /// Allow collisions between a link and a world object (e.g. the gripper
    /// and the object it grasps).
    pub fn allow_object_collision(&mut self, link: &str, object: &str) -> RoboticsResult<()> {
        let link = self.link_index(link)?;
        self.allowed_objects.insert((link, object.to_string()));
        self.update_pairs();
        Ok(())
    }

    /// Allow the collisions that an SRDF disables, as the MoveIt Setup
    /// Assistant writes them. For links that carry others (the fingers of a
    /// hand, say) all their pairs have to be disabled. Returns the number of
    /// pairs that were not allowed before.
    pub fn allow_from_srdf(&mut self, srdf: &str) -> RoboticsResult<usize> {
        let doc = roxmltree::Document::parse(srdf)
            .map_err(|e| RoboticsError::InvalidParameter(format!("invalid SRDF XML: {e}")))?;
        let mut pairs = Vec::new();
        for node in doc.descendants() {
            if node.has_tag_name("disable_collisions") {
                if let (Some(a), Some(b)) = (node.attribute("link1"), node.attribute("link2")) {
                    pairs.push((a, b, ""));
                }
            }
        }
        let before = self.allowed_links.len();
        for (a, b, _) in self.pairs_with_all(&pairs) {
            self.allow_pair(a, b, DisableReason::User);
        }
        self.update_pairs();
        Ok(self.allowed_links.len() - before)
    }

    /// The links of the chain of which all that they carry is in these pairs,
    /// with the reasons that are given there.
    pub(crate) fn pairs_with_all<'a>(
        &self,
        named: &[(&'a str, &'a str, &'a str)],
    ) -> Vec<(usize, usize, BTreeSet<&'a str>)> {
        let mut pairs: HashMap<(&str, &str), &'a str> = HashMap::new();
        for &(a, b, reason) in named {
            pairs.extend([((a, b), reason), ((b, a), reason)]);
        }
        let links = self.chain.link_names().len();
        let shaped: Vec<_> = (0..links)
            .map(|k| self.chain.shaped_links(k).to_vec())
            .collect();
        let mut found = Vec::new();
        for a in 0..links {
            for b in a + 1..links {
                let each = shaped[a]
                    .iter()
                    .flat_map(|x| shaped[b].iter().map(move |y| (&**x, &**y)));
                let reasons = each.map(|pair| pairs.get(&pair).copied());
                match reasons.collect::<Option<BTreeSet<_>>>() {
                    Some(reasons) if !reasons.is_empty() => found.push((a, b, reasons)),
                    _ => {}
                }
            }
        }
        found
    }

    /// Link pairs whose collisions are ignored, with the reason.
    pub fn disabled_pairs(&self) -> Vec<(String, String, DisableReason)> {
        let names = self.chain.link_names();
        self.allowed_reasons
            .iter()
            .map(|&((a, b), reason)| (names[a].clone(), names[b].clone(), reason))
            .collect()
    }

    /// Recompute which pairs are checked; call after any change to the
    /// objects or the allowed collisions.
    fn update_pairs(&mut self) {
        let inverse = |o: &WorldObject| Frame::new(&o.pose.inverse());
        self.to_objects = self.objects.iter().map(inverse).collect();
        self.placed_objects = self.objects.iter().map(Placed::object).collect();
        let held = |body: &Body| body.held.map(|h| &self.held[h].name[..]);
        let touches = |link: usize, object: &str| {
            let key = (link, object.to_string());
            self.allowed_objects.contains(&key)
        };
        let mut link_pairs = Vec::new();
        let mut object_pairs = Vec::new();
        for (i, first) in self.bodies.iter().enumerate() {
            for (j, second) in self.bodies.iter().enumerate().skip(i + 1) {
                let key = (first.link.min(second.link), first.link.max(second.link));
                let allowed = first.link == second.link
                    || match (held(first), held(second)) {
                        (None, None) => self.allowed_links.contains(&key),
                        (Some(a), Some(b)) => self.may_touch(a, b),
                        (Some(object), None) => touches(second.link, object),
                        (None, Some(object)) => touches(first.link, object),
                    };
                if !allowed {
                    link_pairs.push((i, j));
                }
            }
            for (k, object) in self.objects.iter().enumerate() {
                let allowed = match held(first) {
                    Some(name) => self.may_touch(name, &object.name),
                    None => touches(first.link, &object.name),
                };
                if !allowed {
                    object_pairs.push((i, k));
                }
            }
        }
        let between = |&(i, j): &(usize, usize)| {
            let (i, j) = match self.bodies[i].link < self.bodies[j].link {
                true => (i, j),
                false => (j, i),
            };
            let before = self.chain.motion_levers(self.bodies[i].link, 1.0);
            let levers = self.levers[j].iter().zip(before);
            levers
                .map(|(&lever, before)| if before > 0.0 { 0.0 } else { lever })
                .collect()
        };
        self.pair_levers = link_pairs.iter().map(between).collect();
        self.link_pairs = link_pairs;
        self.object_pairs = object_pairs;
    }

    fn place_bodies(&self, q: &[f64], space: &mut Workspace) {
        self.chain.frames(q, &mut space.frames);
        space.bodies.clear();
        for body in &self.bodies {
            space.bodies.push(body.placed(&space.frames[body.link]));
        }
    }

    fn world_bodies(&self, q: &[f64]) -> Vec<Placed> {
        let mut space = Workspace::default();
        self.place_bodies(q, &mut space);
        space.bodies
    }

    /// Names of the two of a pair.
    fn pair_names(&self, pair: usize) -> (&str, &str) {
        if let Some(&(i, j)) = self.link_pairs.get(pair) {
            return (self.body_name(i), self.body_name(j));
        }
        let (i, k) = self.object_pairs[pair - self.link_pairs.len()];
        (self.body_name(i), &self.objects[k].name)
    }

    /// Whether `q` is within joint limits and free of collisions.
    pub fn is_state_valid(&self, q: &[f64]) -> bool {
        self.chain.within_limits(q) && self.is_clear(q, 0.0, &mut Workspace::default())
    }

    /// All pairs closer than the padding at `q`.
    pub fn contacts(&self, q: &[f64]) -> Vec<Contact> {
        let mut contacts = Vec::new();
        let bodies = self.world_bodies(q);
        // The distance matters only where it is within the padding.
        let need = Need {
            enough: self.padding + MOTION_MARGIN,
            ..Need::EXACT
        };
        for pair in 0..self.pairs() {
            if self.pair_gap(&bodies, pair) > self.padding {
                continue;
            }
            let distance = self.pair_distance(&bodies, pair, need);
            if distance <= self.padding {
                let (first, second) = self.pair_names(pair);
                contacts.push(Contact {
                    first: first.to_string(),
                    second: second.to_string(),
                    distance,
                });
            }
        }
        contacts
    }

    /// The pairs that are too close at `q` for motions to be valid, by their
    /// number, and their distances.
    pub(crate) fn too_close(&self, q: &[f64], margin: f64) -> Vec<(usize, f64)> {
        let mut close = Vec::new();
        let least = self.padding + margin + MOTION_MARGIN;
        let bodies = self.world_bodies(q);
        for pair in 0..self.pairs() {
            if self.pair_gap(&bodies, pair) <= least {
                let need = Need {
                    enough: least + MOTION_MARGIN,
                    ..Need::EXACT
                };
                let distance = self.pair_distance(&bodies, pair, need);
                if distance <= least {
                    close.push((pair, distance));
                }
            }
        }
        close
    }

    /// The pairs that are closer than `least` at `q`, `None` if that is not
    /// known at the time `until`.
    pub(crate) fn closer(
        &self,
        q: &[f64],
        least: f64,
        until: Option<Instant>,
    ) -> Option<Vec<usize>> {
        let bodies = self.world_bodies(q);
        let need = Need {
            padding: least,
            least,
            enough: least + MOTION_MARGIN,
        };
        let mut close = Vec::new();
        for pair in 0..self.pairs() {
            if self.pair_gap(&bodies, pair) >= least {
                continue;
            }
            if until.is_some_and(|until| Instant::now() > until) {
                return None;
            }
            if self.pair_distance(&bodies, pair, need) < least {
                close.push(pair);
            }
        }
        Some(close)
    }

    /// How far apart each of these pairs is at `q`, and by how much that changes
    /// per motion of each joint, where they are nearest. The distance is rough
    /// where it is not close to the padding and `margin`: up to a few times what
    /// it is beyond that. `None` if that is not known at the time `until`.
    pub(crate) fn slopes(
        &self,
        q: &[f64],
        pairs: &[usize],
        margin: f64,
        until: Option<Instant>,
    ) -> Option<Vec<(f64, Vec<f64>)>> {
        /// Small enough to be a slope, large enough to be measured \[rad or m\].
        const TURN: f64 = 3e-4;
        let mut space = Workspace::default();
        self.place_bodies(q, &mut space);
        // Exact close to where the arm has to stop, and roughly further away.
        let need = Need {
            padding: self.padding + margin,
            least: f64::INFINITY,
            enough: f64::INFINITY,
        };
        let mut parts = Vec::with_capacity(pairs.len());
        for &pair in pairs {
            if until.is_some_and(|until| Instant::now() > until) {
                return None;
            }
            let (first, second) = self.pair(&space.bodies, pair);
            parts.push(first.nearest_parts(second, need));
        }
        // The way from one to the other where they are nearest. For small
        // turns, how far apart they are is how far apart they are along that.
        let ways: Vec<Vector3<f64>> = (0..pairs.len())
            .map(|k| {
                let (first, second) = self.pair(&space.bodies, pairs[k]);
                let [a, b] = &parts[k];
                first.only(a).way_from(&second.only(b))
            })
            .collect();
        let distance = |space: &Workspace, k: usize| {
            let (first, second) = self.pair(&space.bodies, pairs[k]);
            let [a, b] = &parts[k];
            let furthest = |body: Placed, way: Vector3<f64>| body.furthest(&way).dot(&way);
            -furthest(first.only(a), -ways[k]) - furthest(second.only(b), ways[k])
        };
        let mut slopes: Vec<_> = (0..pairs.len())
            .map(|k| (distance(&space, k).max(0.0), vec![0.0; q.len()]))
            .collect();
        for joint in 0..q.len() {
            let mut there = q.to_vec();
            there[joint] += TURN;
            self.place_bodies(&there, &mut space);
            for (k, (from, slope)) in slopes.iter_mut().enumerate() {
                let only = (0..q.len()).map(|j| if j == joint { TURN } else { 0.0 });
                let travel = self.pair_travel(pairs[k], only);
                if travel > 0.0 {
                    let change = distance(&space, k) - *from;
                    slope[joint] = change.clamp(-travel, travel) / TURN;
                }
            }
        }
        Some(slopes)
    }

    /// Smallest distance between any checked pair at `q` (clearance).
    pub fn min_distance(&self, q: &[f64]) -> f64 {
        let mut best = f64::INFINITY;
        let bodies = self.world_bodies(q);
        for pair in 0..self.pairs() {
            if self.pair_gap(&bodies, pair) < best {
                let need = Need {
                    enough: best,
                    ..Need::EXACT
                };
                best = best.min(self.pair_distance(&bodies, pair, need));
            }
        }
        best
    }

    /// Cheap lower bound on the distance between a body and an object.
    fn object_gap(&self, c: &Capsule, object: usize) -> f64 {
        match &self.objects[object].shape {
            Shape::Box { half_extents } => {
                let p = self.to_objects[object].transform(&c.centre().coords);
                let outside = (p.abs() - half_extents).sup(&Vector3::zeros());
                outside.norm() - c.outer_radius()
            }
            Shape::Voxels(voxels) => {
                let Some((middle, half)) = voxels.bounds() else {
                    return f64::INFINITY;
                };
                let p = self.to_objects[object].transform(&c.centre().coords) - middle;
                let outside = (p.abs() - half).sup(&Vector3::zeros());
                outside.norm() - c.outer_radius()
            }
            _ => {
                let object = &self.placed_objects[object].capsule;
                c.sphere_gap(&object.centre(), object.outer_radius())
            }
        }
    }

    /// Number of pairs that are checked: first those of links, then those of
    /// a link and an object.
    fn pairs(&self) -> usize {
        self.link_pairs.len() + self.object_pairs.len()
    }

    /// Cheap lower bound on the distance between the two of a pair.
    fn pair_gap(&self, bodies: &[Placed], pair: usize) -> f64 {
        if let Some(&(i, j)) = self.link_pairs.get(pair) {
            let other = &bodies[j].capsule;
            let first = &bodies[i].capsule;
            return first.sphere_gap(&other.centre(), other.outer_radius());
        }
        let (i, k) = self.object_pairs[pair - self.link_pairs.len()];
        self.object_gap(&bodies[i].capsule, k)
    }

    /// The two of a pair.
    fn pair<'a>(&'a self, bodies: &'a [Placed], pair: usize) -> (&'a Placed, &'a Placed) {
        if let Some(&(i, j)) = self.link_pairs.get(pair) {
            return (&bodies[i], &bodies[j]);
        }
        let (i, k) = self.object_pairs[pair - self.link_pairs.len()];
        (&bodies[i], &self.placed_objects[k])
    }

    fn pair_distance(&self, bodies: &[Placed], pair: usize, need: Need) -> f64 {
        let (first, second) = self.pair(bodies, pair);
        first.distance(second, need)
    }

    /// Upper bound on how far the two of a pair move relative to each other
    /// while the joints turn by this much.
    fn pair_travel(&self, pair: usize, turned: impl Iterator<Item = f64>) -> f64 {
        let levers = match self.pair_levers.get(pair) {
            Some(levers) => levers,
            None => &self.levers[self.object_pairs[pair - self.link_pairs.len()].0],
        };
        levers
            .iter()
            .zip(turned)
            .map(|(lever, by)| lever * by)
            .sum()
    }

    /// Whether every pair at `q` is further apart than the padding and
    /// `margin`.
    fn is_clear(&self, q: &[f64], margin: f64, space: &mut Workspace) -> bool {
        self.place_bodies(q, space);
        let far = self.padding + margin;
        let need = Need {
            padding: far,
            least: f64::INFINITY,
            enough: far + MOTION_MARGIN,
        };
        (0..self.pairs()).all(|pair| {
            self.pair_gap(&space.bodies, pair) > far
                || self.pair_distance(&space.bodies, pair, need) > far
        })
    }

    /// Whether the whole straight joint-space motion from `a` to `b` is
    /// valid. The check is continuous, not sampled: the motion is halved
    /// until no body can cover its clearance in the middle of a part before
    /// the ends of it, so thin obstacles cannot be stepped over. Motions that come within
    /// 0.1 mm of the padding are rejected.
    pub fn is_motion_valid(&self, a: &[f64], b: &[f64]) -> bool {
        self.is_motion_clear(a, b, MOTION_MARGIN)
    }

    /// The same with another margin at the states that are checked. The larger
    /// it is, the fewer they can be.
    pub(crate) fn is_motion_clear(&self, a: &[f64], b: &[f64], margin: f64) -> bool {
        self.is_way_clear(&[a, b], margin, None)
    }

    /// Whether all the straight motions from each state of `path` to the next
    /// are valid, as [`Self::is_motion_valid`] checks each of them. Clearance
    /// measured on one motion also counts for those around it, so this is much
    /// faster where the states are close together, as on a trajectory.
    pub fn is_path_valid(&self, path: &[Vec<f64>]) -> bool {
        self.is_way_clear(path, MOTION_MARGIN, None)
    }

    /// What is not known to be clear at the time `until` does not count as clear.
    pub(crate) fn is_way_clear<Q: AsRef<[f64]>>(
        &self,
        path: &[Q],
        margin: f64,
        until: Option<Instant>,
    ) -> bool {
        // The limits are a box, so checking the ends of motions covers them.
        if !path.iter().all(|q| self.chain.within_limits(q.as_ref())) {
            return false;
        }
        let Some(last) = path.last() else {
            return true;
        };
        let space = &mut Workspace::default();
        // The far end first: it is the likeliest to be invalid.
        if !self.is_clear(last.as_ref(), margin, space) {
            return false;
        }
        if path.len() < 2 {
            return true;
        }
        // How far each joint has turned at each state, to and fro.
        let dof = self.chain.dof();
        let mut turned = vec![0.0; dof];
        for (k, step) in path.windows(2).enumerate() {
            for (i, (x, y)) in step[0].as_ref().iter().zip(step[1].as_ref()).enumerate() {
                turned.push(turned[k * dof + i] + (y - x).abs());
            }
        }
        // Places are counted in states, with fractions between them.
        let place = |at: f64| {
            let k = (at as usize).min(path.len() - 2);
            (k, at - k as f64)
        };
        let turned_at = |at: f64, joint: usize| {
            let (k, t) = place(at);
            let (x, y) = (turned[k * dof + joint], turned[(k + 1) * dof + joint]);
            x + t * (y - x)
        };

        // Parts of the way, each with the pairs that may still meet there.
        let mut parts = vec![(0.0, (path.len() - 1) as f64, 0..self.pairs())];
        let mut open: Vec<usize> = (0..self.pairs()).collect();
        let mut q = vec![0.0; dof];
        let mut to_ends = vec![0.0; dof];
        while !parts.is_empty() {
            let mut halves = Vec::with_capacity(2 * parts.len());
            let mut still_open = Vec::new();
            for (low, high, pairs) in parts {
                let middle = (low + high) / 2.0;
                let (k, t) = place(middle);
                let (from, to) = (path[k].as_ref(), path[k + 1].as_ref());
                for joint in 0..dof {
                    q[joint] = from[joint] + t * (to[joint] - from[joint]);
                    let here = turned_at(middle, joint);
                    let before = here - turned_at(low, joint);
                    to_ends[joint] = before.max(turned_at(high, joint) - here);
                }
                self.place_bodies(&q, space);
                let first = still_open.len();
                for &pair in &open[pairs] {
                    let travel = self.pair_travel(pair, to_ends.iter().copied());
                    let gap = self.pair_gap(&space.bodies, pair) - self.padding;
                    if gap > margin && gap >= travel {
                        continue;
                    }
                    let need = Need {
                        padding: self.padding + margin,
                        least: self.padding + margin + MOTION_MARGIN / 10.0,
                        enough: self.padding + travel.max(margin + MOTION_MARGIN),
                    };
                    if until.is_some_and(|until| Instant::now() > until) {
                        return false;
                    }
                    let slack = self.pair_distance(&space.bodies, pair, need) - self.padding;
                    if slack <= margin {
                        return false;
                    }
                    if slack < travel {
                        still_open.push(pair);
                    }
                }
                let left = first..still_open.len();
                if !left.is_empty() {
                    halves.push((low, middle, left.clone()));
                    halves.push((middle, high, left));
                }
            }
            (parts, open) = (halves, still_open);
        }
        true
    }

    /// Fill the allowed collision matrix by sampling, as the MoveIt Setup
    /// Assistant does: pairs in collision at the zero configuration are
    /// disabled as `Default`, pairs in collision in at least
    /// `always_fraction` of `samples` random configurations are disabled as
    /// `Default` too, and pairs never closer than the padding in any sample
    /// are disabled as `Never`. Returns the number of pairs disabled.
    pub fn generate_collision_matrix(
        &mut self,
        samples: usize,
        always_fraction: f64,
        seed: u64,
    ) -> usize {
        let before = self.allowed_links.len();
        let pairs = self.sampled_pairs(samples, 0.0, seed);
        for pair in pairs.iter().filter(|p| p.at_zero) {
            self.allow_pair(pair.links.0, pair.links.1, DisableReason::Default);
        }
        for pair in &pairs {
            let (a, b) = pair.links;
            if samples > 0 && pair.hits as f64 >= always_fraction * samples as f64 {
                self.allow_pair(a, b, DisableReason::Default);
            } else if pair.hits == 0 {
                self.allow_pair(a, b, DisableReason::Never);
            }
        }
        self.update_pairs();
        self.allowed_links.len() - before
    }

    /// How often each two links with shapes that are checked touch, in this
    /// many random states and at zero, and whether they come as close as this.
    pub(crate) fn sampled_pairs(&self, samples: usize, close: f64, seed: u64) -> Vec<SampledPair> {
        // Pairs of bodies by their links, without what it holds just now, as
        // that says nothing about the links.
        let mut pairs: BTreeMap<(usize, usize), Vec<(usize, usize)>> = BTreeMap::new();
        for (i, first) in self.bodies.iter().enumerate() {
            for (j, second) in self.bodies.iter().enumerate().skip(i + 1) {
                let key = (first.link.min(second.link), first.link.max(second.link));
                let held = first.held.or(second.held).is_some();
                if key.0 != key.1 && !held && !self.allowed_links.contains(&key) {
                    pairs.entry(key).or_default().push((i, j));
                }
            }
        }
        // Beyond what it does not matter how far apart they are.
        let up_to = |far: f64| Need {
            padding: self.padding,
            least: far + MOTION_MARGIN,
            enough: far + MOTION_MARGIN,
        };
        let near = self.padding + close;
        // For each pair how often they touch, and whether they come close.
        let count = |states: &[Vec<f64>]| {
            let mut seen = vec![(0usize, false); pairs.len()];
            for q in states {
                let bodies = self.world_bodies(q);
                for ((hits, close), all) in seen.iter_mut().zip(pairs.values()) {
                    // Once is enough.
                    let need = up_to(if *close { self.padding } else { near });
                    let each = all
                        .iter()
                        .map(|&(i, j)| bodies[i].distance(&bodies[j], need));
                    let least = each.fold(f64::INFINITY, f64::min);
                    *hits += usize::from(least <= self.padding);
                    *close |= least <= near;
                }
            }
            seen
        };
        let mut zero = vec![0.0; self.chain.dof()];
        self.chain.clamp_to_limits(&mut zero);
        let at_zero = count(&[zero]);
        let mut rng = StdRng::seed_from_u64(seed);
        let mut any = |j: &crate::robot_model::ChainJoint| match j.lower < j.upper {
            true => rng.random_range(j.lower..=j.upper),
            false => j.lower,
        };
        let states: Vec<Vec<f64>> = (0..samples)
            .map(|_| self.chain.joints().iter().map(&mut any).collect())
            .collect();
        let mut seen = vec![(0usize, false); pairs.len()];
        for part in in_threads(&states, count) {
            for ((hits, close), more) in seen.iter_mut().zip(part) {
                *hits += more.0;
                *close |= more.1;
            }
        }
        let each = pairs.keys().zip(seen).zip(at_zero);
        each.map(|((&links, (hits, close)), at_zero)| SampledPair {
            links,
            hits,
            close,
            at_zero: at_zero.0 > 0,
        })
        .collect()
    }

    /// A state in which these links come this close, if one was found going
    /// from random ones to where they are ever closer. That finds the few states
    /// that [`Self::sampled_pairs`] does not come by.
    pub(crate) fn state_where_close(
        &self,
        links: (usize, usize),
        close: f64,
        seed: u64,
    ) -> Option<Vec<f64>> {
        const STARTS: usize = 20;
        const STEPS: usize = 100;
        let of = |link: usize| {
            let all = self.bodies.iter().enumerate();
            let own = all.filter(move |(_, body)| body.link == link && body.held.is_none());
            own.map(|(k, _)| k).collect::<Vec<usize>>()
        };
        let (first, second) = (of(links.0), of(links.1));
        // Only the joints between them matter.
        let segments = &self.chain.segments[links.0.min(links.1)..links.0.max(links.1)];
        let joints: BTreeSet<usize> = segments.iter().filter_map(|s| s.joint).collect();
        let distance = |q: &[f64], enough: f64| {
            let bodies = self.world_bodies(q);
            let need = Need {
                padding: close,
                least: enough,
                enough,
            };
            let pairs = first
                .iter()
                .flat_map(|&i| second.iter().map(move |&j| (i, j)));
            let each = pairs.map(|(i, j)| bodies[i].distance(&bodies[j], need));
            each.fold(f64::INFINITY, f64::min)
        };
        let mut rng = StdRng::seed_from_u64(seed);
        (0..STARTS).find_map(|_| {
            let mut q = self.chain.random_state(&mut rng);
            let mut least = distance(&q, f64::INFINITY);
            let mut step = 0.3;
            for _ in 0..STEPS {
                if least <= close {
                    return Some(q);
                }
                let mut next = q.clone();
                for &k in &joints {
                    let joint = &self.chain.joints[k];
                    let by = step * (joint.upper - joint.lower) * rng.random_range(-1.0..=1.0);
                    next[k] = (q[k] + by).clamp(joint.lower, joint.upper);
                }
                let there = distance(&next, least);
                if there < least {
                    (q, least) = (next, there);
                } else {
                    step *= 0.93;
                }
            }
            (least <= close).then_some(q)
        })
    }

    /// Ignore collisions between these links, by their places on the chain.
    pub(crate) fn allow_pairs(&mut self, pairs: &[(usize, usize, DisableReason)]) {
        for &(a, b, reason) in pairs {
            self.allow_pair(a, b, reason);
        }
        self.update_pairs();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::tests::angle;
    use crate::robot_model::tests::WITH_HAND;
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;

    fn scene() -> PlanningScene {
        let chain = RobotModel::from_urdf_str(ARM6_URDF)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        PlanningScene::new(chain)
    }

    #[test]
    fn segment_distances() {
        let o = Point3::origin();
        let d = segment_segment_distance(
            &Point3::new(-1.0, 0.0, 0.0),
            &Point3::new(1.0, 0.0, 0.0),
            &Point3::new(0.0, -1.0, 2.0),
            &Point3::new(0.0, 1.0, 2.0),
        );
        assert!((d - 2.0).abs() < 1e-12);
        let d = segment_segment_distance(
            &o,
            &o,
            &Point3::new(3.0, 4.0, 0.0),
            &Point3::new(3.0, 4.0, 0.0),
        );
        assert!((d - 5.0).abs() < 1e-12);
        let half = Vector3::new(1.0, 1.0, 1.0);
        let d = segment_box_distance(
            &Point3::new(-3.0, 2.0, 0.0),
            &Point3::new(3.0, 2.0, 0.0),
            &half,
        );
        assert!((d - 1.0).abs() < 1e-8);
        let d = segment_box_distance(
            &Point3::new(-3.0, 0.0, 0.0),
            &Point3::new(3.0, 0.0, 0.0),
            &half,
        );
        assert!(d.abs() < 1e-12);
    }

    #[test]
    fn bounding_capsules_contain_geometry() {
        let iso = Isometry3::identity();
        let c = bounding_capsule(
            &Geometry::Box {
                size: Vector3::new(0.4, 0.1, 0.2),
            },
            &iso,
        )
        .unwrap();
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    let corner = Point3::new(0.2 * sx, 0.05 * sy, 0.1 * sz);
                    let d = segment_segment_distance(&c.a, &c.b, &corner, &corner);
                    assert!(d <= c.radius + 1e-12);
                }
            }
        }
        let c = bounding_capsule(
            &Geometry::Cylinder {
                radius: 0.1,
                length: 0.1,
            },
            &iso,
        )
        .unwrap();
        let rim = Point3::new(0.1, 0.0, 0.05);
        assert!(segment_segment_distance(&c.a, &c.b, &rim, &rim) <= c.radius + 1e-12);
    }

    #[test]
    fn home_pose_is_valid_and_table_collides() {
        let mut scene = scene();
        let home = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
        assert!(scene.is_state_valid(&home));
        assert!(scene.contacts(&home).is_empty());

        scene.add_object(WorldObject::new(
            "wall",
            Shape::Box {
                half_extents: Vector3::new(0.05, 0.5, 0.5),
            },
            Isometry3::translation(0.3, 0.0, 0.6),
        ));
        let clearance = scene.min_distance(&home);
        let stretched_forward = [0.0, 1.2, 0.0, 0.0, 0.0, 0.0];
        assert!(!scene.is_state_valid(&stretched_forward));
        let contacts = scene.contacts(&stretched_forward);
        assert!(contacts.iter().any(|c| c.second == "wall"));
        assert!(clearance.is_finite());

        scene.remove_object("wall");
        assert!(scene.is_state_valid(&stretched_forward));
    }

    #[test]
    fn self_collision_when_folded() {
        let scene = scene();
        // Elbow folded fully back brings the wrist into the upper arm/base.
        let folded = [0.0, 0.0, 2.6, 0.0, 2.1, 0.0];
        let contacts = scene.contacts(&folded);
        assert!(!scene.is_state_valid(&folded), "{contacts:?}");
        assert!(contacts.iter().all(|c| !c.second.contains("wall")));
    }

    #[test]
    fn joint_limits_make_state_invalid() {
        let scene = scene();
        assert!(!scene.is_state_valid(&[0.0, 3.0, 0.0, 0.0, 0.0, 0.0]));
    }

    #[test]
    fn allowed_object_collision_is_ignored() {
        let mut scene = scene();
        scene.add_object(WorldObject::new(
            "part",
            Shape::Sphere { radius: 0.03 },
            Isometry3::translation(0.0, 0.0, 1.0),
        ));
        let up = [0.0; 6];
        assert!(!scene.is_state_valid(&up));
        scene.allow_object_collision("link6", "part").unwrap();
        scene.allow_object_collision("link5", "part").unwrap();
        scene.allow_object_collision("link4", "part").unwrap();
        assert!(scene.is_state_valid(&up), "{:?}", scene.contacts(&up));
    }

    #[test]
    fn sampled_collision_matrix_disables_never_colliding_pairs() {
        let mut scene = scene();
        let adjacent = scene.disabled_pairs().len();
        assert_eq!(adjacent, scene.chain().link_names().len() - 1);
        let added = scene.generate_collision_matrix(2000, 0.95, 3);
        assert!(added > 0);
        let pairs = scene.disabled_pairs();
        assert!(pairs.iter().any(|p| p.2 == DisableReason::Never));
        // The base and the shoulder link never touch the first wrist link...
        // but the folded self-collision must still be detected.
        assert!(!scene.is_state_valid(&[0.0, 0.0, 2.6, 0.0, 2.1, 0.0]));
    }

    #[test]
    fn motion_check_catches_swept_collision() {
        let mut scene = scene();
        scene.add_object(WorldObject::new(
            "post",
            Shape::Capsule {
                half_length: 1.0,
                radius: 0.05,
            },
            Isometry3::translation(0.5, 0.0, 0.5),
        ));
        let a = [-1.2, 1.0, 0.5, 0.0, 0.0, 0.0];
        let b = [1.2, 1.0, 0.5, 0.0, 0.0, 0.0];
        assert!(scene.is_state_valid(&a) && scene.is_state_valid(&b));
        assert!(!scene.is_motion_valid(&a, &b));
    }

    #[test]
    fn motion_check_does_not_step_over_a_needle() {
        // A 1 mm thick needle that only the edge of the arm brushes.
        let mut scene = scene();
        let a = [-0.6, 1.0, 0.5, 0.0, 0.0, 0.0];
        let b = [0.6, 1.0, 0.5, 0.0, 0.0, 0.0];
        let mut touched = 0;
        for k in 0..12 {
            let x = 0.6 + 0.04 * f64::from(k);
            scene.add_object(WorldObject::new(
                "needle",
                Shape::Box {
                    half_extents: Vector3::new(0.0005, 0.0005, 0.5),
                },
                Isometry3::translation(x, 0.0, 0.5),
            ));
            let mut closest = f64::INFINITY;
            for i in 0..=600 {
                let t = f64::from(i) / 600.0;
                let q: Vec<f64> = a.iter().zip(&b).map(|(p, r)| p + t * (r - p)).collect();
                closest = closest.min(scene.min_distance(&q));
            }
            if closest <= 0.0 {
                touched += 1;
                assert!(!scene.is_motion_valid(&a, &b), "stepped over needle at {x}");
            } else if closest > 1e-3 {
                assert!(scene.is_motion_valid(&a, &b), "false alarm at {x}");
            }
        }
        assert!(touched > 0 && touched < 12);
    }

    #[test]
    fn distance_to_a_box_is_the_smallest_along_the_segment() {
        let mut rng = StdRng::seed_from_u64(4);
        let half = Vector3::new(0.5, 0.2, 0.05);
        for k in 0..500 {
            let mut draw = || Vector3::from_fn(|_, _| rng.random_range(-1.0..1.0));
            let a = Point3::from(draw());
            let mut b = Point3::from(draw());
            // Some parallel to a face.
            if k % 3 == 0 {
                b.y = a.y;
            }
            let found = segment_box_distance(&a, &b, &half);
            let at = |i: i32| point_box_distance(&(a + (b - a) * (f64::from(i) / 1e3)), &half);
            let sampled = (0..=1000).map(at).fold(f64::INFINITY, f64::min);
            assert!(found <= sampled + 1e-12 && found > sampled - 2e-3);
        }
    }

    #[test]
    fn a_path_is_valid_if_all_its_motions_are() {
        let scene = scene();
        let mut rng = StdRng::seed_from_u64(9);
        let (mut good, mut bad) = (0, 0);
        for _ in 0..200 {
            // Small steps in one direction, with a turn halfway.
            let mut q = vec![-0.6, 0.4, 0.8, 0.0, 0.5, 0.0];
            let mut path = vec![q.clone()];
            for _ in 0..2 {
                let step: Vec<f64> = (0..6).map(|_| rng.random_range(-0.06..0.06)).collect();
                for _ in 0..25 {
                    q.iter_mut().zip(&step).for_each(|(v, d)| *v += d);
                    path.push(q.clone());
                }
            }
            let each = path.windows(2).all(|w| scene.is_motion_valid(&w[0], &w[1]));
            assert_eq!(scene.is_path_valid(&path), each);
            *if each { &mut good } else { &mut bad } += 1;
        }
        assert!(good > 20 && bad > 20, "{good} {bad}");
    }

    /// Box shapes at random poses.
    fn random_box(rng: &mut StdRng) -> (Frame, Vector3<f64>) {
        let mut draw = |low, high| Vector3::from_fn(|_, _| rng.random_range(low..high));
        let pose = Isometry3::new(draw(-0.6, 0.6), draw(-2.0, 2.0));
        (Frame::new(&pose), draw(0.02, 0.4))
    }

    #[test]
    fn distance_between_boxes_matches_projections() {
        // Alternating projections come down to the distance of convex sets.
        let mut rng = StdRng::seed_from_u64(6);
        let mut touching = 0;
        for _ in 0..300 {
            let (a, b) = (random_box(&mut rng), random_box(&mut rng));
            let onto = |p: Vector3<f64>, (frame, half): &(Frame, Vector3<f64>)| {
                let q = frame.inverse().transform(&p);
                frame.transform(&q.zip_map(half, |v, h| v.clamp(-h, h)))
            };
            let mut p = a.0.origin;
            let mut q = p;
            for _ in 0..3000 {
                q = onto(p, &b);
                p = onto(q, &a);
            }
            let found = box_box_distance(&a, &b);
            let solid = |(pose, half)| Solid {
                pose,
                form: Form::Box(half),
            };
            let (first, second) = (solid(a), solid(b));
            let other = convex::distance(
                |way| first.furthest(way),
                |way| second.furthest(way),
                a.0.origin - b.0.origin,
                Need::EXACT,
            );
            assert!((found - other).abs() < 1e-5, "{found} {other}");
            assert!(found <= (p - q).norm() + 1e-9, "{found} {}", (p - q).norm());
            assert!(found >= (p - q).norm() - 5e-3);
            assert!((found - box_box_distance(&b, &a)).abs() < 1e-12);
            touching += usize::from(found == 0.0);
        }
        assert!(touching > 20 && touching < 280, "{touching}");
    }

    #[test]
    fn distance_from_cylinders_matches_projections() {
        let mut rng = StdRng::seed_from_u64(8);
        let mut kinds = [0; 3];
        for _ in 0..300 {
            let (frame, half) = random_box(&mut rng);
            let cylinder = Solid {
                pose: frame,
                form: Form::Cylinder {
                    half_length: half.z,
                    radius: half.x,
                },
            };
            let (pose, half) = random_box(&mut rng);
            let other = match rng.random_range(0..2) {
                0 => Form::Box(half),
                _ => Form::Cylinder {
                    half_length: half.z,
                    radius: half.x,
                },
            };
            let other = Solid { pose, form: other };
            let onto = |p: Vector3<f64>, solid: &Solid| {
                let q = solid.pose.inverse().transform(&p);
                solid.pose.transform(&match solid.form {
                    Form::Box(half) => q.zip_map(&half, |v, h| v.clamp(-h, h)),
                    Form::Cylinder {
                        half_length,
                        radius,
                    } => {
                        let share = (radius / q.x.hypot(q.y)).min(1.0);
                        let z = q.z.clamp(-half_length, half_length);
                        Vector3::new(q.x * share, q.y * share, z)
                    }
                    Form::Mesh(_) | Form::Triangle(_) | Form::Voxels(_) => {
                        unreachable!("not made here")
                    }
                })
            };
            let mut p = cylinder.pose.origin;
            let mut q = p;
            for _ in 0..3000 {
                q = onto(p, &other);
                p = onto(q, &cylinder);
            }
            let apart = (p - q).norm();
            for found in [
                cylinder.distance(&other, Need::EXACT, |_| ()),
                other.distance(&cylinder, Need::EXACT, |_| ()),
            ] {
                assert!(
                    found <= apart + 1e-9 && found >= apart - 5e-3,
                    "{found} {apart}"
                );
            }
            let need = Need {
                padding: 0.0,
                least: f64::INFINITY,
                enough: f64::INFINITY,
            };
            let rough = cylinder.distance(&other, need, |_| ());
            assert!(rough <= apart + 1e-9 && rough >= 0.9 * apart - 5e-3);
            // And from a sphere around a point.
            let ball = Capsule {
                a: pose.origin.into(),
                b: pose.origin.into(),
                radius: 0.01,
            };
            let apart = (onto(pose.origin, &cylinder) - pose.origin).norm();
            let found = cylinder.capsule_distance(&ball, Need::EXACT, |_| ());
            assert!((found - (apart - 0.01).max(0.0)).abs() < 1e-5);
            kinds[usize::from(apart == 0.0) + usize::from(found == 0.0)] += 1;
        }
        assert!(kinds[0] > 20 && kinds[1] + kinds[2] > 5, "{kinds:?}");
    }

    #[test]
    fn held_objects_move_with_the_hand() {
        let mut scene = scene();
        let half_extents = Vector3::new(0.4, 0.4, 0.05);
        scene.add_object(WorldObject::new(
            "table",
            Shape::Box { half_extents },
            Isometry3::translation(0.6, 0.0, 0.1),
        ));
        let q = [0.0, 0.3, 1.0, 0.0, 1.0, 0.0];
        let tool = scene.chain().forward_kinematics(&q);
        let half_extents = Vector3::new(0.02, 0.02, 0.15);
        let bar = WorldObject::new("bar", Shape::Box { half_extents }, tool);
        scene.add_object(bar);
        assert!(!scene.is_state_valid(&q));
        assert!(scene.attach_object("cup", "tool0", &q).is_err());
        for link in ["gripper", "link6"] {
            scene.allow_object_collision(link, "bar").unwrap();
        }
        scene.attach_object("bar", "tool0", &q).unwrap();
        let held: Vec<_> = scene.attached_objects().collect();
        assert_eq!(held, [("bar", "tool0")]);
        assert!(scene.is_state_valid(&q), "{:?}", scene.contacts(&q));
        // Lower until the bar, but not the hand, is in the table.
        let mut rng = StdRng::seed_from_u64(2);
        let mut only_bar = 0;
        for _ in 0..2000 {
            let q: Vec<f64> = q.iter().map(|v| v + rng.random_range(-0.8..0.8)).collect();
            let contacts = scene.contacts(&q);
            let mut left = scene.clone();
            left.detach_object("bar", &q).unwrap();
            let expected = scene.chain().forward_kinematics(&q);
            let bar = left.objects().last().unwrap();
            assert!((bar.pose.to_homogeneous() - expected.to_homogeneous()).norm() < 1e-9);
            let near = left.objects_near(bar, 1e-12);
            let of_bar = contacts.iter().filter(|c| c.first == "bar");
            let of_bar: Vec<_> = of_bar.map(|c| c.second.clone()).collect();
            assert_eq!(of_bar, near);
            only_bar += usize::from(!near.is_empty() && of_bar.len() == contacts.len());
        }
        assert!(only_bar > 20, "{only_bar}");
    }

    #[test]
    fn motion_levers_bound_the_true_displacement() {
        let scene = scene();
        let mut rng = StdRng::seed_from_u64(5);
        for _ in 0..500 {
            let a: Vec<f64> = (0..6).map(|_| rng.random_range(-1.0..1.0)).collect();
            let b: Vec<f64> = a.iter().map(|v| v + rng.random_range(-0.3..0.3)).collect();
            let (first, second) = (scene.world_bodies(&a), scene.world_bodies(&b));
            for (k, levers) in scene.levers.iter().enumerate() {
                let bound: f64 = (0..6).map(|i| levers[i] * (a[i] - b[i]).abs()).sum();
                let moved = (first[k].capsule.a - second[k].capsule.a)
                    .norm()
                    .max((first[k].capsule.b - second[k].capsule.b).norm());
                assert!(moved <= bound + 1e-12);
            }
            for (k, &(i, j)) in scene.link_pairs.iter().enumerate() {
                let gap = |bodies: &[Placed]| bodies[i].distance(&bodies[j], Need::EXACT);
                let change = (gap(&first) - gap(&second)).abs();
                let turned = a.iter().zip(&b).map(|(x, y)| (x - y).abs());
                assert!(change <= scene.pair_travel(k, turned) + 2e-6);
            }
        }
    }

    /// The arm of [`WITH_HAND`] with its mesh, an L 0.4 m wide and 0.8 m high.
    fn with_mast() -> PlanningScene {
        let mut model = RobotModel::from_urdf_str(WITH_HAND).unwrap();
        let mut text = String::from("solid angle\n");
        for corner in angle().triangles().iter().flatten() {
            text += &format!("vertex {} {} {}\n", corner.x, corner.y, corner.z);
        }
        model
            .load_meshes(|_| Ok(text.clone().into_bytes()))
            .unwrap();
        PlanningScene::new(model.chain("base", "hand").unwrap())
    }

    #[test]
    fn what_a_mesh_leaves_free_is_free() {
        let mut scene = with_mast();
        let ball = |x: f64, y: f64, z: f64| {
            let shape = Shape::Sphere { radius: 0.02 };
            // In the coordinates of the mast, which stands turned.
            let at = Isometry3::translation(-0.5, 0.0, 0.0)
                * Isometry3::rotation(Vector3::z())
                * Point3::new(x, y, z);
            WorldObject::new("ball", shape, Isometry3::translation(at.x, at.y, at.z))
        };
        scene.add_object(ball(0.2, 0.05, 0.3));
        assert!(scene.is_state_valid(&[0.0]));
        assert!((scene.min_distance(&[0.0]) - 0.08).abs() < 1e-5);
        scene.add_object(ball(0.05, 0.05, 0.7));
        assert!(!scene.is_state_valid(&[0.0]));
        // As an object, too, the arm sweeping over its foot.
        scene.remove_object("ball");
        let shape = Shape::Mesh(Arc::new(angle()));
        scene.add_object(WorldObject::new(
            "angle",
            shape,
            Isometry3::translation(0.45, -0.05, -0.5),
        ));
        assert!(scene.is_state_valid(&[0.0]));
        assert!(!scene.is_state_valid(&[0.3]));
        assert!(!scene.is_motion_valid(&[0.0], &[1.5]));
        assert!(scene.is_motion_valid(&[0.0], &[-0.5]));
    }

    #[test]
    fn an_srdf_has_to_name_every_carried_link() {
        let mut scene = with_mast();
        let pair = |a: &str, b: &str| format!("<disable_collisions link1='{a}' link2='{b}'/>");
        let some = format!("{}{}", pair("column", "left"), pair("right", "column"));
        let rest = format!("{}{}", pair("mast", "left"), pair("mast", "right"));
        let srdf = |inner: &str| format!("<robot name='with_hand'>{inner}</robot>");
        assert_eq!(scene.allow_from_srdf(&srdf(&some)).unwrap(), 0);
        assert_eq!(scene.allow_from_srdf(&srdf(&(some + &rest))).unwrap(), 1);
        assert!(scene.allow_from_srdf("<robot>").is_err());
    }

    fn random_voxels(rng: &mut StdRng, size: f64) -> Voxels {
        let points: Vec<Point3<f64>> = (0..200)
            .map(|_| Point3::from(Vector3::from_fn(|_, _| rng.random_range(-0.5..0.5))))
            .collect();
        Voxels::from_points(&points, size).unwrap()
    }

    #[test]
    fn distance_from_voxels_is_that_of_the_nearest_cube() {
        let mut rng = StdRng::seed_from_u64(11);
        let shapes = [
            Shape::Sphere { radius: 0.05 },
            Shape::Capsule {
                half_length: 0.1,
                radius: 0.02,
            },
            Shape::Box {
                half_extents: Vector3::new(0.02, 0.05, 0.1),
            },
            Shape::Mesh(Arc::new(angle().scaled(&Vector3::repeat(0.5)).unwrap())),
        ];
        let mut free = 0;
        for k in 0..200 {
            let voxels = random_voxels(&mut rng, 0.04);
            let mut pose = |far: f64| {
                let mut draw = |r: f64| Vector3::from_fn(|_, _| rng.random_range(-r..r));
                Isometry3::new(draw(far), draw(2.0))
            };
            let (there, at) = (pose(0.2), pose(0.8));
            let item = Placed::object(&WorldObject::new("item", shapes[k % 4].clone(), at));
            let half_extents = Vector3::repeat(0.02);
            let nearest = voxels
                .centres()
                .map(|p| {
                    let cube = there * Translation3::from(p.coords);
                    let cube = WorldObject::new("cube", Shape::Box { half_extents }, cube);
                    item.distance(&Placed::object(&cube), Need::EXACT)
                })
                .fold(f64::INFINITY, f64::min);
            let voxels = Placed::object(&WorldObject::new(
                "seen",
                Shape::Voxels(Arc::new(voxels)),
                there,
            ));
            let found = item.distance(&voxels, Need::EXACT);
            assert!((found - nearest).abs() < 1e-5, "{found} {nearest}");
            assert_eq!(found, voxels.distance(&item, Need::EXACT));
            let need = Need {
                padding: 0.0,
                least: 1e-4,
                enough: 0.05,
            };
            let rough = item.distance(&voxels, need);
            assert!(rough <= nearest + 1e-9);
            assert_eq!(rough > 0.0, nearest > 0.0);
            assert!(nearest <= 1e-4 || rough >= 1e-4);
            free += usize::from(nearest > 0.0);
        }
        assert!(free > 20 && free < 180, "{free}");
    }

    #[test]
    fn slopes_tell_how_distances_change() {
        let mut rng = StdRng::seed_from_u64(8);
        let mesh = Shape::Mesh(Arc::new(angle().scaled(&Vector3::repeat(0.3)).unwrap()));
        let ball = Shape::Sphere { radius: 0.05 };
        let half_extents = Vector3::new(0.1, 0.05, 0.02);
        let voxels = Shape::Voxels(Arc::new(random_voxels(&mut rng, 0.05)));
        let shapes = [mesh, ball, Shape::Box { half_extents }, voxels];
        let (mut seen, mut off) = (0, 0);
        for k in 0..60 {
            let mut scene = scene();
            let q = scene.chain().random_state(&mut rng);
            let near = scene.chain().forward_kinematics(&q).translation.vector;
            let at = near + Vector3::from_fn(|_, _| rng.random_range(-0.3..0.3));
            let shape = shapes[k % shapes.len()].clone();
            scene.add_object(WorldObject::new("it", shape, Isometry3::from(at)));
            let pairs = scene.closer(&q, 0.2, None).unwrap();
            let slopes = scene.slopes(&q, &pairs, 0.0, None).unwrap();
            for (&pair, (distance, slope)) in pairs.iter().zip(&slopes) {
                let apart =
                    |q: &[f64]| scene.pair_distance(&scene.world_bodies(q), pair, Need::EXACT);
                if apart(&q) < 0.005 {
                    continue;
                }
                // Of many parts, another one will do that is not much further.
                let (least, most) = (0.8 * apart(&q) - 1e-4, 3.0 * apart(&q) + 1e-4);
                assert!((least..most).contains(distance), "{least} {distance}");
                if (apart(&q) - distance).abs() > 1e-5 {
                    continue;
                }
                let turn: Vec<f64> = slope
                    .iter()
                    .map(|_| rng.random_range(-1e-3..1e-3))
                    .collect();
                let there: Vec<f64> = q.iter().zip(&turn).map(|(q, t)| q + t).collect();
                let expected: f64 = slope.iter().zip(&turn).map(|(s, t)| s * t).sum();
                seen += 1;
                // Where another corner becomes the nearest one it is not that.
                off += usize::from((apart(&there) - apart(&q) - expected).abs() > 5e-5);
            }
        }
        assert!(seen > 100 && off * 20 < seen, "{off} of {seen}");
    }

    #[test]
    fn no_voxels_are_no_obstacle() {
        let mut scene = scene();
        let home = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
        let before = scene.min_distance(&home);
        let none = Voxels::from_points(&[Point3::new(f64::NAN, 0.0, 0.0)], 0.02).unwrap();
        assert!(none.is_empty());
        scene.add_object(WorldObject::new(
            "seen",
            Shape::Voxels(Arc::new(none)),
            Isometry3::identity(),
        ));
        assert_eq!(scene.min_distance(&home), before);
        assert!(scene.is_motion_valid(&home, &[0.5, 0.3, 1.2, 0.0, 1.0, 0.0]));
    }

    #[test]
    fn knows_itself_and_known_objects_in_a_scan() {
        let mut scene = scene();
        let home = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
        let tool = scene.chain().forward_kinematics(&home);
        let half_extents = Vector3::repeat(0.03);
        scene.add_object(WorldObject::new("part", Shape::Box { half_extents }, tool));
        scene.attach_object("part", "tool0", &home).unwrap();
        let table = Isometry3::translation(-1.0, 0.0, 0.0);
        scene.add_object(WorldObject::new(
            "table",
            Shape::Box { half_extents },
            table,
        ));
        let news = Point3::new(1.5, 0.0, 0.5);
        let mut points = vec![
            news,
            Point3::new(f64::INFINITY, 0.0, 0.0),
            Point3::new(-1.0, 0.0, 0.05),
            Point3::from(tool.translation.vector),
        ];
        // Known voxels are no reason to leave out what is seen again.
        let seen = Voxels::from_points(&[news], 0.02).unwrap();
        scene.add_object(WorldObject::new(
            "seen",
            Shape::Voxels(Arc::new(seen)),
            Isometry3::identity(),
        ));
        for pose in scene.chain().link_poses(&home).iter().skip(1) {
            points.push(Point3::from(pose.translation.vector));
        }
        let (found, known) = scene.sort_points(&home, &points, 0.05);
        assert_eq!(found, [news]);
        assert_eq!(known.len(), points.len() - 2);
        assert!(scene.sort_points(&home, &points, 0.01).0.len() > 1);
    }
}
