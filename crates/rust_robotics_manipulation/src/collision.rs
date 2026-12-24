//! Planning scene: the robot, world objects and an allowed collision
//! matrix, with self- and world-collision checks.
//!
//! Robot links are approximated by capsules (spheres are capsules of zero
//! length) that contain their URDF geometry: cylinders become capsules of the
//! same radius, boxes become capsules along their longest edge that contain
//! all corners. The approximation is conservative, so a state reported free
//! is free for the URDF geometry too. World objects may be spheres, capsules
//! or boxes; capsule-box distances are exact.

use std::collections::HashSet;

use nalgebra::{Isometry3, Point3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::robot_model::{Frame, Geometry, KinematicChain};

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
#[derive(Debug, Clone, Copy, PartialEq)]
struct Body {
    link: usize,
    local: Capsule,
}

/// Bodies further apart than this \[m\] by a cheap lower bound need no exact
/// distance in the check of a path.
const FAR: f64 = 0.3;

/// Clearance beyond the padding below which a motion counts as touching.
/// It bounds the number of steps of the continuous motion check \[m\].
const MOTION_MARGIN: f64 = 1e-4;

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
            // The capsule must contain the cylinder rims: shorten the core
            // segment by the radius but never below zero, then enlarge the
            // radius if the rims still stick out.
            let half = length / 2.0;
            let core = (half - radius).max(0.0);
            let rim = (half - core).hypot(*radius);
            Some(along(core, Vector3::z(), rim.max(*radius)))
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
        Geometry::Mesh { .. } => None,
    }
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

/// Signed-free distance (clamped at zero for penetration) between a capsule
/// in the planning frame and a world object.
///
/// `to_object` is the inverse of the pose of the object.
fn capsule_object_distance(c: &Capsule, object: &WorldObject, to_object: &Frame) -> f64 {
    let a = to_object.transform(&c.a.coords).into();
    let b = to_object.transform(&c.b.coords).into();
    let raw = match &object.shape {
        Shape::Sphere { radius } => {
            segment_segment_distance(&a, &b, &Point3::origin(), &Point3::origin()) - radius
        }
        Shape::Capsule {
            half_length,
            radius,
        } => {
            let p = Point3::new(0.0, 0.0, -half_length);
            let q = Point3::new(0.0, 0.0, *half_length);
            segment_segment_distance(&a, &b, &p, &q) - radius
        }
        Shape::Box { half_extents } => segment_box_distance(&a, &b, half_extents),
    };
    (raw - c.radius).max(0.0)
}

fn capsule_capsule_distance(c1: &Capsule, c2: &Capsule) -> f64 {
    (segment_segment_distance(&c1.a, &c1.b, &c2.a, &c2.b) - c1.radius - c2.radius).max(0.0)
}

/// Pair of things in contact (or closer than the padding).
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    pub first: String,
    pub second: String,
    pub distance: f64,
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
    allowed_links: HashSet<(usize, usize)>,
    allowed_reasons: Vec<((usize, usize), DisableReason)>,
    allowed_objects: HashSet<(usize, String)>,
    padding: f64,
    /// Body index pairs to check, derived from the fields above.
    link_pairs: Vec<(usize, usize)>,
    /// (body, object) index pairs to check, derived likewise.
    object_pairs: Vec<(usize, usize)>,
    /// From the planning frame to that of each object, derived likewise.
    to_objects: Vec<Frame>,
    /// Per body, the bound on its motion per unit of each joint.
    levers: Vec<Vec<f64>>,
}

/// Memory for checking one state after the other.
#[derive(Default)]
struct Workspace {
    frames: Vec<Frame>,
    /// The bodies in the planning frame, with their links.
    bodies: Vec<(usize, Capsule)>,
}

impl PlanningScene {
    /// Scene with no world objects. Collisions between adjacent links (and
    /// between bodies of the same link) are allowed from the start.
    pub fn new(chain: KinematicChain) -> Self {
        let mut bodies = Vec::new();
        for link in 0..chain.link_names().len() {
            for geometry in chain.link_geometry(link) {
                if let Some(local) = bounding_capsule(&geometry.geometry, &geometry.origin) {
                    let turned = |p: Point3<f64>| chain.in_frame(link, &p.coords).into();
                    let local = Capsule {
                        a: turned(local.a),
                        b: turned(local.b),
                        ..local
                    };
                    bodies.push(Body { link, local });
                }
            }
        }
        let levers = bodies
            .iter()
            .map(|body| {
                let end = body.local.a.coords.norm().max(body.local.b.coords.norm());
                chain.motion_levers(body.link, end + body.local.radius)
            })
            .collect();
        let mut scene = Self {
            chain,
            bodies,
            objects: Vec::new(),
            allowed_links: HashSet::new(),
            allowed_reasons: Vec::new(),
            allowed_objects: HashSet::new(),
            padding: 0.0,
            link_pairs: Vec::new(),
            object_pairs: Vec::new(),
            to_objects: Vec::new(),
            levers,
        };
        for link in 1..scene.chain.link_names().len() {
            scene.allow_pair(link - 1, link, DisableReason::Adjacent);
        }
        scene.update_pairs();
        scene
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

    /// Add or replace a world object by name.
    pub fn add_object(&mut self, object: WorldObject) {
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

    fn link_index(&self, name: &str) -> RoboticsResult<usize> {
        self.chain
            .link_names()
            .iter()
            .position(|l| l == name)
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
        self.link_pairs.clear();
        self.object_pairs.clear();
        let inverse = |o: &WorldObject| Frame::new(&o.pose.inverse());
        self.to_objects = self.objects.iter().map(inverse).collect();
        for (i, first) in self.bodies.iter().enumerate() {
            for (j, second) in self.bodies.iter().enumerate().skip(i + 1) {
                let key = (first.link.min(second.link), first.link.max(second.link));
                if first.link != second.link && !self.allowed_links.contains(&key) {
                    self.link_pairs.push((i, j));
                }
            }
            for (k, object) in self.objects.iter().enumerate() {
                let key = (first.link, object.name.clone());
                if !self.allowed_objects.contains(&key) {
                    self.object_pairs.push((i, k));
                }
            }
        }
    }

    fn place_bodies(&self, q: &[f64], space: &mut Workspace) {
        self.chain.frames(q, &mut space.frames);
        space.bodies.clear();
        for body in &self.bodies {
            let frame = &space.frames[body.link];
            let capsule = Capsule {
                a: frame.transform(&body.local.a.coords).into(),
                b: frame.transform(&body.local.b.coords).into(),
                radius: body.local.radius,
            };
            space.bodies.push((body.link, capsule));
        }
    }

    fn world_bodies(&self, q: &[f64]) -> Vec<(usize, Capsule)> {
        let mut space = Workspace::default();
        self.place_bodies(q, &mut space);
        space.bodies
    }

    /// Visit every checked pair with its distance; stop when `visit` returns
    /// `false`.
    fn for_each_pair(&self, q: &[f64], mut visit: impl FnMut(&str, &str, f64) -> bool) {
        let bodies = self.world_bodies(q);
        let names = self.chain.link_names();
        for &(i, j) in &self.link_pairs {
            let ((li, ci), (lj, cj)) = (&bodies[i], &bodies[j]);
            if !visit(&names[*li], &names[*lj], capsule_capsule_distance(ci, cj)) {
                return;
            }
        }
        for &(i, k) in &self.object_pairs {
            let (li, ci) = &bodies[i];
            let object = &self.objects[k];
            if !visit(
                &names[*li],
                &object.name,
                capsule_object_distance(ci, object, &self.to_objects[k]),
            ) {
                return;
            }
        }
    }

    /// Whether `q` is within joint limits and free of collisions.
    pub fn is_state_valid(&self, q: &[f64]) -> bool {
        self.chain.within_limits(q)
            && self.all_pairs(q, &mut Workspace::default(), |_, lower_bound, exact| {
                lower_bound > self.padding || exact() > self.padding
            })
    }

    /// All pairs closer than the padding at `q`.
    pub fn contacts(&self, q: &[f64]) -> Vec<Contact> {
        let mut contacts = Vec::new();
        let padding = self.padding;
        self.for_each_pair(q, |first, second, distance| {
            if distance <= padding {
                contacts.push(Contact {
                    first: first.to_string(),
                    second: second.to_string(),
                    distance,
                });
            }
            true
        });
        contacts
    }

    /// Smallest distance between any checked pair at `q` (clearance).
    pub fn min_distance(&self, q: &[f64]) -> f64 {
        let mut best = f64::INFINITY;
        self.for_each_pair(q, |_, _, d| {
            best = best.min(d);
            true
        });
        best
    }

    /// Cheap lower bound on the distance between a body and an object.
    fn object_gap(c: &Capsule, object: &WorldObject, to_object: &Frame) -> f64 {
        match &object.shape {
            Shape::Box { half_extents } => {
                let p = to_object.transform(&c.centre().coords);
                let outside = (p.abs() - half_extents).sup(&Vector3::zeros());
                outside.norm() - c.outer_radius()
            }
            // Already closed form.
            Shape::Sphere { .. } | Shape::Capsule { .. } => f64::NEG_INFINITY,
        }
    }

    /// Visit every checked pair at `q` until `visit` returns `false`: the
    /// index of the body whose motion bounds how much nearer the two come, a
    /// cheap lower bound on their distance and the distance itself.
    fn all_pairs(
        &self,
        q: &[f64],
        space: &mut Workspace,
        mut visit: impl FnMut(usize, f64, &dyn Fn() -> f64) -> bool,
    ) -> bool {
        self.place_bodies(q, space);
        let bodies = &space.bodies;
        self.link_pairs.iter().all(|&(i, j)| {
            let (ci, cj) = (&bodies[i].1, &bodies[j].1);
            let bound = ci.sphere_gap(&cj.centre(), cj.outer_radius());
            // Seen from the inner link, the outer one is moved only by the
            // joints between them, a subset of those in its own bound.
            let outer = if bodies[i].0 > bodies[j].0 { i } else { j };
            visit(outer, bound, &|| capsule_capsule_distance(ci, cj))
        }) && self.object_pairs.iter().all(|&(i, k)| {
            let (c, object) = (&bodies[i].1, &self.objects[k]);
            let to_object = &self.to_objects[k];
            let bound = Self::object_gap(c, object, to_object);
            visit(i, bound, &|| capsule_object_distance(c, object, to_object))
        })
    }

    /// Fraction of a motion that can be travelled from `q` with no pair
    /// coming within the padding, given how far each body can move over the
    /// whole motion; `None` if a pair is already within the padding plus
    /// [`MOTION_MARGIN`].
    fn safe_advance(&self, q: &[f64], travel: &[f64], space: &mut Workspace) -> Option<f64> {
        let mut advance = f64::INFINITY;
        self.all_pairs(q, space, |body, lower_bound, exact| {
            let travel = travel[body];
            // A pair whose cheap lower bound cannot shorten the step is skipped.
            let slack = lower_bound - self.padding;
            if slack > MOTION_MARGIN && slack >= advance * travel {
                return true;
            }
            let slack = exact() - self.padding;
            if slack <= MOTION_MARGIN {
                return false;
            }
            if travel > 0.0 {
                advance = advance.min(slack / travel);
            }
            true
        })
        .then_some(advance)
    }

    /// Upper bound on how far each body moves from `a` to `b`.
    fn travel(&self, a: &[f64], b: &[f64], travel: &mut Vec<f64>) {
        travel.clear();
        travel.extend(self.levers.iter().map(|levers| {
            let each = levers.iter().zip(a.iter().zip(b));
            each.map(|(lever, (x, y))| lever * (x - y).abs())
                .sum::<f64>()
        }));
    }

    /// Whether the whole straight joint-space motion from `a` to `b` is
    /// valid. The check is continuous, not sampled: from each checked state
    /// it advances only as far as no body can cover its measured clearance,
    /// so thin obstacles cannot be stepped over. Motions that come within
    /// 0.1 mm of the padding are rejected.
    pub fn is_motion_valid(&self, a: &[f64], b: &[f64]) -> bool {
        // The limits are a box, so checking both ends covers the motion.
        if !self.chain.within_limits(a) || !self.chain.within_limits(b) {
            return false;
        }
        let mut space = Workspace::default();
        let mut travel = Vec::new();
        self.travel(a, b, &mut travel);
        // The far end first: it is the likeliest to be invalid.
        let Some(before_end) = self.safe_advance(b, &travel, &mut space) else {
            return false;
        };
        let mut t = 0.0;
        let mut q = a.to_vec();
        loop {
            let Some(advance) = self.safe_advance(&q, &travel, &mut space) else {
                return false;
            };
            t += advance;
            if t + before_end >= 1.0 {
                return true;
            }
            for (v, (x, y)) in q.iter_mut().zip(a.iter().zip(b)) {
                *v = x + t * (y - x);
            }
        }
    }

    /// Whether all the straight motions from each state of `path` to the next
    /// are valid, as [`Self::is_motion_valid`] checks each of them. Clearance
    /// measured on one motion also counts for those after it, so this is much
    /// faster where the states are close together, as on a trajectory.
    pub fn is_path_valid(&self, path: &[Vec<f64>]) -> bool {
        if path.iter().any(|q| !self.chain.within_limits(q)) {
            return false;
        }
        let Some(mut q) = path.first().cloned() else {
            return true;
        };
        let mut space = Workspace::default();
        let mut travel = Vec::new();
        // For each pair, the body and how far it may still move.
        let mut slacks: Vec<(usize, f64)> = Vec::new();
        let (mut next, mut t) = (1, 0.0);
        loop {
            slacks.clear();
            let clear = self.all_pairs(&q, &mut space, |body, lower_bound, exact| {
                let slack = if lower_bound > self.padding + FAR {
                    lower_bound
                } else {
                    exact()
                } - self.padding;
                slacks.push((body, slack));
                slack > MOTION_MARGIN
            });
            if !clear {
                return false;
            }
            loop {
                if next >= path.len() {
                    return true;
                }
                let (from, to) = (&path[next - 1], &path[next]);
                self.travel(from, to, &mut travel);
                let mut advance = f64::INFINITY;
                for &(body, slack) in &slacks {
                    if travel[body] > 0.0 {
                        advance = advance.min(slack / travel[body]);
                    }
                }
                if t + advance < 1.0 {
                    t += advance;
                    for (v, (x, y)) in q.iter_mut().zip(from.iter().zip(to)) {
                        *v = x + t * (y - x);
                    }
                    break;
                }
                for (body, slack) in &mut slacks {
                    *slack -= (1.0 - t) * travel[*body];
                }
                (next, t) = (next + 1, 0.0);
            }
        }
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
        let links = self.chain.link_names().len();
        let before = self.allowed_links.len();
        let zero = vec![0.0; self.chain.dof()];
        let zero = {
            let mut z = zero;
            self.chain.clamp_to_limits(&mut z);
            z
        };
        let mut pair_hits = vec![vec![0usize; links]; links];
        let mut pair_seen = vec![vec![false; links]; links];
        let mut record = |scene: &Self, q: &[f64], hits: &mut Vec<Vec<usize>>| {
            let bodies = scene.world_bodies(q);
            let mut collided = HashSet::new();
            for (i, (li, ci)) in bodies.iter().enumerate() {
                for (lj, cj) in &bodies[i + 1..] {
                    if li == lj {
                        continue;
                    }
                    let key = (*li.min(lj), *li.max(lj));
                    pair_seen[key.0][key.1] = true;
                    if capsule_capsule_distance(ci, cj) <= scene.padding {
                        collided.insert(key);
                    }
                }
            }
            for (a, b) in collided {
                hits[a][b] += 1;
            }
        };
        let mut default_hits = vec![vec![0usize; links]; links];
        record(self, &zero, &mut default_hits);
        let default_pairs: Vec<(usize, usize)> = default_hits
            .iter()
            .enumerate()
            .flat_map(|(a, row)| {
                row.iter()
                    .enumerate()
                    .filter(move |&(b, &hits)| b > a && hits > 0)
                    .map(move |(b, _)| (a, b))
            })
            .collect();
        for (a, b) in default_pairs {
            self.allow_pair(a, b, DisableReason::Default);
        }
        let mut rng = StdRng::seed_from_u64(seed);
        for _ in 0..samples {
            let q: Vec<f64> = self
                .chain
                .joints()
                .iter()
                .map(|j| {
                    if j.lower < j.upper {
                        rng.random_range(j.lower..=j.upper)
                    } else {
                        j.lower
                    }
                })
                .collect();
            record(self, &q, &mut pair_hits);
        }
        for a in 0..links {
            for b in a + 1..links {
                if !pair_seen[a][b] {
                    continue;
                }
                let hits = pair_hits[a][b];
                if samples > 0 && hits as f64 >= always_fraction * samples as f64 {
                    self.allow_pair(a, b, DisableReason::Default);
                } else if hits == 0 {
                    self.allow_pair(a, b, DisableReason::Never);
                }
            }
        }
        self.update_pairs();
        self.allowed_links.len() - before
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
                let moved = (first[k].1.a - second[k].1.a)
                    .norm()
                    .max((first[k].1.b - second[k].1.b).norm());
                assert!(moved <= bound + 1e-12);
            }
        }
    }
}
