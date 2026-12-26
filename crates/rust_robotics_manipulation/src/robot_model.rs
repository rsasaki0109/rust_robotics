//! Robot description from URDF and kinematic chains over it.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use nalgebra::{
    Isometry3, Matrix3, Matrix3xX, Matrix6xX, Rotation3, Translation3, Unit, UnitQuaternion,
    Vector3, Vector6,
};
use rand::Rng;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::load::Load;
use crate::mesh::Mesh;

/// Collision or visual shape, in the frame given by its origin.
#[derive(Debug, Clone, PartialEq)]
pub enum Geometry {
    Sphere {
        radius: f64,
    },
    /// Full edge lengths along x, y, z.
    Box {
        size: Vector3<f64>,
    },
    /// Along local z, centred on the origin.
    Cylinder {
        radius: f64,
        length: f64,
    },
    /// Along local z, centred on the origin; `length` excludes the caps.
    Capsule {
        radius: f64,
        length: f64,
    },
    /// Not used for collision checks before the file has been read, see
    /// [`RobotModel::load_meshes`].
    Mesh {
        filename: String,
        scale: Vector3<f64>,
        mesh: Option<Arc<Mesh>>,
    },
}

/// One `<collision>` element of a link.
#[derive(Debug, Clone, PartialEq)]
pub struct CollisionGeometry {
    pub origin: Isometry3<f64>,
    pub geometry: Geometry,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    pub name: String,
    pub collisions: Vec<CollisionGeometry>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointType {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
}

impl JointType {
    fn parse(value: &str) -> RoboticsResult<Self> {
        Ok(match value {
            "revolute" => Self::Revolute,
            "continuous" => Self::Continuous,
            "prismatic" => Self::Prismatic,
            "fixed" => Self::Fixed,
            "floating" => Self::Floating,
            "planar" => Self::Planar,
            other => {
                return Err(RoboticsError::InvalidParameter(format!(
                    "unknown joint type '{other}'"
                )))
            }
        })
    }
}

/// `<limit>` element. Position limits are ignored for continuous joints.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointLimits {
    pub lower: f64,
    pub upper: f64,
    pub velocity: f64,
    pub effort: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub name: String,
    pub joint_type: JointType,
    pub parent: String,
    pub child: String,
    /// Parent link frame to joint frame at zero position.
    pub origin: Isometry3<f64>,
    pub axis: Unit<Vector3<f64>>,
    pub limits: Option<JointLimits>,
    /// The joint that this one follows.
    pub mimic: Option<Mimic>,
}

/// `<mimic>` element: multiplier times the position of a joint, plus offset.
#[derive(Debug, Clone, PartialEq)]
pub struct Mimic {
    pub joint: String,
    pub multiplier: f64,
    pub offset: f64,
}

/// Links and joints of a robot, as a tree.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotModel {
    pub name: String,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
}

fn parse_floats<const N: usize>(text: Option<&str>, default: [f64; N]) -> RoboticsResult<[f64; N]> {
    let Some(text) = text else {
        return Ok(default);
    };
    let values: Vec<f64> = text
        .split_whitespace()
        .map(|v| v.parse::<f64>())
        .collect::<Result<_, _>>()
        .map_err(|e| RoboticsError::InvalidParameter(format!("bad number in '{text}': {e}")))?;
    values
        .try_into()
        .map_err(|_| RoboticsError::InvalidParameter(format!("expected {N} numbers, got '{text}'")))
}

fn parse_attr(node: roxmltree::Node, name: &str) -> RoboticsResult<f64> {
    let text = node.attribute(name).ok_or_else(|| {
        RoboticsError::InvalidParameter(format!("<{}> lacks '{name}'", node.tag_name().name()))
    })?;
    text.trim()
        .parse()
        .map_err(|e| RoboticsError::InvalidParameter(format!("bad '{name}' = '{text}': {e}")))
}

fn parse_origin(parent: roxmltree::Node) -> RoboticsResult<Isometry3<f64>> {
    let Some(origin) = parent.children().find(|n| n.has_tag_name("origin")) else {
        return Ok(Isometry3::identity());
    };
    let [x, y, z] = parse_floats(origin.attribute("xyz"), [0.0; 3])?;
    let [roll, pitch, yaw] = parse_floats(origin.attribute("rpy"), [0.0; 3])?;
    Ok(Isometry3::from_parts(
        Translation3::new(x, y, z),
        UnitQuaternion::from_euler_angles(roll, pitch, yaw),
    ))
}

fn parse_geometry(node: roxmltree::Node) -> RoboticsResult<Option<Geometry>> {
    let Some(geometry) = node.children().find(|n| n.has_tag_name("geometry")) else {
        return Ok(None);
    };
    let Some(shape) = geometry.children().find(|n| n.is_element()) else {
        return Ok(None);
    };
    Ok(Some(match shape.tag_name().name() {
        "sphere" => Geometry::Sphere {
            radius: parse_attr(shape, "radius")?,
        },
        "box" => {
            let [x, y, z] = parse_floats(shape.attribute("size"), [0.0; 3])?;
            Geometry::Box {
                size: Vector3::new(x, y, z),
            }
        }
        "cylinder" => Geometry::Cylinder {
            radius: parse_attr(shape, "radius")?,
            length: parse_attr(shape, "length")?,
        },
        "capsule" => Geometry::Capsule {
            radius: parse_attr(shape, "radius")?,
            length: parse_attr(shape, "length")?,
        },
        "mesh" => Geometry::Mesh {
            filename: shape.attribute("filename").unwrap_or_default().to_string(),
            scale: parse_floats(shape.attribute("scale"), [1.0; 3])?.into(),
            mesh: None,
        },
        other => {
            return Err(RoboticsError::InvalidParameter(format!(
                "unknown geometry <{other}>"
            )))
        }
    }))
}

impl RobotModel {
    /// Parse a URDF document.
    pub fn from_urdf_str(urdf: &str) -> RoboticsResult<Self> {
        Ok(Self::parse(urdf, false)?.0)
    }

    /// The robot, and if `visuals`, the links that have a shape to look at but
    /// none for collisions, which then is used for those.
    pub(crate) fn parse(urdf: &str, visuals: bool) -> RoboticsResult<(Self, Vec<String>)> {
        let doc = roxmltree::Document::parse(urdf)
            .map_err(|e| RoboticsError::InvalidParameter(format!("invalid URDF XML: {e}")))?;
        let robot = doc.root_element();
        if !robot.has_tag_name("robot") {
            return Err(RoboticsError::InvalidParameter(
                "URDF root element must be <robot>".to_string(),
            ));
        }
        let name = robot.attribute("name").unwrap_or_default().to_string();

        let mut seen = Vec::new();
        let mut links = Vec::new();
        for link in robot.children().filter(|n| n.has_tag_name("link")) {
            let link_name = link
                .attribute("name")
                .ok_or_else(|| RoboticsError::InvalidParameter("<link> without name".into()))?;
            let shapes = |tag: &str| {
                let mut shapes = Vec::new();
                for shape in link.children().filter(|n| n.has_tag_name(tag)) {
                    if let Some(geometry) = parse_geometry(shape)? {
                        shapes.push(CollisionGeometry {
                            origin: parse_origin(shape)?,
                            geometry,
                        });
                    }
                }
                RoboticsResult::Ok(shapes)
            };
            let mut collisions = shapes("collision")?;
            if visuals && collisions.is_empty() {
                collisions = shapes("visual")?;
                if !collisions.is_empty() {
                    seen.push(link_name.to_string());
                }
            }
            links.push(Link {
                name: link_name.to_string(),
                collisions,
            });
        }

        let mut joints = Vec::new();
        for joint in robot.children().filter(|n| n.has_tag_name("joint")) {
            let joint_name = joint
                .attribute("name")
                .ok_or_else(|| RoboticsError::InvalidParameter("<joint> without name".into()))?;
            let joint_type = JointType::parse(joint.attribute("type").unwrap_or_default())?;
            let link_attr = |tag: &str| -> RoboticsResult<String> {
                joint
                    .children()
                    .find(|n| n.has_tag_name(tag))
                    .and_then(|n| n.attribute("link"))
                    .map(str::to_string)
                    .ok_or_else(|| {
                        RoboticsError::InvalidParameter(format!(
                            "joint '{joint_name}' lacks <{tag} link=...>"
                        ))
                    })
            };
            let axis_node = joint.children().find(|n| n.has_tag_name("axis"));
            let [ax, ay, az] =
                parse_floats(axis_node.and_then(|n| n.attribute("xyz")), [1.0, 0.0, 0.0])?;
            let axis = match Unit::try_new(Vector3::new(ax, ay, az), 1e-12) {
                Some(axis) => axis,
                // It has no meaning there, and some files say zero.
                None if joint_type == JointType::Fixed => Vector3::x_axis(),
                None => {
                    return Err(RoboticsError::InvalidParameter(format!(
                        "joint '{joint_name}' has a zero axis"
                    )))
                }
            };
            let limits = match joint.children().find(|n| n.has_tag_name("limit")) {
                Some(limit) => Some(JointLimits {
                    lower: limit
                        .attribute("lower")
                        .map_or(Ok(0.0), |_| parse_attr(limit, "lower"))?,
                    upper: limit
                        .attribute("upper")
                        .map_or(Ok(0.0), |_| parse_attr(limit, "upper"))?,
                    velocity: parse_attr(limit, "velocity")?,
                    effort: parse_attr(limit, "effort")?,
                }),
                None => None,
            };
            if matches!(joint_type, JointType::Revolute | JointType::Prismatic) && limits.is_none()
            {
                return Err(RoboticsError::InvalidParameter(format!(
                    "joint '{joint_name}' needs a <limit>"
                )));
            }
            let mimic = match joint.children().find(|n| n.has_tag_name("mimic")) {
                Some(node) => {
                    let number = |name, default| match node.attribute(name) {
                        Some(_) => parse_attr(node, name),
                        None => Ok(default),
                    };
                    Some(Mimic {
                        joint: node.attribute("joint").unwrap_or_default().to_string(),
                        multiplier: number("multiplier", 1.0)?,
                        offset: number("offset", 0.0)?,
                    })
                }
                None => None,
            };
            joints.push(Joint {
                name: joint_name.to_string(),
                joint_type,
                parent: link_attr("parent")?,
                child: link_attr("child")?,
                origin: parse_origin(joint)?,
                axis,
                limits,
                mimic,
            });
        }

        let model = Self {
            name,
            links,
            joints,
        };
        model.validate_tree()?;
        Ok((model, seen))
    }

    /// Parse a URDF file and read the meshes it refers to. Those named
    /// `package://NAME/...` are looked for in the folder `NAME` within each of
    /// `package_dirs`, such as `/opt/ros/jazzy/share`, other relative names
    /// next to the file.
    pub fn from_urdf_file(
        path: impl AsRef<Path>,
        package_dirs: &[impl AsRef<Path>],
    ) -> RoboticsResult<Self> {
        let path = path.as_ref();
        let failed = |path: &Path, e: std::io::Error| {
            RoboticsError::InvalidParameter(format!("cannot read '{}': {e}", path.display()))
        };
        let urdf = std::fs::read_to_string(path).map_err(|e| failed(path, e))?;
        let mut model = Self::from_urdf_str(&urdf)?;
        model.load_meshes(|name| {
            let file: PathBuf = if let Some(inner) = name.strip_prefix("package://") {
                let found = package_dirs.iter().map(|dir| dir.as_ref().join(inner));
                found.into_iter().find(|f| f.exists()).ok_or_else(|| {
                    RoboticsError::InvalidParameter(format!("'{name}' is in no package folder"))
                })?
            } else {
                let name = name.strip_prefix("file://").unwrap_or(name);
                path.parent().unwrap_or(Path::new("")).join(name)
            };
            std::fs::read(&file).map_err(|e| failed(&file, e))
        })?;
        Ok(model)
    }

    /// Names of the collision meshes that have not been read. A scene knows
    /// nothing of the shapes they stand for.
    pub fn unread_meshes(&self) -> Vec<&str> {
        let collisions = self.links.iter().flat_map(|l| &l.collisions);
        let mut names: Vec<&str> = collisions
            .filter_map(|c| match &c.geometry {
                Geometry::Mesh {
                    filename,
                    mesh: None,
                    ..
                } => Some(&filename[..]),
                _ => None,
            })
            .collect();
        names.sort_unstable();
        names.dedup();
        names
    }

    /// Read the collision meshes, STL, OBJ or DAE, given a function that returns
    /// the contents of a file named as in the URDF.
    pub fn load_meshes(
        &mut self,
        read: impl FnMut(&str) -> RoboticsResult<Vec<u8>>,
    ) -> RoboticsResult<()> {
        match self.load_some_meshes(read).into_iter().next() {
            Some((_, error)) => Err(error),
            None => Ok(()),
        }
    }

    /// The same, going on where one cannot be read. Returns those.
    pub(crate) fn load_some_meshes(
        &mut self,
        mut read: impl FnMut(&str) -> RoboticsResult<Vec<u8>>,
    ) -> Vec<(String, RoboticsError)> {
        let mut failed: Vec<(String, RoboticsError)> = Vec::new();
        let mut loaded: Vec<(String, Vector3<f64>, Arc<Mesh>)> = Vec::new();
        let collisions = self.links.iter_mut().flat_map(|l| &mut l.collisions);
        for collision in collisions {
            let Geometry::Mesh {
                filename,
                scale,
                mesh,
            } = &mut collision.geometry
            else {
                continue;
            };
            let same = |(name, by, _): &&(String, Vector3<f64>, _)| name == filename && by == scale;
            if failed.iter().any(|(name, _)| name == filename) {
                continue;
            }
            let known = loaded.iter().find(same).map(|(_, _, mesh)| mesh.clone());
            let made = match known {
                Some(made) => made,
                None => {
                    let raw = read(filename).and_then(|data| Mesh::from_named(filename, &data));
                    let made = match *scale == Vector3::repeat(1.0) {
                        true => raw,
                        false => raw.and_then(|raw| raw.scaled(scale)),
                    };
                    let made = match made {
                        Ok(made) => Arc::new(made),
                        Err(error) => {
                            failed.push((filename.clone(), error));
                            continue;
                        }
                    };
                    loaded.push((filename.clone(), *scale, made.clone()));
                    made
                }
            };
            *mesh = Some(made);
        }
        failed
    }

    fn validate_tree(&self) -> RoboticsResult<()> {
        let mut seen = HashMap::new();
        for link in &self.links {
            if seen.insert(link.name.as_str(), ()).is_some() {
                return Err(RoboticsError::InvalidParameter(format!(
                    "duplicate link '{}'",
                    link.name
                )));
            }
        }
        let mut has_parent = HashMap::new();
        for joint in &self.joints {
            for link in [&joint.parent, &joint.child] {
                if !seen.contains_key(link.as_str()) {
                    return Err(RoboticsError::InvalidParameter(format!(
                        "joint '{}' refers to unknown link '{link}'",
                        joint.name
                    )));
                }
            }
            if has_parent.insert(joint.child.as_str(), ()).is_some() {
                return Err(RoboticsError::InvalidParameter(format!(
                    "link '{}' has two parent joints",
                    joint.child
                )));
            }
        }
        let roots = self
            .links
            .iter()
            .filter(|l| !has_parent.contains_key(l.name.as_str()))
            .count();
        if roots != 1 {
            return Err(RoboticsError::InvalidParameter(format!(
                "URDF must have exactly one root link, found {roots}"
            )));
        }
        Ok(())
    }

    pub fn link(&self, name: &str) -> Option<&Link> {
        self.links.iter().find(|l| l.name == name)
    }

    pub fn joint(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.name == name)
    }

    /// The link without a parent joint.
    pub fn root_link(&self) -> &str {
        self.links
            .iter()
            .find(|l| !self.joints.iter().any(|j| j.child == l.name))
            .map(|l| l.name.as_str())
            .unwrap_or_default()
    }

    fn parent_joint(&self, link: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.child == link)
    }

    /// The serial chain from `base` to `tip` (a planning group in MoveIt).
    /// The rest of the robot, such as fingers or a body below the arm, is
    /// carried along with its joints at zero.
    pub fn chain(&self, base: &str, tip: &str) -> RoboticsResult<KinematicChain> {
        KinematicChain::new(self, base, tip, &[])
    }

    /// The same with some of the other joints at the given positions, e.g.
    /// with the fingers open.
    pub fn chain_with(
        &self,
        base: &str,
        tip: &str,
        others: &[(&str, f64)],
    ) -> RoboticsResult<KinematicChain> {
        KinematicChain::new(self, base, tip, others)
    }

    /// Position of a joint that nothing else is known about: zero, or as near
    /// to it as the limits allow.
    pub(crate) fn rest_position(&self, name: &str) -> f64 {
        match self.joint(name).map(|j| (j.joint_type, j.limits)) {
            Some((JointType::Revolute | JointType::Prismatic, Some(limits))) => {
                0.0f64.max(limits.lower).min(limits.upper)
            }
            _ => 0.0,
        }
    }

    /// The joint that this one follows, by which factor, and with which offset.
    pub(crate) fn leader(&self, joint: &Joint) -> Option<(&Joint, f64, f64)> {
        let mimic = joint.mimic.as_ref()?;
        let mut leader = self.joint(&mimic.joint)?;
        let (mut multiplier, mut offset) = (mimic.multiplier, mimic.offset);
        // That may follow one too, but not in a circle.
        for _ in 0..self.joints.len() {
            let Some(next) = &leader.mimic else {
                return Some((leader, multiplier, offset));
            };
            offset += multiplier * next.offset;
            multiplier *= next.multiplier;
            leader = self.joint(&next.joint)?;
        }
        None
    }

    /// Transform over a joint that is not on the chain.
    fn fixed_transform(&self, joint: &Joint, others: &[(&str, f64)]) -> Isometry3<f64> {
        let given = |name: &str| others.iter().find(|(n, _)| *n == name).map(|(_, v)| *v);
        let clamped = |joint: &Joint| self.rest_position(&joint.name);
        let position = given(&joint.name).unwrap_or_else(|| match &joint.mimic {
            Some(mimic) => {
                let leader = self.joint(&mimic.joint).map_or(0.0, clamped);
                mimic.multiplier * given(&mimic.joint).unwrap_or(leader) + mimic.offset
            }
            None => clamped(joint),
        });
        let moved = joint.axis.into_inner() * position;
        joint.origin
            * match joint.joint_type {
                JointType::Prismatic => Isometry3::new(moved, Vector3::zeros()),
                JointType::Revolute | JointType::Continuous => {
                    Isometry3::new(Vector3::zeros(), moved)
                }
                _ => Isometry3::identity(),
            }
    }
}

/// Movable joint of a [`KinematicChain`].
#[derive(Debug, Clone, PartialEq)]
pub struct ChainJoint {
    pub name: String,
    pub prismatic: bool,
    pub continuous: bool,
    pub lower: f64,
    pub upper: f64,
    pub max_velocity: f64,
    /// Not in URDF; MoveIt reads it from `joint_limits.yaml`. Defaults to
    /// twice the velocity limit.
    pub max_acceleration: f64,
    /// Largest change of the acceleration per second, not in URDF either.
    /// Infinite unless it is set, and then not limited.
    pub max_jerk: f64,
}

impl ChainJoint {
    /// Heeds the limits of a joint that follows this one.
    fn led_by(&mut self, follower: &Joint, multiplier: f64, offset: f64) {
        // A full turn of this one is not one of the other.
        self.continuous = false;
        let turns = follower.joint_type == JointType::Continuous;
        let Some(limits) = follower.limits.filter(|_| multiplier != 0.0) else {
            return;
        };
        let ends = [limits.lower, limits.upper].map(|end| (end - offset) / multiplier);
        let lower = self.lower.max(ends[0].min(ends[1]));
        let upper = self.upper.min(ends[0].max(ends[1]));
        // Limits that leave nothing are taken for a mistake.
        if !turns && lower < upper {
            (self.lower, self.upper) = (lower, upper);
        }
        let velocity = limits.velocity.abs() / multiplier.abs();
        if velocity > 0.0 && velocity < self.max_velocity {
            self.max_velocity = velocity;
            self.max_acceleration = 2.0 * velocity;
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Segment {
    pub(crate) origin: Isometry3<f64>,
    /// Index into `joints`, or `None` for a fixed joint.
    pub(crate) joint: Option<usize>,
    /// Set if that joint only leads the one of this segment.
    pub(crate) follows: Option<Follows>,
    /// Fixed transform from the previous [`Frame`] to the one of this joint.
    pub(crate) fixed: Frame,
    /// Whether that does not turn, as is common.
    pub(crate) straight: bool,
    /// The axis in the frame of this joint: which coordinate, and its sign.
    pub(crate) along: (usize, f64),
    /// Turns that axis onto the one of the joint.
    pub(crate) align: Matrix3<f64>,
}

impl Segment {
    /// Whether the joint of this segment slides.
    fn is_prismatic(&self, joints: &[ChainJoint]) -> bool {
        let of = |follows: Follows| follows.prismatic;
        let own = || self.joint.is_some_and(|k| joints[k].prismatic);
        self.follows.map_or_else(own, of)
    }

    /// Where it is, given the joint of the chain.
    fn position(&self, q: f64) -> f64 {
        self.follows.map_or(q, |f| f.multiplier * q + f.offset)
    }
}

/// How a joint follows another one: see [`Mimic`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Follows {
    pub(crate) prismatic: bool,
    pub(crate) multiplier: f64,
    pub(crate) offset: f64,
}

/// Pose of a chain link, if need be turned about its origin so that the axis
/// of the joint that moves it is along a coordinate: that joint then only
/// mixes two columns of the rotation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Frame {
    /// Columns of the rotation.
    pub(crate) axes: [Vector3<f64>; 3],
    pub(crate) origin: Vector3<f64>,
}

impl Frame {
    pub(crate) fn new(pose: &Isometry3<f64>) -> Self {
        let rotation = pose.rotation.to_rotation_matrix().into_inner();
        Self::from_parts(&rotation, pose.translation.vector)
    }

    fn from_parts(rotation: &Matrix3<f64>, origin: Vector3<f64>) -> Self {
        Self {
            axes: [0, 1, 2].map(|k| rotation.column(k).into_owned()),
            origin,
        }
    }

    #[inline]
    fn rotate(&self, p: &Vector3<f64>) -> Vector3<f64> {
        let [x, y, z] = &self.axes;
        Vector3::new(
            x.x * p.x + y.x * p.y + z.x * p.z,
            x.y * p.x + y.y * p.y + z.y * p.z,
            x.z * p.x + y.z * p.y + z.z * p.z,
        )
    }

    #[inline]
    pub(crate) fn transform(&self, p: &Vector3<f64>) -> Vector3<f64> {
        self.rotate(p) + self.origin
    }

    /// Components of a vector along the axes.
    pub(crate) fn components(&self, vector: &Vector3<f64>) -> [f64; 3] {
        self.axes.map(|axis| axis.dot(vector))
    }

    /// `inner`, given in the coordinates of this frame, in the outer ones.
    pub(crate) fn then(&self, inner: &Self) -> Self {
        Self {
            axes: inner.axes.map(|axis| self.rotate(&axis)),
            origin: self.transform(&inner.origin),
        }
    }

    pub(crate) fn inverse(&self) -> Self {
        let [x, y, z] = &self.axes;
        let mut turned = Self {
            axes: [0, 1, 2].map(|k| Vector3::new(x[k], y[k], z[k])),
            origin: Vector3::zeros(),
        };
        turned.origin = -turned.rotate(&self.origin);
        turned
    }

    /// Matrix that takes the half extents of a box in this frame to those of
    /// the box around it in the outer one.
    pub(crate) fn spread(&self) -> Matrix3<f64> {
        Matrix3::from_columns(&self.axes).abs()
    }

    /// Turn about coordinate `k`.
    #[inline]
    fn turn(&mut self, k: usize, angle: f64) {
        let (sin, cos) = angle.sin_cos();
        let (a, b) = [(1, 2), (2, 0), (0, 1)][k];
        let (x, y) = (self.axes[a], self.axes[b]);
        self.axes[a] = x * cos + y * sin;
        self.axes[b] = y * cos - x * sin;
    }

    fn pose(&self) -> Isometry3<f64> {
        let rotation = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&self.axes));
        Isometry3::from_parts(
            Translation3::from(self.origin),
            UnitQuaternion::from_rotation_matrix(&rotation),
        )
    }
}

/// Serial chain of links from a base link to a tip link.
///
/// Configurations are vectors with one entry per movable joint, base first.
/// Link poses are expressed in the base link frame, which is also the
/// planning frame.
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicChain {
    pub(crate) link_names: Vec<String>,
    pub(crate) segments: Vec<Segment>,
    pub(crate) joints: Vec<ChainJoint>,
    /// Collision geometry per chain link (index into `link_names`), in that
    /// link's frame, including the links that it carries.
    pub(crate) link_geometry: Vec<Vec<CollisionGeometry>>,
    /// Links that are not on the chain, with the chain link that carries them.
    pub(crate) carried: Vec<(String, usize)>,
    /// Per chain link, the names of those that `link_geometry` is from.
    pub(crate) shaped: Vec<Vec<String>>,
    /// The link of each shape in `link_geometry`.
    pub(crate) owners: Vec<Vec<String>>,
    /// Where joints that are not on the chain were put.
    pub(crate) others: Vec<(String, f64)>,
    pub(crate) tool_offset: Isometry3<f64>,
    pub(crate) load: Option<Load>,
}

impl KinematicChain {
    fn new(
        model: &RobotModel,
        base: &str,
        tip: &str,
        others: &[(&str, f64)],
    ) -> RoboticsResult<Self> {
        if let Some((name, _)) = others.iter().find(|(name, _)| model.joint(name).is_none()) {
            return Err(RoboticsError::InvalidParameter(format!(
                "unknown joint '{name}'"
            )));
        }
        if model.link(base).is_none() || model.link(tip).is_none() {
            return Err(RoboticsError::InvalidParameter(format!(
                "unknown link '{base}' or '{tip}'"
            )));
        }
        // Walk up from the tip to the base.
        let mut path = Vec::new();
        let mut cursor = tip.to_string();
        while cursor != base {
            let joint = model.parent_joint(&cursor).ok_or_else(|| {
                RoboticsError::InvalidParameter(format!("'{tip}' is not below '{base}'"))
            })?;
            path.push(joint);
            cursor = joint.parent.clone();
        }
        path.reverse();

        let mut link_names = vec![base.to_string()];
        let mut segments: Vec<Segment> = Vec::new();
        let mut joints = Vec::new();
        for joint in &path {
            let moves = match joint.joint_type {
                JointType::Fixed => false,
                JointType::Revolute | JointType::Continuous | JointType::Prismatic => true,
                other => {
                    return Err(RoboticsError::InvalidParameter(format!(
                        "joint '{}' of type {other:?} is not supported in a chain",
                        joint.name
                    )))
                }
            };
            if !moves || model.leader(joint).is_some() {
                continue;
            }
            let limits = joint.limits.unwrap_or(JointLimits {
                lower: -std::f64::consts::PI,
                upper: std::f64::consts::PI,
                velocity: 1.0,
                effort: 0.0,
            });
            let continuous = joint.joint_type == JointType::Continuous;
            let (lower, upper) = if continuous {
                (-std::f64::consts::PI, std::f64::consts::PI)
            } else {
                (limits.lower, limits.upper)
            };
            if lower.is_nan() || upper.is_nan() || lower > upper {
                return Err(RoboticsError::InvalidParameter(format!(
                    "joint '{}' has lower > upper",
                    joint.name
                )));
            }
            joints.push(ChainJoint {
                name: joint.name.clone(),
                prismatic: joint.joint_type == JointType::Prismatic,
                continuous,
                lower,
                upper,
                max_velocity: limits.velocity.abs().max(1e-6),
                max_acceleration: 2.0 * limits.velocity.abs().max(1e-6),
                max_jerk: f64::INFINITY,
            });
        }
        for joint in &path {
            let of = |name: &str| joints.iter().position(|j: &ChainJoint| j.name == name);
            let (mut index, mut follows) = (of(&joint.name), None);
            let mut origin = joint.origin;
            if let Some((leader, multiplier, offset)) = model.leader(joint) {
                index = of(&leader.name);
                if let Some(leads) = index.map(|k| &mut joints[k]) {
                    leads.led_by(joint, multiplier, offset);
                    follows = Some(Follows {
                        prismatic: joint.joint_type == JointType::Prismatic,
                        multiplier,
                        offset,
                    });
                } else {
                    // It stays where the leader is.
                    origin = model.fixed_transform(joint, others);
                }
            }
            let before = segments
                .last()
                .map_or_else(Matrix3::identity, |s| s.align.transpose());
            // Most axes are along a coordinate already.
            let k = joint.axis.iamax();
            let (along, align) = if joint.axis[k].abs() > 1.0 - 1e-15 {
                ((k, joint.axis[k].signum()), Matrix3::identity())
            } else {
                let turn = Rotation3::rotation_between(&Vector3::z(), &joint.axis);
                ((2, 1.0), turn.unwrap_or_default().into_inner())
            };
            let rotation = before * origin.rotation.to_rotation_matrix() * align;
            segments.push(Segment {
                origin,
                joint: index,
                follows,
                straight: rotation == Matrix3::identity(),
                fixed: Frame::from_parts(&rotation, before * origin.translation.vector),
                along,
                align,
            });
            link_names.push(joint.child.clone());
        }

        // Geometry of each chain link plus that of everything between it and
        // the other chain links.
        let mut link_geometry = Vec::with_capacity(link_names.len());
        let mut carried = Vec::new();
        let mut shaped = vec![Vec::new(); link_names.len()];
        let mut owners = vec![Vec::new(); link_names.len()];
        for (index, name) in link_names.iter().enumerate() {
            let mut geometry = Vec::new();
            let mut stack = vec![(name.as_str(), name.as_str(), Isometry3::identity())];
            while let Some((link, from, offset)) = stack.pop() {
                let collisions = model.link(link).map_or(&[][..], |l| &l.collisions);
                geometry.extend(collisions.iter().map(|c| CollisionGeometry {
                    origin: offset * c.origin,
                    geometry: c.geometry.clone(),
                }));
                owners[index].extend(collisions.iter().map(|_| link.to_string()));
                if link != name {
                    carried.push((link.to_string(), index));
                }
                if !collisions.is_empty() {
                    shaped[index].push(link.to_string());
                }
                for joint in &model.joints {
                    let (next, step) = if joint.parent == link {
                        (&joint.child, model.fixed_transform(joint, others))
                    } else if joint.child == link {
                        (
                            &joint.parent,
                            model.fixed_transform(joint, others).inverse(),
                        )
                    } else {
                        continue;
                    };
                    if next != from && !link_names.contains(next) {
                        stack.push((next, link, offset * step));
                    }
                }
            }
            link_geometry.push(geometry);
        }

        Ok(Self {
            link_names,
            segments,
            joints,
            link_geometry,
            carried,
            shaped,
            owners,
            others: others.iter().map(|&(n, v)| (n.to_string(), v)).collect(),
            tool_offset: Isometry3::identity(),
            load: None,
        })
    }

    /// Move some of the joints that are not on the chain, such as fingers. The
    /// others stay where they are, and so do limits and the tool offset.
    pub fn move_others(
        &mut self,
        model: &RobotModel,
        joints: &[(&str, f64)],
    ) -> RoboticsResult<()> {
        let on_chain = |name: &str| self.joints.iter().any(|j| j.name == name);
        if let Some((name, _)) = joints.iter().find(|(name, _)| on_chain(name)) {
            return Err(RoboticsError::InvalidParameter(format!(
                "joint '{name}' is on the chain"
            )));
        }
        let mut all = joints.to_vec();
        let kept = self.others.iter().map(|(n, v)| (n.as_str(), *v));
        all.extend(kept.filter(|(n, _)| joints.iter().all(|(m, _)| m != n)));
        let ends = (
            &self.link_names[0],
            &self.link_names[self.link_names.len() - 1],
        );
        let moved = Self::new(model, ends.0, ends.1, &all)?;
        if moved.link_names != self.link_names || moved.owners != self.owners {
            return Err(RoboticsError::InvalidParameter(
                "the chain is not from this robot".to_string(),
            ));
        }
        self.link_geometry = moved.link_geometry;
        self.others = moved.others;
        Ok(())
    }

    pub(crate) fn other_joints(&self) -> &[(String, f64)] {
        &self.others
    }

    /// Where [`RobotModel::chain_with`] and [`Self::move_others`] put a joint
    /// that is not on the chain.
    pub fn other_joint(&self, name: &str) -> Option<f64> {
        let joint = self.others.iter().find(|(n, _)| n == name);
        joint.map(|&(_, position)| position)
    }

    /// Name of the link of each shape in [`Self::link_geometry`].
    pub(crate) fn shape_owners(&self, index: usize) -> &[String] {
        &self.owners[index]
    }

    /// Add a fixed transform from the tip link to the tool centre point.
    pub fn with_tool_offset(mut self, offset: Isometry3<f64>) -> Self {
        self.tool_offset = offset;
        self
    }

    /// Override acceleration limits, one per joint \[rad/s^2 or m/s^2\].
    pub fn set_acceleration_limits(&mut self, limits: &[f64]) -> RoboticsResult<()> {
        if limits.len() != self.joints.len() || limits.iter().any(|&a| a.is_nan() || a <= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "need one positive acceleration limit per joint".to_string(),
            ));
        }
        for (joint, &a) in self.joints.iter_mut().zip(limits) {
            joint.max_acceleration = a;
        }
        Ok(())
    }

    /// Limit the jerk, one value per joint \[rad/s^3 or m/s^3\]: how fast
    /// accelerations may change. Infinity for no limit.
    pub fn set_jerk_limits(&mut self, limits: &[f64]) -> RoboticsResult<()> {
        if limits.len() != self.joints.len() || limits.iter().any(|&j| j.is_nan() || j <= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "need one positive jerk limit per joint".to_string(),
            ));
        }
        for (joint, &j) in self.joints.iter_mut().zip(limits) {
            joint.max_jerk = j;
        }
        Ok(())
    }

    /// Carry something that must neither slip nor spill, or nothing.
    pub fn set_load(&mut self, load: Option<Load>) -> RoboticsResult<()> {
        if let Some(load) = &load {
            load.validate()?;
        }
        self.load = load;
        Ok(())
    }

    pub fn load(&self) -> Option<&Load> {
        self.load.as_ref()
    }

    /// Override velocity limits, one per joint.
    pub fn set_velocity_limits(&mut self, limits: &[f64]) -> RoboticsResult<()> {
        if limits.len() != self.joints.len() || limits.iter().any(|&v| v.is_nan() || v <= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "need one positive velocity limit per joint".to_string(),
            ));
        }
        for (joint, &v) in self.joints.iter_mut().zip(limits) {
            joint.max_velocity = v;
        }
        Ok(())
    }

    pub fn dof(&self) -> usize {
        self.joints.len()
    }

    pub fn joints(&self) -> &[ChainJoint] {
        &self.joints
    }

    /// Chain link names, base first.
    pub fn link_names(&self) -> &[String] {
        &self.link_names
    }

    /// Index of the chain link of this name, or of the one that carries it.
    pub fn link_index(&self, name: &str) -> Option<usize> {
        let carried = || self.carried.iter().find(|(n, _)| n == name);
        let on_chain = self.link_names.iter().position(|n| n == name);
        on_chain.or_else(|| carried().map(|&(_, index)| index))
    }

    /// Names of the links whose shapes move with a chain link, its own first
    /// if it has one.
    pub fn shaped_links(&self, index: usize) -> &[String] {
        &self.shaped[index]
    }

    /// Collision geometry of chain link `index`, in that link's frame, with
    /// that of the links it carries.
    pub fn link_geometry(&self, index: usize) -> &[CollisionGeometry] {
        &self.link_geometry[index]
    }

    pub fn tool_offset(&self) -> &Isometry3<f64> {
        &self.tool_offset
    }

    /// Whether `q` is within the position limits.
    pub fn within_limits(&self, q: &[f64]) -> bool {
        q.len() == self.dof()
            && q.iter()
                .zip(&self.joints)
                .all(|(&v, j)| v >= j.lower - 1e-9 && v <= j.upper + 1e-9)
    }

    /// Clamp `q` into the position limits.
    pub fn clamp_to_limits(&self, q: &mut [f64]) {
        for (v, j) in q.iter_mut().zip(&self.joints) {
            *v = v.clamp(j.lower, j.upper);
        }
    }

    fn check_dof(&self, q: &[f64]) {
        assert_eq!(
            q.len(),
            self.dof(),
            "configuration has {} values for a {}-DOF chain",
            q.len(),
            self.dof()
        );
    }

    /// For each joint, an upper bound on how far any point within `extent`
    /// of the origin of chain link `link` moves per unit of joint motion,
    /// over all configurations within the limits. Zero for joints after
    /// the link.
    pub(crate) fn motion_levers(&self, link: usize, extent: f64) -> Vec<f64> {
        let mut levers = vec![0.0; self.joints.len()];
        // Farthest the point can be from the current joint's frame.
        let mut reach = extent;
        for segment in self.segments[..link].iter().rev() {
            if let Some(i) = segment.joint {
                let joint = &self.joints[i];
                let per = segment.follows.map_or(1.0, |f| f.multiplier.abs());
                if segment.is_prismatic(&self.joints) {
                    levers[i] += per;
                    let ends = [joint.lower, joint.upper].map(|q| segment.position(q).abs());
                    reach += ends[0].max(ends[1]);
                } else {
                    levers[i] += per * reach;
                }
            }
            reach += segment.origin.translation.vector.norm();
        }
        levers
    }

    /// A state drawn evenly from within the joint limits.
    pub fn random_state(&self, rng: &mut impl Rng) -> Vec<f64> {
        let draw = |j: &ChainJoint| {
            if j.lower < j.upper {
                rng.random_range(j.lower..=j.upper)
            } else {
                j.lower
            }
        };
        self.joints.iter().map(draw).collect()
    }

    /// Frame of every chain link, base first.
    pub(crate) fn frames(&self, q: &[f64], frames: &mut Vec<Frame>) {
        self.check_dof(q);
        frames.clear();
        let mut frame = Frame::new(&Isometry3::identity());
        frames.push(frame);
        for segment in &self.segments {
            frame.origin = frame.transform(&segment.fixed.origin);
            if !segment.straight {
                frame.axes = segment.fixed.axes.map(|axis| frame.rotate(&axis));
            }
            if let Some(i) = segment.joint {
                let (k, sign) = segment.along;
                let q = segment.position(q[i]);
                if segment.is_prismatic(&self.joints) {
                    frame.origin += frame.axes[k] * (sign * q);
                } else {
                    frame.turn(k, sign * q);
                }
            }
            frames.push(frame);
        }
    }

    /// A point given in the coordinates of a chain link, in those of its
    /// [`Frame`].
    pub(crate) fn in_frame(&self, link: usize, p: &Vector3<f64>) -> Vector3<f64> {
        match link.checked_sub(1) {
            Some(i) => self.segments[i].align.tr_mul(p),
            None => *p,
        }
    }

    /// The same for a pose.
    pub(crate) fn pose_in_frame(&self, link: usize, pose: &Isometry3<f64>) -> Frame {
        let pose = Frame::new(pose);
        Frame {
            axes: pose.axes.map(|axis| self.in_frame(link, &axis)),
            origin: self.in_frame(link, &pose.origin),
        }
    }

    /// Pose of the link of a frame.
    fn link_pose(&self, link: usize, frame: &Frame) -> Isometry3<f64> {
        match link.checked_sub(1).map(|i| &self.segments[i].align) {
            Some(align) if *align != Matrix3::identity() => {
                let back = align.transpose();
                Frame {
                    axes: [0, 1, 2].map(|k| frame.rotate(&back.column(k).into_owned())),
                    ..*frame
                }
                .pose()
            }
            _ => frame.pose(),
        }
    }

    /// Pose of the tool centre point for these frames.
    pub(crate) fn tool_pose(&self, frames: &[Frame]) -> Isometry3<f64> {
        let link = frames.len() - 1;
        self.link_pose(link, &frames[link]) * self.tool_offset
    }

    /// Columns of the [Jacobian](Self::jacobian) for these frames, with the
    /// tool centre point at `tip`.
    pub(crate) fn jacobian_columns(
        &self,
        frames: &[Frame],
        tip: Vector3<f64>,
        columns: &mut Vec<Vector6<f64>>,
    ) {
        columns.clear();
        columns.resize(self.dof(), Vector6::zeros());
        for (segment, frame) in self.segments.iter().zip(&frames[1..]) {
            let Some(joint) = segment.joint else {
                continue;
            };
            let per = segment.follows.map_or(1.0, |f| f.multiplier);
            let axis = frame.axes[segment.along.0] * (segment.along.1 * per);
            columns[joint] += if segment.is_prismatic(&self.joints) {
                Vector6::new(axis.x, axis.y, axis.z, 0.0, 0.0, 0.0)
            } else {
                let v = axis.cross(&(tip - frame.origin));
                Vector6::new(v.x, v.y, v.z, axis.x, axis.y, axis.z)
            };
        }
    }

    /// Pose of every chain link in the base frame, base first.
    pub fn link_poses(&self, q: &[f64]) -> Vec<Isometry3<f64>> {
        let mut frames = Vec::with_capacity(self.link_names.len());
        self.frames(q, &mut frames);
        let each = frames.iter().enumerate();
        each.map(|(link, frame)| self.link_pose(link, frame))
            .collect()
    }

    /// Pose of the tool centre point in the base frame.
    pub fn forward_kinematics(&self, q: &[f64]) -> Isometry3<f64> {
        let mut frames = Vec::with_capacity(self.link_names.len());
        self.frames(q, &mut frames);
        self.tool_pose(&frames)
    }

    /// The linear part of the [Jacobian](Self::jacobian) for a point in the
    /// tool frame.
    pub(crate) fn jacobian_at(&self, q: &[f64], at: &Vector3<f64>) -> Matrix3xX<f64> {
        let mut frames = Vec::with_capacity(self.link_names.len());
        self.frames(q, &mut frames);
        let tip = (self.tool_pose(&frames) * nalgebra::Point3::from(*at)).coords;
        let mut jacobian = Matrix3xX::zeros(self.dof());
        let mut columns = Vec::new();
        self.jacobian_columns(&frames, tip, &mut columns);
        for (i, column) in columns.iter().enumerate() {
            jacobian.set_column(i, &column.fixed_rows::<3>(0));
        }
        jacobian
    }

    /// Geometric Jacobian of the tool centre point in the base frame: rows
    /// are linear velocity (x, y, z) then angular velocity (x, y, z).
    pub fn jacobian(&self, q: &[f64]) -> Matrix6xX<f64> {
        let mut frames = Vec::with_capacity(self.link_names.len());
        self.frames(q, &mut frames);
        let tip = self.tool_pose(&frames).translation.vector;
        let mut jacobian = Matrix6xX::zeros(self.dof());
        let mut columns = Vec::new();
        self.jacobian_columns(&frames, tip, &mut columns);
        for (i, column) in columns.iter().enumerate() {
            jacobian.set_column(i, column);
        }
        jacobian
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    /// Planar 2R arm (link lengths 1 and 0.5) on a fixed base plate.
    pub(crate) const PLANAR_2R: &str = r#"
<robot name="planar_2r">
  <link name="world"/>
  <link name="base"><collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision></link>
  <link name="l1"><collision><origin xyz="0.5 0 0"/><geometry><sphere radius="0.05"/></geometry></collision></link>
  <link name="l2"/>
  <link name="tool"/>
  <joint name="mount" type="fixed"><parent link="world"/><child link="base"/></joint>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="2" effort="10"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="2" effort="10"/></joint>
  <joint name="tip" type="fixed"><parent link="l2"/><child link="tool"/><origin xyz="0.5 0 0"/></joint>
</robot>"#;

    #[test]
    fn parses_urdf() {
        let model = RobotModel::from_urdf_str(PLANAR_2R).unwrap();
        assert_eq!(model.name, "planar_2r");
        assert_eq!(model.root_link(), "world");
        assert_eq!(model.links.len(), 5);
        assert_eq!(model.joints.len(), 4);
        let j2 = model.joint("j2").unwrap();
        assert_eq!(j2.joint_type, JointType::Revolute);
        assert!((j2.origin.translation.x - 1.0).abs() < 1e-12);
        assert_eq!(j2.limits.unwrap().velocity, 2.0);
    }

    #[test]
    fn rejects_bad_urdf() {
        assert!(RobotModel::from_urdf_str("<robot>").is_err());
        assert!(RobotModel::from_urdf_str("<notrobot/>").is_err());
        let two_roots = r#"<robot name="x"><link name="a"/><link name="b"/></robot>"#;
        assert!(RobotModel::from_urdf_str(two_roots).is_err());
        let no_limit = r#"<robot name="x"><link name="a"/><link name="b"/>
            <joint name="j" type="revolute"><parent link="a"/><child link="b"/></joint></robot>"#;
        assert!(RobotModel::from_urdf_str(no_limit).is_err());
    }

    #[test]
    fn forward_kinematics_of_planar_arm() {
        let model = RobotModel::from_urdf_str(PLANAR_2R).unwrap();
        let chain = model.chain("world", "tool").unwrap();
        assert_eq!(chain.dof(), 2);
        let p = chain.forward_kinematics(&[0.0, 0.0]).translation.vector;
        assert!((p - Vector3::new(1.5, 0.0, 0.0)).norm() < 1e-12);
        let p = chain
            .forward_kinematics(&[FRAC_PI_2, -FRAC_PI_2])
            .translation
            .vector;
        assert!((p - Vector3::new(0.5, 1.0, 0.0)).norm() < 1e-12);
        let poses = chain.link_poses(&[FRAC_PI_2, 0.0]);
        assert_eq!(poses.len(), chain.link_names().len());
        assert!((poses[3].translation.vector - Vector3::new(0.0, 1.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn fixed_children_merge_geometry() {
        let model = RobotModel::from_urdf_str(PLANAR_2R).unwrap();
        let chain = model.chain("base", "l2").unwrap();
        assert_eq!(chain.link_names(), &["base", "l1", "l2"]);
        assert_eq!(chain.link_geometry(0).len(), 1);
        assert_eq!(chain.link_geometry(1).len(), 1);
    }

    #[test]
    fn frames_follow_axes_of_any_direction() {
        let axes = [
            "0 0 1",
            "0 -1 0",
            "0.6 0 0.8",
            "0 0 -1",
            "-0.48 0.6 -0.64",
            "1 0 0",
        ];
        let mut urdf = String::from("<robot name='r'><link name='l0'/>");
        for (k, axis) in axes.iter().enumerate() {
            let kind = if k == 2 || k == 3 {
                "prismatic"
            } else {
                "revolute"
            };
            urdf += &format!(
                "<link name='l{0}'/><joint name='j{0}' type='{kind}'><parent link='l{k}'/>\
                 <child link='l{0}'/><origin xyz='0.1 {k} 0.3' rpy='0.{k} -0.2 {k}'/>\
                 <axis xyz='{axis}'/><limit lower='-2' upper='2' velocity='1' effort='1'/></joint>",
                k + 1
            );
        }
        let model = RobotModel::from_urdf_str(&(urdf + "</robot>")).unwrap();
        let chain = model.chain("l0", "l6").unwrap();
        let offset = Isometry3::new(Vector3::new(0.1, 0.2, 0.3), Vector3::new(0.3, 0.2, 0.1));
        let chain = chain.with_tool_offset(offset);
        let q = [0.3, -1.1, 0.7, -0.4, 1.9, 0.8];
        let mut pose = Isometry3::identity();
        for (k, found) in chain.link_poses(&q).iter().enumerate() {
            if k > 0 {
                let joint = model.joint(&format!("j{k}")).unwrap();
                let by = joint.axis.into_inner() * q[k - 1];
                let moved = match joint.joint_type {
                    JointType::Prismatic => Isometry3::new(by, Vector3::zeros()),
                    _ => Isometry3::new(Vector3::zeros(), by),
                };
                pose = pose * joint.origin * moved;
            }
            assert!((found.to_homogeneous() - pose.to_homogeneous()).norm() < 1e-13);
        }
        let tool = chain.forward_kinematics(&q);
        assert!((tool.to_homogeneous() - (pose * offset).to_homogeneous()).norm() < 1e-13);
        let jacobian = chain.jacobian(&q);
        for k in 0..6 {
            let mut moved = q;
            moved[k] += 1e-6;
            let change = crate::ik::pose_error(&tool, &chain.forward_kinematics(&moved)) / 1e-6;
            assert!((change - jacobian.column(k)).norm() < 1e-4, "joint {k}");
        }
    }

    #[test]
    fn jacobian_matches_finite_differences() {
        let model = RobotModel::from_urdf_str(PLANAR_2R).unwrap();
        let chain = model.chain("world", "tool").unwrap();
        let q = [0.3, -0.7];
        let jacobian = chain.jacobian(&q);
        let h = 1e-6;
        for i in 0..2 {
            let mut qp = q;
            qp[i] += h;
            let mut qm = q;
            qm[i] -= h;
            let dp = (chain.forward_kinematics(&qp).translation.vector
                - chain.forward_kinematics(&qm).translation.vector)
                / (2.0 * h);
            for r in 0..3 {
                assert!((jacobian[(r, i)] - dp[r]).abs() < 1e-6);
            }
            assert!((jacobian[(5, i)] - 1.0).abs() < 1e-12);
        }
    }

    /// An arm on a column, with a hand of two fingers and a camera mast.
    pub(crate) const WITH_HAND: &str = r#"
<robot name="with_hand">
  <link name="column"><collision><geometry><box size="0.1 0.1 0.6"/></geometry></collision></link>
  <link name="base"/>
  <link name="mast"><collision><geometry><mesh filename="package://parts/angle.stl" scale="1 1 2"/></geometry></collision></link>
  <link name="arm"><collision><origin xyz="0.3 0 0"/><geometry><box size="0.4 0.05 0.05"/></geometry></collision></link>
  <link name="hand"/>
  <link name="left"><collision><geometry><box size="0.1 0.01 0.02"/></geometry></collision></link>
  <link name="right"><collision><geometry><box size="0.1 0.01 0.02"/></geometry></collision></link>
  <joint name="mount" type="fixed"><parent link="column"/><child link="base"/><origin xyz="0 0 0.4"/><axis xyz="0 0 0"/></joint>
  <joint name="mast_joint" type="revolute"><parent link="base"/><child link="mast"/>
    <origin xyz="-0.5 0 0"/><axis xyz="0 0 1"/><limit lower="1" upper="3" velocity="1" effort="1"/></joint>
  <joint name="turn" type="revolute"><parent link="base"/><child link="arm"/>
    <axis xyz="0 1 0"/><limit lower="-3" upper="3" velocity="2" effort="10"/></joint>
  <joint name="wrist" type="fixed"><parent link="arm"/><child link="hand"/><origin xyz="0.6 0 0"/></joint>
  <joint name="open" type="prismatic"><parent link="hand"/><child link="left"/>
    <axis xyz="0 1 0"/><limit lower="0" upper="0.04" velocity="1" effort="1"/></joint>
  <joint name="open_too" type="prismatic"><parent link="hand"/><child link="right"/>
    <axis xyz="0 -1 0"/><limit lower="0" upper="0.04" velocity="1" effort="1"/><mimic joint="open"/></joint>
</robot>"#;

    /// A hinge that turns another one back twice and pushes a slide out.
    pub(crate) const LINKAGE: &str = r#"
<robot name="linkage"><link name="base"/><link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="slide" type="prismatic"><parent link="base"/><child link="a"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="0.3" velocity="0.2" effort="1"/><mimic joint="turn" multiplier="0.1" offset="0.1"/></joint>
  <joint name="turn" type="revolute"><parent link="a"/><child link="b"/><origin xyz="0.2 0 0"/>
    <axis xyz="0 1 0"/><limit lower="-3" upper="3" velocity="4" effort="1"/></joint>
  <joint name="back" type="revolute"><parent link="b"/><child link="c"/><origin xyz="0.5 0 0"/>
    <axis xyz="0 1 0"/><limit lower="-3" upper="3" velocity="4" effort="1"/><mimic joint="turn" multiplier="-2"/></joint>
  <joint name="wrist" type="continuous"><parent link="c"/><child link="d"/><origin xyz="0.3 0.1 0"/><axis xyz="1 0 0"/></joint>
</robot>"#;

    #[test]
    fn joints_on_the_chain_follow_others() {
        let model = RobotModel::from_urdf_str(LINKAGE).unwrap();
        let chain = model.chain("base", "d").unwrap();
        let names: Vec<&str> = chain.joints().iter().map(|j| j.name.as_str()).collect();
        assert_eq!(names, ["turn", "wrist"]);
        // The slide allows -1 to 2 rad and 2 rad/s, the way back 1.5 and 2.
        let turn = &chain.joints()[0];
        assert!((turn.lower + 1.0).abs() < 1e-12 && (turn.upper - 1.5).abs() < 1e-12);
        assert!((turn.max_velocity - 2.0).abs() < 1e-12);

        let q = [0.4f64, 0.7];
        let tip = chain.forward_kinematics(&q);
        let (sin, cos) = q[0].sin_cos();
        // Up 0.14 m, 0.5 m along the first bar, 0.3 m along the second.
        let x = 0.2 + 0.5 * cos + 0.3 * cos;
        let z = 0.14 - 0.5 * sin + 0.3 * sin;
        assert!((tip.translation.vector - Vector3::new(x, 0.1, z)).norm() < 1e-12);

        let jacobian = chain.jacobian(&q);
        for k in 0..2 {
            let mut moved = q;
            moved[k] += 1e-6;
            let after = chain.forward_kinematics(&moved);
            let v = (after.translation.vector - tip.translation.vector) / 1e-6;
            let w = (after.rotation * tip.rotation.inverse()).scaled_axis() / 1e-6;
            let column = jacobian.column(k);
            assert!((column.fixed_rows::<3>(0) - v).norm() < 1e-5);
            assert!((column.fixed_rows::<3>(3) - w).norm() < 1e-5);
        }

        // No point moves further than the levers say.
        let levers = chain.motion_levers(4, 0.0);
        let mut rng: rand::rngs::StdRng = rand::SeedableRng::seed_from_u64(1);
        for _ in 0..1000 {
            let q = chain.random_state(&mut rng);
            let v = chain.jacobian(&q).column(0).fixed_rows::<3>(0).norm();
            assert!(v <= levers[0]);
        }

        // Without its leader on the chain, a joint stays where that one is.
        let model = RobotModel::from_urdf_str(LINKAGE).unwrap();
        let end = model.chain_with("b", "d", &[("turn", 0.3)]).unwrap();
        assert_eq!(end.dof(), 1);
        let turned = end.forward_kinematics(&[0.0]).rotation.scaled_axis();
        assert!((turned.y + 0.6).abs() < 1e-12);
    }

    #[test]
    fn a_chain_carries_the_rest_of_the_robot() {
        let model = RobotModel::from_urdf_str(WITH_HAND).unwrap();
        let chain = model.chain_with("base", "hand", &[("open", 0.03)]).unwrap();
        assert_eq!(chain.link_names(), ["base", "arm", "hand"]);
        assert_eq!(chain.link_index("column"), Some(0));
        assert_eq!(chain.link_index("left"), Some(2));
        assert_eq!(chain.link_index("nobody"), None);
        let names = chain.shaped_links(2);
        assert!(names.len() == 2 && names.contains(&"right".to_string()));
        let fingers: Vec<f64> = chain
            .link_geometry(2)
            .iter()
            .map(|g| g.origin.translation.y)
            .collect();
        assert!(fingers.contains(&0.03) && fingers.contains(&-0.03));
        let column = chain.link_geometry(0);
        assert!(column.iter().any(|g| g.origin.translation.z == -0.4));
        // As near to zero as the limits of the joint allow.
        let turned = column.iter().map(|g| g.origin.rotation.angle());
        assert!((turned.fold(0.0, f64::max) - 1.0).abs() < 1e-12);
        assert!(model.chain_with("base", "hand", &[("shut", 0.0)]).is_err());
    }

    #[test]
    fn reads_the_meshes_of_a_file() {
        let folder = std::env::temp_dir().join(format!("rr_mesh_{}", std::process::id()));
        std::fs::create_dir_all(folder.join("share/parts")).unwrap();
        let mut text = String::from("solid angle\n");
        for corner in crate::mesh::tests::angle().triangles().iter().flatten() {
            text += &format!("vertex {} {} {}\n", corner.x, corner.y, corner.z);
        }
        std::fs::write(folder.join("robot.urdf"), WITH_HAND).unwrap();
        let nothing = RobotModel::from_urdf_file(folder.join("robot.urdf"), &[&folder]);
        std::fs::write(folder.join("share/parts/angle.stl"), text).unwrap();
        let packages = [folder.join("other"), folder.join("share")];
        let model = RobotModel::from_urdf_file(folder.join("robot.urdf"), &packages);
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(nothing.unwrap_err().to_string().contains("angle.stl"));
        let model = model.unwrap();
        assert!(model.unread_meshes().is_empty());
        let Geometry::Mesh {
            mesh: Some(mesh), ..
        } = &model.link("mast").unwrap().collisions[0].geometry
        else {
            panic!("no mesh");
        };
        let top = mesh.triangles().iter().flatten().map(|p| p.z);
        assert!((top.fold(0.0, f64::max) - 0.8).abs() < 1e-6);
        let unread = RobotModel::from_urdf_str(WITH_HAND).unwrap();
        assert_eq!(unread.unread_meshes(), ["package://parts/angle.stl"]);
    }
}
