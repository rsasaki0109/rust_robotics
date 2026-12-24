//! Robot description from URDF and kinematic chains over it.

use std::collections::HashMap;

use nalgebra::{Isometry3, Matrix6xX, Translation3, Unit, UnitQuaternion, Vector3};
use rand::Rng;
use rust_robotics_core::{RoboticsError, RoboticsResult};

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
    /// Meshes are kept for reference but not used for collision checking.
    Mesh {
        filename: String,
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
        let doc = roxmltree::Document::parse(urdf)
            .map_err(|e| RoboticsError::InvalidParameter(format!("invalid URDF XML: {e}")))?;
        let robot = doc.root_element();
        if !robot.has_tag_name("robot") {
            return Err(RoboticsError::InvalidParameter(
                "URDF root element must be <robot>".to_string(),
            ));
        }
        let name = robot.attribute("name").unwrap_or_default().to_string();

        let mut links = Vec::new();
        for link in robot.children().filter(|n| n.has_tag_name("link")) {
            let link_name = link
                .attribute("name")
                .ok_or_else(|| RoboticsError::InvalidParameter("<link> without name".into()))?;
            let mut collisions = Vec::new();
            for collision in link.children().filter(|n| n.has_tag_name("collision")) {
                if let Some(geometry) = parse_geometry(collision)? {
                    collisions.push(CollisionGeometry {
                        origin: parse_origin(collision)?,
                        geometry,
                    });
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
            let axis = Unit::try_new(Vector3::new(ax, ay, az), 1e-12).ok_or_else(|| {
                RoboticsError::InvalidParameter(format!("joint '{joint_name}' has a zero axis"))
            })?;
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
            joints.push(Joint {
                name: joint_name.to_string(),
                joint_type,
                parent: link_attr("parent")?,
                child: link_attr("child")?,
                origin: parse_origin(joint)?,
                axis,
                limits,
            });
        }

        let model = Self {
            name,
            links,
            joints,
        };
        model.validate_tree()?;
        Ok(model)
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
    pub fn chain(&self, base: &str, tip: &str) -> RoboticsResult<KinematicChain> {
        KinematicChain::new(self, base, tip)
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
}

#[derive(Debug, Clone, PartialEq)]
struct Segment {
    origin: Isometry3<f64>,
    axis: Unit<Vector3<f64>>,
    /// Index into `joints`, or `None` for a fixed joint.
    joint: Option<usize>,
}

/// Serial chain of links from a base link to a tip link.
///
/// Configurations are vectors with one entry per movable joint, base first.
/// Link poses are expressed in the base link frame, which is also the
/// planning frame.
#[derive(Debug, Clone, PartialEq)]
pub struct KinematicChain {
    link_names: Vec<String>,
    segments: Vec<Segment>,
    joints: Vec<ChainJoint>,
    /// Collision geometry per chain link (index into `link_names`), in that
    /// link's frame, including links attached to it by fixed joints.
    link_geometry: Vec<Vec<CollisionGeometry>>,
    tool_offset: Isometry3<f64>,
}

impl KinematicChain {
    fn new(model: &RobotModel, base: &str, tip: &str) -> RoboticsResult<Self> {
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
        let mut segments = Vec::new();
        let mut joints = Vec::new();
        for joint in &path {
            let index = match joint.joint_type {
                JointType::Fixed => None,
                JointType::Revolute | JointType::Continuous | JointType::Prismatic => {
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
                    });
                    Some(joints.len() - 1)
                }
                other => {
                    return Err(RoboticsError::InvalidParameter(format!(
                        "joint '{}' of type {other:?} is not supported in a chain",
                        joint.name
                    )))
                }
            };
            segments.push(Segment {
                origin: joint.origin,
                axis: joint.axis,
                joint: index,
            });
            link_names.push(joint.child.clone());
        }

        // Geometry of each chain link plus everything fixed to it that is not
        // itself on the chain.
        let mut link_geometry = Vec::with_capacity(link_names.len());
        for name in &link_names {
            let mut geometry = Vec::new();
            let mut stack = vec![(name.clone(), Isometry3::identity())];
            while let Some((link, offset)) = stack.pop() {
                if let Some(l) = model.link(&link) {
                    geometry.extend(l.collisions.iter().map(|c| CollisionGeometry {
                        origin: offset * c.origin,
                        geometry: c.geometry.clone(),
                    }));
                }
                for child in model.joints.iter().filter(|j| j.parent == link) {
                    if child.joint_type == JointType::Fixed && !link_names.contains(&child.child) {
                        stack.push((child.child.clone(), offset * child.origin));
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
            tool_offset: Isometry3::identity(),
        })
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

    /// Collision geometry of chain link `index`, in that link's frame.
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

    fn joint_motion(&self, segment: &Segment, q: &[f64]) -> Isometry3<f64> {
        let Some(i) = segment.joint else {
            return Isometry3::identity();
        };
        if self.joints[i].prismatic {
            Isometry3::from_parts(
                Translation3::from(segment.axis.into_inner() * q[i]),
                UnitQuaternion::identity(),
            )
        } else {
            Isometry3::from_parts(
                Translation3::identity(),
                UnitQuaternion::from_axis_angle(&segment.axis, q[i]),
            )
        }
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
                if joint.prismatic {
                    levers[i] = 1.0;
                    reach += joint.lower.abs().max(joint.upper.abs());
                } else {
                    levers[i] = reach;
                }
            }
            reach += segment.origin.translation.vector.norm();
        }
        levers
    }

    /// A state drawn evenly from within the joint limits.
    pub(crate) fn random_state(&self, rng: &mut impl Rng) -> Vec<f64> {
        let draw = |j: &ChainJoint| {
            if j.lower < j.upper {
                rng.random_range(j.lower..=j.upper)
            } else {
                j.lower
            }
        };
        self.joints.iter().map(draw).collect()
    }

    /// Pose of every chain link in the base frame, base first.
    pub fn link_poses(&self, q: &[f64]) -> Vec<Isometry3<f64>> {
        self.check_dof(q);
        let mut poses = Vec::with_capacity(self.link_names.len());
        let mut pose = Isometry3::identity();
        poses.push(pose);
        for segment in &self.segments {
            pose = pose * segment.origin * self.joint_motion(segment, q);
            poses.push(pose);
        }
        poses
    }

    /// Pose of the tool centre point in the base frame.
    pub fn forward_kinematics(&self, q: &[f64]) -> Isometry3<f64> {
        self.check_dof(q);
        let mut pose = Isometry3::identity();
        for segment in &self.segments {
            pose = pose * segment.origin * self.joint_motion(segment, q);
        }
        pose * self.tool_offset
    }

    /// Geometric Jacobian of the tool centre point in the base frame: rows
    /// are linear velocity (x, y, z) then angular velocity (x, y, z).
    pub fn jacobian(&self, q: &[f64]) -> Matrix6xX<f64> {
        self.check_dof(q);
        let mut jacobian = Matrix6xX::zeros(self.dof());
        let mut frames = Vec::with_capacity(self.dof());
        let mut pose = Isometry3::identity();
        for segment in &self.segments {
            let joint_frame = pose * segment.origin;
            if let Some(i) = segment.joint {
                frames.push((i, joint_frame));
            }
            pose = joint_frame * self.joint_motion(segment, q);
        }
        let tip = (pose * self.tool_offset).translation.vector;
        for (segment, (i, frame)) in self
            .segments
            .iter()
            .filter(|s| s.joint.is_some())
            .zip(frames)
        {
            let axis = frame.rotation * segment.axis.into_inner();
            if self.joints[i].prismatic {
                jacobian.fixed_view_mut::<3, 1>(0, i).copy_from(&axis);
            } else {
                let lever = tip - frame.translation.vector;
                jacobian
                    .fixed_view_mut::<3, 1>(0, i)
                    .copy_from(&axis.cross(&lever));
                jacobian.fixed_view_mut::<3, 1>(3, i).copy_from(&axis);
            }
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
}
