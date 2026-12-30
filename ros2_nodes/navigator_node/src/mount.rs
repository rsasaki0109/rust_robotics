//! Where the laser is on the robot, from the fixed transforms that
//! `robot_state_publisher` or `static_transform_publisher` send.

use std::collections::HashMap;

use rust_robotics::core::Pose2D;

/// A laser that is tilted by more than this does not see a level plane \[rad\].
const LEVEL: f64 = 0.1;

/// The laser on the robot, seen from above.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mount {
    pub pose: Pose2D,
    /// It hangs upside down, so that its angles count the other way.
    pub flipped: bool,
    pub tilted: bool,
}

impl Mount {
    pub fn new(pose: Pose2D, flipped: bool) -> Self {
        Self {
            pose,
            flipped,
            tilted: false,
        }
    }
}

/// Rotation, by rows, and translation.
#[derive(Debug, Clone, Copy)]
struct Transform([[f64; 3]; 3], [f64; 3]);

impl Transform {
    const IDENTITY: Self = Self(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        [0.0; 3],
    );

    /// `None` if it is not a transform.
    fn new([x, y, z, w]: [f64; 4], at: [f64; 3]) -> Option<Self> {
        let norm = (x * x + y * y + z * z + w * w).sqrt();
        if !(norm > 0.5 && norm.is_finite() && at.iter().all(|v| v.is_finite())) {
            return None;
        }
        let [x, y, z, w] = [x, y, z, w].map(|v| v / norm);
        let rotation = [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ];
        Some(Self(rotation, at))
    }

    fn turn(&self, v: [f64; 3]) -> [f64; 3] {
        self.0.map(|r| r[0] * v[0] + r[1] * v[1] + r[2] * v[2])
    }

    /// First `other`, then this.
    fn after(&self, other: &Self) -> Self {
        let columns = [0, 1, 2].map(|c| self.turn(other.0.map(|row| row[c])));
        let at = self.turn(other.1);
        Self(
            [0, 1, 2].map(|r| columns.map(|c| c[r])),
            [0, 1, 2].map(|i| at[i] + self.1[i]),
        )
    }

    fn inverse(&self) -> Self {
        let turned = [0, 1, 2].map(|c| self.0.map(|row| row[c]));
        let back = Self(turned, [0.0; 3]);
        Self(turned, back.turn(self.1).map(|v| -v))
    }
}

/// All fixed transforms: child, its parent, and the child in the parent.
#[derive(Debug, Default)]
pub struct Frames(HashMap<String, (String, Transform)>);

fn plain(name: &str) -> &str {
    name.trim_start_matches('/')
}

impl Frames {
    pub fn add(&mut self, parent: &str, child: &str, rotation: [f64; 4], at: [f64; 3]) {
        if let Some(t) = Transform::new(rotation, at) {
            let (parent, child) = (plain(parent).to_string(), plain(child).to_string());
            self.0.insert(child, (parent, t));
        }
    }

    /// The topmost frame above, and `frame` in it.
    fn root(&self, frame: &str) -> (String, Transform) {
        let (mut name, mut at) = (plain(frame).to_string(), Transform::IDENTITY);
        // No more steps than there are frames, should they go in a circle.
        for _ in 0..self.0.len() {
            let Some((parent, t)) = self.0.get(&name) else {
                break;
            };
            at = t.after(&at);
            name = parent.clone();
        }
        (name, at)
    }

    /// The laser on the robot, `None` if nothing fixed connects the two.
    pub fn mount(&self, robot: &str, laser: &str) -> Option<Mount> {
        let ((a, robot), (b, laser)) = (self.root(robot), self.root(laser));
        if a != b {
            return None;
        }
        let Transform(r, at) = robot.inverse().after(&laser);
        Some(Mount {
            pose: Pose2D::new(at[0], at[1], r[1][0].atan2(r[0][0])),
            flipped: r[2][2] < 0.0,
            tilted: r[2][2].abs() < LEVEL.cos(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    /// Quaternion of roll, then yaw.
    fn turned(roll: f64, yaw: f64) -> [f64; 4] {
        let ((sr, cr), (sy, cy)) = ((0.5 * roll).sin_cos(), (0.5 * yaw).sin_cos());
        [sr * cy, sr * sy, cr * sy, cr * cy]
    }

    fn near(m: Mount, (x, y, yaw): (f64, f64, f64)) {
        let p = m.pose;
        let off =
            (p.x - x).hypot(p.y - y) + rust_robotics::core::normalize_angle(p.yaw - yaw).abs();
        assert!(off < 1e-9, "{m:?}");
    }

    #[test]
    fn laser_of_a_turtlebot4() {
        let mut frames = Frames::default();
        frames.add(
            "base_link",
            "shell_link",
            turned(0.0, 0.0),
            [0.0, 0.0, 0.09],
        );
        frames.add(
            "shell_link",
            "rplidar_link",
            turned(0.0, FRAC_PI_2),
            [-0.04, 0.0, 0.1],
        );
        let mount = frames.mount("base_link", "/rplidar_link").unwrap();
        near(mount, (-0.04, 0.0, FRAC_PI_2));
        assert!(!mount.flipped && !mount.tilted);
        assert_eq!(frames.mount("odom", "rplidar_link"), None);
        near(
            frames.mount("base_link", "base_link").unwrap(),
            (0.0, 0.0, 0.0),
        );
        near(
            frames.mount("anything", "anything").unwrap(),
            (0.0, 0.0, 0.0),
        );
    }

    #[test]
    fn robot_below_its_parent_and_laser_upside_down() {
        let mut frames = Frames::default();
        frames.add(
            "base_link",
            "base_footprint",
            turned(0.0, FRAC_PI_2),
            [1.0, 0.0, -0.1],
        );
        frames.add("base_link", "laser", turned(PI, FRAC_PI_2), [1.0, 0.5, 0.2]);
        let mount = frames.mount("base_footprint", "laser").unwrap();
        near(mount, (0.5, 0.0, 0.0));
        assert!(mount.flipped && !mount.tilted);
        frames.add("base_link", "laser", turned(0.3, 0.0), [0.0; 3]);
        assert!(frames.mount("base_footprint", "laser").unwrap().tilted);
    }

    #[test]
    fn circles_come_to_an_end() {
        let mut frames = Frames::default();
        frames.add("a", "b", turned(0.0, 0.0), [0.0; 3]);
        frames.add("b", "a", turned(0.0, 0.0), [0.0; 3]);
        assert!(frames.mount("a", "laser").is_none());
    }
}
