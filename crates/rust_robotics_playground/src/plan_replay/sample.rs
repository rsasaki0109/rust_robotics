//! Plans that fail, each for another reason.

use std::f64::consts::PI;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::explain::{ExplainConfig, Goal};
use rust_robotics::manipulation::planner::RrtConnectConfig;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::{PlanRecord, PlanningScene, RobotModel, Shape, WorldObject};
use rust_robotics_core::RoboticsResult;

const HOME: [f64; 6] = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sample {
    Table,
    Far,
    Millimetres,
    Turned,
    Limit,
    Wall,
    Floor,
}

impl Sample {
    pub const ALL: [Self; 7] = [
        Self::Table,
        Self::Far,
        Self::Millimetres,
        Self::Turned,
        Self::Limit,
        Self::Wall,
        Self::Floor,
    ];

    pub fn slug(self) -> &'static str {
        match self {
            Self::Table => "table",
            Self::Far => "far",
            Self::Millimetres => "mm",
            Self::Turned => "turned",
            Self::Limit => "limit",
            Self::Wall => "wall",
            Self::Floor => "floor",
        }
    }

    pub fn from_slug(slug: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|s| s.slug() == slug)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Table => "Goal in the table",
            Self::Far => "Too far away",
            Self::Millimetres => "Millimetres",
            Self::Turned => "Tool turned wrong",
            Self::Limit => "Joint beyond its limit",
            Self::Wall => "Walled in",
            Self::Floor => "Standing on a floor",
        }
    }

    pub fn record(self) -> RoboticsResult<PlanRecord> {
        let model = RobotModel::from_urdf_str(ARM6_URDF)?;
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
        let mut add = |name: &str, half: [f64; 3], pose: Isometry3<f64>| {
            let half_extents = half.into();
            scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, pose));
        };
        let at = Isometry3::translation;
        add("table", [0.2, 0.6, 0.1], at(0.55, 0.0, 0.1));
        if self == Self::Wall {
            let turn = Isometry3::rotation(Vector3::z() * 0.6);
            add("wall", [0.42, 0.005, 0.47], turn * at(0.52, 0.0, 0.47));
            add("lid", [0.95, 0.95, 0.01], at(0.0, 0.0, 0.95));
        }
        if self == Self::Floor {
            // As it is measured: the base stands right on it.
            add("floor", [0.9, 0.9, 0.02], at(0.0, 0.0, -0.02));
        }
        scene.generate_collision_matrix(2_000, 0.95, 1);
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
        let down = |x: f64, y: f64, z: f64| Isometry3::from_parts([x, y, z].into(), turn);
        let mut start = HOME;
        let mut config = ExplainConfig::default();
        let goal = match self {
            Self::Table => down(0.45, 0.25, 0.17),
            Self::Far => down(1.4, 0.2, 0.5),
            Self::Millimetres => down(450.0, 250.0, 300.0),
            Self::Turned => down(0.5, 0.0, 0.3),
            Self::Limit => {
                start[2] = 2.7;
                down(0.45, 0.25, 0.3)
            }
            Self::Floor => down(0.45, 0.25, 0.3),
            Self::Wall => {
                config.rrt = RrtConnectConfig {
                    max_iterations: 300,
                    ..config.rrt
                };
                let mut goal = HOME;
                goal[0] = 1.2;
                return Ok(PlanRecord::new(&scene, &start, Goal::Joints(&goal), config));
            }
        };
        Ok(PlanRecord::new(&scene, &start, Goal::Tool(&goal), config))
    }
}
