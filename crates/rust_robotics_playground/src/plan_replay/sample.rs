//! Plans and tasks that fail, each for another reason.

use std::f64::consts::PI;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::constrained::ToolConstraint;
use rust_robotics::manipulation::explain::{ExplainConfig, Goal};
use rust_robotics::manipulation::planner::RrtConnectConfig;
use rust_robotics::manipulation::sample_robots::{arm6_with_fingers, ARM6_URDF};
use rust_robotics::manipulation::{
    box_grasps, pick, put, Gripper, PlanRecord, PlanningScene, RobotModel, Shape, Step, Target,
    Task, TaskConfig, TaskRecord, WorldObject,
};
use rust_robotics_core::RoboticsResult;

use super::case::Record;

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
    Cup,
    Low,
    Closed,
    Shelf,
    Taken,
    Hemmed,
    Away,
}

impl Sample {
    pub const PLANS: [Self; 9] = [
        Self::Table,
        Self::Far,
        Self::Millimetres,
        Self::Turned,
        Self::Limit,
        Self::Wall,
        Self::Floor,
        Self::Cup,
        Self::Low,
    ];

    /// A part is carried from one side of a table to the other.
    pub const TASKS: [Self; 5] = [
        Self::Taken,
        Self::Shelf,
        Self::Closed,
        Self::Hemmed,
        Self::Away,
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
            Self::Cup => "cup",
            Self::Low => "low",
            Self::Closed => "closed",
            Self::Shelf => "shelf",
            Self::Taken => "taken",
            Self::Hemmed => "hemmed",
            Self::Away => "away",
        }
    }

    pub fn from_slug(slug: &str) -> Option<Self> {
        let mut all = Self::PLANS.into_iter().chain(Self::TASKS);
        all.find(|s| s.slug() == slug)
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
            Self::Cup => "Cup would spill",
            Self::Low => "Kept too low",
            Self::Closed => "Fingers left closed",
            Self::Shelf => "No room to lift",
            Self::Taken => "Place taken",
            Self::Hemmed => "Neighbours in the way",
            Self::Away => "Place too far",
        }
    }

    pub fn record(self) -> RoboticsResult<Record> {
        match Self::TASKS.contains(&self) {
            true => self.task().map(Record::Task),
            false => self.plan().map(Record::Plan),
        }
    }

    fn task(self) -> RoboticsResult<TaskRecord> {
        const PART: [f64; 3] = [0.02, 0.03, 0.05];
        let model = RobotModel::from_urdf_str(&arm6_with_fingers())?;
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
        let mut add = |name: &str, half: [f64; 3], at: [f64; 3]| {
            let half_extents = half.into();
            let at = Isometry3::translation(at[0], at[1], at[2]);
            scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
        };
        add("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]);
        add("part", PART, [0.5, -0.3, 0.25]);
        let mut place = Isometry3::translation(0.5, 0.3, 0.25);
        let mut grasps = box_grasps(&PART.into(), 0.08, 0.02);
        match self {
            Self::Taken => add("other", PART, [0.51, 0.32, 0.25]),
            Self::Shelf => {
                add("shelf", [0.1, 0.1, 0.01], [0.62, -0.3, 0.325]);
                // From the side only.
                grasps.retain(|g| (g.rotation * Vector3::z()).z.abs() < 0.1);
            }
            Self::Hemmed => {
                add("left", [0.02, 0.02, 0.05], [0.5, -0.245, 0.25]);
                add("right", [0.02, 0.02, 0.05], [0.5, -0.355, 0.25]);
                add("back", [0.02, 0.03, 0.05], [0.545, -0.3, 0.25]);
                add("front", [0.02, 0.03, 0.05], [0.455, -0.3, 0.25]);
            }
            Self::Away => {
                add("table", [0.4, 0.6, 0.1], [0.75, 0.0, 0.1]);
                place = Isometry3::translation(1.05, 0.3, 0.25);
            }
            _ => {}
        }
        scene.generate_collision_matrix(2_000, 0.95, 1);
        let start = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
        let (far, near) = ((0.03, 0.08), (0.02, 0.05));
        let mut steps = vec![Step::Fingers(vec![("finger".to_owned(), 0.045)])];
        steps.extend(pick("part", grasps, far, near));
        steps.extend(put(vec![place], None, near, far));
        steps.push(Step::go(Target::Joints(vec![start.to_vec()])));
        if self == Self::Closed {
            steps.remove(0);
        }
        let links = ["gripper", "left_finger", "right_finger"];
        let gripper = Gripper::new(&model, &links, &[("finger", 0.045)], &[("finger", 0.0)])?;
        let task = Task::new(&scene, gripper, steps, TaskConfig::default())?;
        Ok(TaskRecord::new(&task, &start))
    }

    fn plan(self) -> RoboticsResult<PlanRecord> {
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
        if self == Self::Low {
            add("divider", [0.2, 0.02, 0.2], at(0.55, 0.0, 0.4));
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
            Self::Wall => {
                config.rrt = RrtConnectConfig {
                    max_iterations: 300,
                    ..config.rrt
                };
                let mut goal = HOME;
                goal[0] = 1.2;
                return Ok(PlanRecord::new(&scene, &start, Goal::Joints(&goal), config));
            }
            Self::Cup | Self::Low => {
                // The tool has to point down, but for this much.
                let upright = ToolConstraint::keep_upright(&down(0.0, 0.0, 0.0), 0.05);
                config.constraints = vec![upright];
                start[4] = PI - start[1] - start[2];
                if self == Self::Cup {
                    down(0.45, 0.25, 0.36) * UnitQuaternion::new(Vector3::x() * 0.4)
                } else {
                    // Over the table, and not above the divider.
                    config.constraints.push(ToolConstraint::Position {
                        centre: at(0.5, 0.0, 0.4),
                        half_extents: Vector3::new(0.13, 0.6, 0.12),
                    });
                    start[0] = -0.6;
                    down(0.45, 0.25, 0.36)
                }
            }
            _ => down(0.45, 0.25, 0.3),
        };
        Ok(PlanRecord::new(&scene, &start, Goal::Tool(&goal), config))
    }
}
