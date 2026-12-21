//! Kinematics, collision checking, planning and time parameterization for
//! the 6-DOF sample arm.

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use nalgebra::{Isometry3, Vector3};
use rust_robotics_manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics_manipulation::ik::{solve_ik, IkConfig};
use rust_robotics_manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics_manipulation::robot_model::RobotModel;
use rust_robotics_manipulation::sample_robots::ARM6_URDF;
use rust_robotics_manipulation::time_parameterization::{
    parameterize_for_chain, TimeParameterizationConfig,
};

fn scene() -> PlanningScene {
    let chain = RobotModel::from_urdf_str(ARM6_URDF)
        .unwrap()
        .chain("base_link", "tool0")
        .unwrap();
    let mut scene = PlanningScene::new(chain);
    scene.add_object(WorldObject::new(
        "wall",
        Shape::Box {
            half_extents: Vector3::new(0.3, 0.02, 0.35),
        },
        Isometry3::translation(0.45, 0.0, 0.35),
    ));
    scene.add_object(WorldObject::new(
        "floor",
        Shape::Box {
            half_extents: Vector3::new(2.0, 2.0, 0.01),
        },
        Isometry3::translation(0.0, 0.0, -0.02),
    ));
    scene.allow_object_collision("base_link", "floor").unwrap();
    scene
}

fn bench(c: &mut Criterion) {
    let scene = scene();
    let chain = scene.chain().clone();
    let q = [0.3, 0.8, 1.0, -0.4, 0.9, 0.2];
    let mut group = c.benchmark_group("arm6");

    group.bench_function("forward_kinematics", |b| {
        b.iter(|| black_box(chain.forward_kinematics(black_box(&q))))
    });
    group.bench_function("jacobian", |b| {
        b.iter(|| black_box(chain.jacobian(black_box(&q))))
    });
    group.bench_function("collision_check", |b| {
        b.iter(|| black_box(scene.is_state_valid(black_box(&q))))
    });

    let target = chain.forward_kinematics(&q);
    group.bench_function("ik_from_zero", |b| {
        b.iter(|| black_box(solve_ik(&chain, &target, &[0.0; 6], &IkConfig::default()).unwrap()))
    });

    let start = [-0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
    let goal = [0.8, 0.8, 1.2, 0.0, 1.0, 0.0];
    let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
    group.bench_function("rrt_connect_around_wall", |b| {
        b.iter(|| black_box(planner.plan(&start, &goal).unwrap()))
    });

    let (path, _) = planner.plan(&start, &goal).unwrap();
    group.bench_function("topp_ra", |b| {
        b.iter(|| {
            black_box(
                parameterize_for_chain(&chain, &path, &TimeParameterizationConfig::default())
                    .unwrap(),
            )
        })
    });
    group.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
