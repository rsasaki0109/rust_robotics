//! Layered costmap and cost-aware A* on a 20 m x 20 m map at 5 cm
//! (400 x 400 cells), a typical Nav2 global costmap size.

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use rust_robotics_core::{Point2D, Pose2D};
use rust_robotics_planning::costmap::{
    Costmap2D, CostmapPlanner, CostmapPlannerConfig, InflationLayer, InflationLayerConfig,
    LayeredCostmap, ObstacleLayer, ObstacleLayerConfig, StaticLayer, FREE_SPACE,
};

const SIZE: usize = 400;
const RESOLUTION: f64 = 0.05;

/// Border walls plus a lattice of 0.3 m pillars every 2 m.
fn occupancy() -> Vec<i8> {
    let mut grid = vec![0_i8; SIZE * SIZE];
    for y in 0..SIZE {
        for x in 0..SIZE {
            let border = x < 2 || y < 2 || x >= SIZE - 2 || y >= SIZE - 2;
            let pillar = (x % 40) >= 18 && (x % 40) < 24 && (y % 40) >= 18 && (y % 40) < 24;
            if border || pillar {
                grid[y * SIZE + x] = 100;
            }
        }
    }
    grid
}

fn build() -> LayeredCostmap {
    let master = Costmap2D::new(SIZE, SIZE, RESOLUTION, 0.0, 0.0, FREE_SPACE).unwrap();
    let mut costmap = LayeredCostmap::new(master);
    costmap
        .add_layer(StaticLayer::from_occupancy(SIZE, SIZE, &occupancy()).unwrap())
        .unwrap();
    costmap
        .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
        .unwrap();
    costmap
        .add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap())
        .unwrap();
    costmap
}

fn scan(origin: Point2D) -> Vec<Point2D> {
    (0..360)
        .map(|i| {
            let a = (i as f64).to_radians();
            let r = 1.5 + 0.5 * (3.0 * a).sin();
            Point2D::new(origin.x + r * a.cos(), origin.y + r * a.sin())
        })
        .collect()
}

fn bench_costmap(c: &mut Criterion) {
    let mut group = c.benchmark_group("costmap_400x400");

    group.bench_function("full_update", |b| {
        let mut costmap = build();
        b.iter(|| {
            costmap.request_full_update();
            black_box(costmap.update_map(Pose2D::origin()));
        })
    });

    group.bench_function("scan_update_360_beams", |b| {
        let mut costmap = build();
        costmap.update_map(Pose2D::origin());
        let origin = Point2D::new(10.0, 10.0);
        let points = scan(origin);
        b.iter(|| {
            costmap
                .layer_mut::<ObstacleLayer>()
                .unwrap()
                .add_scan(origin, &points);
            black_box(costmap.update_map(Pose2D::new(origin.x, origin.y, 0.0)));
        })
    });

    let mut costmap = build();
    costmap.update_map(Pose2D::origin());
    let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
    group.bench_function("plan_corner_to_corner", |b| {
        b.iter(|| {
            black_box(
                planner
                    .plan(
                        costmap.costmap(),
                        Point2D::new(0.5, 0.5),
                        Point2D::new(19.5, 19.5),
                    )
                    .unwrap(),
            )
        })
    });

    group.finish();
}

criterion_group!(benches, bench_costmap);
criterion_main!(benches);
