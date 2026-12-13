//! Speed comparison benchmark for Rust implementations.
//!
//! Outputs CSV to stdout: algorithm,rust_ms,runs
//!
//! Options (shared with scripts/speed_comparison.cpp and .py):
//!   --only <algo>  run a single benchmark (a_star, rrt, ekf, cubic_spline)
//!   --results      print computed results (algorithm,metric,value) instead of
//!                  timings, for cross-language agreement checks
//!
//! Run with:
//!   cargo run -p rust_robotics --example speed_comparison --features full --release

use std::time::Instant;

use rust_robotics::localization::{EKFConfig, EKFLocalizer};
use rust_robotics::planning::a_star::AStarPlanner;
use rust_robotics::planning::cubic_spline_planner::calc_spline_course;
use rust_robotics::planning::rrt::{AreaBounds, CircleObstacle, RRTConfig, RRTPlanner};

/// Build a 100x100 grid with boundary walls and an internal wall.
fn create_grid_obstacles() -> (Vec<f64>, Vec<f64>) {
    let mut ox = Vec::new();
    let mut oy = Vec::new();

    // Boundary
    for i in 0..=100 {
        ox.push(i as f64);
        oy.push(0.0);
        ox.push(i as f64);
        oy.push(100.0);
        ox.push(0.0);
        oy.push(i as f64);
        ox.push(100.0);
        oy.push(i as f64);
    }

    // Internal wall
    for i in 20..80 {
        ox.push(50.0);
        oy.push(i as f64);
    }

    (ox, oy)
}

/// Benchmark A* pathfinding on a 100x100 grid.
#[allow(deprecated)]
fn bench_a_star(runs: usize) -> f64 {
    let (ox, oy) = create_grid_obstacles();
    let planner = AStarPlanner::from_obstacles(&ox, &oy, 1.0, 0.5);
    let points = planner
        .planning(10.0, 10.0, 90.0, 90.0)
        .map_or(0, |(rx, _)| rx.len());
    eprintln!("  [check] A* path points: {}", points);

    let start = Instant::now();
    for _ in 0..runs {
        let _ = planner.planning(10.0, 10.0, 90.0, 90.0);
    }
    start.elapsed().as_secs_f64() * 1000.0 / runs as f64
}

/// Benchmark RRT on a simple obstacle scenario.
fn bench_rrt(runs: usize) -> f64 {
    let obstacles = vec![
        CircleObstacle::new(5.0, 5.0, 1.0),
        CircleObstacle::new(3.0, 6.0, 2.0),
        CircleObstacle::new(3.0, 8.0, 2.0),
        CircleObstacle::new(3.0, 10.0, 2.0),
        CircleObstacle::new(7.0, 5.0, 2.0),
        CircleObstacle::new(9.0, 5.0, 2.0),
        CircleObstacle::new(8.0, 10.0, 1.0),
    ];
    let rand_area = AreaBounds::new(-2.0, 15.0, -2.0, 15.0);
    let config = RRTConfig {
        expand_dis: 3.0,
        path_resolution: 0.5,
        goal_sample_rate: 5,
        max_iter: 500,
        robot_radius: 0.8,
    };

    let mut found = 0;
    let start = Instant::now();
    for _ in 0..runs {
        let mut planner =
            RRTPlanner::new(obstacles.clone(), rand_area.clone(), None, config.clone());
        if planner.planning([0.0, 0.0], [6.0, 10.0]).is_some() {
            found += 1;
        }
    }
    let ms = start.elapsed().as_secs_f64() * 1000.0 / runs as f64;
    eprintln!("  [check] RRT success: {}/{}", found, runs);
    ms
}

/// Benchmark EKF localization (predict + update steps).
fn bench_ekf(steps: usize) -> f64 {
    let mut ekf = EKFLocalizer::new(EKFConfig::default());
    let control = nalgebra::Vector2::new(1.0, 0.1);
    let dt = 0.1;

    let start = Instant::now();
    for i in 0..steps {
        let t = i as f64 * dt;
        // Simulated GPS measurement: forward motion along x + small drift
        let measurement = nalgebra::Vector2::new(t + 0.01 * i as f64, 0.005 * i as f64);
        let _ = ekf.estimate(&measurement, &control, dt);
    }
    start.elapsed().as_secs_f64() * 1000.0
}

/// Benchmark cubic spline interpolation.
fn bench_cubic_spline(runs: usize) -> f64 {
    let x = vec![-2.5, 0.0, 2.5, 5.0, 7.5, 3.0, -1.0];
    let y = vec![0.7, -6.0, 5.0, 6.5, 0.0, 5.0, -2.0];
    let ds = 0.1;
    let samples = calc_spline_course(x.clone(), y.clone(), ds).3.len();
    eprintln!("  [check] spline samples: {}", samples);

    let start = Instant::now();
    for _ in 0..runs {
        let _ = calc_spline_course(x.clone(), y.clone(), ds);
    }
    start.elapsed().as_secs_f64() * 1000.0 / runs as f64
}

const ALGORITHMS: [&str; 4] = ["a_star", "rrt", "ekf", "cubic_spline"];

/// Results used to check that implementations agree (see scripts/evaluate_implementations.py).
fn results(algo: &str) -> Vec<(&'static str, f64)> {
    match algo {
        "a_star" => {
            let (ox, oy) = create_grid_obstacles();
            let planner = AStarPlanner::from_obstacles(&ox, &oy, 1.0, 0.5);
            let path = planner.plan_xy(10.0, 10.0, 90.0, 90.0).expect("A* path");
            vec![
                ("path_points", path.points.len() as f64),
                ("path_length", path.total_length()),
            ]
        }
        "rrt" => {
            let obstacles = vec![
                CircleObstacle::new(5.0, 5.0, 1.0),
                CircleObstacle::new(3.0, 6.0, 2.0),
                CircleObstacle::new(3.0, 8.0, 2.0),
                CircleObstacle::new(3.0, 10.0, 2.0),
                CircleObstacle::new(7.0, 5.0, 2.0),
                CircleObstacle::new(9.0, 5.0, 2.0),
                CircleObstacle::new(8.0, 10.0, 1.0),
            ];
            let trials = 200;
            let (mut found, mut total_len) = (0usize, 0.0);
            for _ in 0..trials {
                let mut planner = RRTPlanner::new(
                    obstacles.clone(),
                    AreaBounds::new(-2.0, 15.0, -2.0, 15.0),
                    None,
                    RRTConfig::default(),
                );
                if let Some(path) = planner.planning([0.0, 0.0], [6.0, 10.0]) {
                    found += 1;
                    total_len += path
                        .windows(2)
                        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                        .sum::<f64>();
                }
            }
            vec![
                ("success_rate", found as f64 / trials as f64),
                ("mean_path_length", total_len / found.max(1) as f64),
            ]
        }
        "ekf" => {
            let mut ekf = EKFLocalizer::new(EKFConfig::default());
            let control = nalgebra::Vector2::new(1.0, 0.1);
            for i in 0..1000 {
                let t = i as f64 * 0.1;
                let z = nalgebra::Vector2::new(t + 0.01 * i as f64, 0.005 * i as f64);
                ekf.estimate(&z, &control, 0.1).expect("EKF step");
            }
            let s = ekf.state_2d();
            vec![
                ("x", s.x),
                ("y", s.y),
                ("yaw", s.yaw),
                ("v", s.v),
                ("trace_p", ekf.get_covariance_matrix().trace()),
            ]
        }
        "cubic_spline" => {
            let x = vec![-2.5, 0.0, 2.5, 5.0, 7.5, 3.0, -1.0];
            let y = vec![0.7, -6.0, 5.0, 6.5, 0.0, 5.0, -2.0];
            let (r, ryaw, rk, s) = calc_spline_course(x, y, 0.1);
            vec![
                ("samples", s.len() as f64),
                ("x_100", r[100].0),
                ("y_100", r[100].1),
                ("yaw_100", ryaw[100]),
                ("curvature_100", rk[100]),
                (
                    "max_abs_curvature",
                    rk.iter().fold(0.0, |m, k| k.abs().max(m)),
                ),
            ]
        }
        _ => unreachable!(),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let only = args
        .iter()
        .position(|a| a == "--only")
        .and_then(|i| args.get(i + 1).cloned());
    if let Some(algo) = &only {
        assert!(
            ALGORITHMS.contains(&algo.as_str()),
            "unknown algorithm: {algo}"
        );
    }
    let selected: Vec<&str> = ALGORITHMS
        .iter()
        .copied()
        .filter(|a| only.as_deref().map_or(true, |o| o == *a))
        .collect();

    if args.iter().any(|a| a == "--results") {
        println!("algorithm,metric,value");
        for algo in &selected {
            for (metric, value) in results(algo) {
                println!("{algo},{metric},{value:.12}");
            }
        }
        return;
    }

    eprintln!("Running Rust speed benchmarks...");
    println!("algorithm,rust_ms,runs");
    for algo in selected {
        let (ms, runs) = match algo {
            "a_star" => (bench_a_star(100), 100),
            "rrt" => (bench_rrt(100), 100),
            "ekf" => (bench_ekf(1000), 1000),
            _ => (bench_cubic_spline(1000), 1000),
        };
        eprintln!("  {algo} done: {ms:.3} ms");
        println!("{algo},{ms:.6},{runs}");
    }
}
