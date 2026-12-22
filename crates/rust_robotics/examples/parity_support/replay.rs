//! Recorded laser scans through our costmap layers and Nav2's.
//!
//! `nav2_replay/scans.json` and `map.pgm` come from the `carmen_lidar_slam`
//! example. `nav2_harness DIR replay` writes Nav2's costmaps; `replay` here
//! builds ours from the same scans and compares them cell by cell. It also
//! counts what `MovingObstacleTracker` reports on real data.

use std::fs;
use std::path::Path;
use std::time::Instant;

use rust_robotics::control::diff_drive_mppi::CostGrid;
use rust_robotics::control::moving_obstacle_tracker::{
    MovingObstacleTracker, MovingObstacleTrackerConfig,
};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::planning::costmap::{
    Costmap2D, InflationLayer, InflationLayerConfig, LayeredCostmap, ObstacleLayer,
    ObstacleLayerConfig, LETHAL_OBSTACLE,
};
use serde_json::Value;

use super::{median, Result, RES, ROBOT_RADIUS};

const WINDOW: usize = 60;
/// Nav2 writes every tenth costmap.
const STRIDE: usize = 10;

/// `[time, x, y, yaw, angle_min, angle_increment, [ranges]]`
type Scan = (f64, f64, f64, f64, f64, f64, Vec<f64>);

pub fn replay(dir: &Path) -> Result<()> {
    let base = dir.join("nav2_replay");
    let data: Value = serde_json::from_str(&fs::read_to_string(base.join("scans.json"))?)?;
    let scans: Vec<Scan> = serde_json::from_value(data["scans"].clone())?;
    let nav2: Option<Vec<(f64, f64, Vec<u8>)>> =
        match fs::read_to_string(base.join("costmaps_nav2.json")) {
            Ok(text) => {
                serde_json::from_value(serde_json::from_str::<Value>(&text)?["maps"].take())?
            }
            Err(_) => None,
        };

    let (width, height, pixels) = super::read_any_pgm(&base.join("map.pgm"))?;
    let known: Vec<u8> = pixels
        .iter()
        .map(|&p| if p < 128 { LETHAL_OBSTACLE } else { 0 })
        .collect();
    let known = CostGrid::new(&known, width, height, RES, Point2D::new(0.0, 0.0))?;
    let mut tracker = MovingObstacleTracker::new(
        MovingObstacleTrackerConfig {
            map_margin: 0.15,
            ..Default::default()
        },
        &known,
    )?;

    let mut map = LayeredCostmap::new(Costmap2D::new(WINDOW, WINDOW, RES, 0.0, 0.0, 0)?)
        .with_rolling_window(true);
    map.add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))?;
    map.add_layer(InflationLayer::new(InflationLayerConfig {
        inflation_radius: 0.7,
        cost_scaling_factor: 3.0,
        inscribed_radius: ROBOT_RADIUS,
        inflate_unknown: false,
    })?)?;

    let mut times = Vec::new();
    // Lethal in both, lethal in one, cells, equal, off by more than 10.
    let (mut both, mut either, mut cells, mut equal, mut far) = (0, 0, 0, 0, 0);
    let (mut updates, mut with_mover, mut fast) = (0, 0, 0);
    let mut last_update = f64::NEG_INFINITY;
    for (k, (time, x, y, yaw, angle_min, step, ranges)) in scans.iter().enumerate() {
        let hits: Vec<Point2D> = ranges
            .iter()
            .enumerate()
            .filter(|(_, r)| (0.1..25.0).contains(*r))
            .map(|(i, r)| {
                let angle = yaw + angle_min + i as f64 * step;
                Point2D::new(x + r * angle.cos(), y + r * angle.sin())
            })
            .collect();
        let t = Instant::now();
        if let Some(layer) = map.layer_mut::<ObstacleLayer>() {
            layer.add_scan(Point2D::new(*x, *y), &hits);
        }
        map.update_map(Pose2D::new(*x, *y, *yaw));
        times.push(t.elapsed().as_secs_f64() * 1e3);
        let ours = map.costmap();

        // The tracker expects costmaps at about 5 Hz.
        if time - last_update >= 0.19 {
            last_update = *time;
            let origin = Point2D::new(ours.origin_x(), ours.origin_y());
            tracker.update(
                &CostGrid::new(ours.data(), WINDOW, WINDOW, RES, origin)?,
                *time,
            )?;
            let found = tracker.obstacles(*time);
            updates += 1;
            with_mover += usize::from(!found.is_empty());
            let speed = |v: (f64, f64)| v.0.hypot(v.1);
            fast += usize::from(found.iter().any(|o| speed(o.velocity) > 0.3));
        }

        let Some((ox, oy, theirs)) = nav2
            .as_ref()
            .filter(|_| k % STRIDE == 0)
            .map(|m| &m[k / STRIDE])
        else {
            continue;
        };
        let shift = |a: f64, b: f64| ((a - b) / RES).round() as i64;
        let (dx, dy) = (shift(ours.origin_x(), *ox), shift(ours.origin_y(), *oy));
        let n = WINDOW as i64;
        for my in 0..n {
            for mx in 0..n {
                let (tx, ty) = (mx + dx, my + dy);
                if !(0..n).contains(&tx) || !(0..n).contains(&ty) {
                    continue;
                }
                let a = ours.cost(mx as usize, my as usize);
                let b = theirs[(ty * n + tx) as usize];
                let lethal = (a == LETHAL_OBSTACLE, b == LETHAL_OBSTACLE);
                both += usize::from(lethal.0 && lethal.1);
                either += usize::from(lethal.0 || lethal.1);
                cells += 1;
                equal += usize::from(a == b);
                far += usize::from(a.abs_diff(b) > 10);
            }
        }
    }

    println!(
        "{} scans over {:.0} s",
        scans.len(),
        scans[scans.len() - 1].0 - scans[0].0
    );
    println!("our costmap update: median {:.3} ms", median(&times));
    if cells > 0 {
        let percent = |a: usize, b: usize| 100.0 * a as f64 / b as f64;
        println!(
            "obstacle cells: {both} of {either} in both maps ({:.1} %)",
            percent(both, either)
        );
        println!(
            "all costs: {:.1} % equal, {:.1} % differ by more than 10",
            percent(equal, cells),
            percent(far, cells)
        );
    }
    println!(
        "tracker: something moving in {with_mover} of {updates} updates, faster than 0.3 m/s in {fast}"
    );
    Ok(())
}
