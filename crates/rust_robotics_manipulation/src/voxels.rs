//! What a camera or a laser scanner sees, as obstacles: points are gathered
//! in small cubes, which are checked as they are.
//!
//! [`VoxelMap`] takes in one scan after the other and forgets what is no
//! longer there. [`VoxelMap::voxels`] is what a scene needs:
//!
//! ```
//! # use nalgebra::{Isometry3, Point3};
//! # use rust_robotics_manipulation::{sample_robots::ARM6_URDF, *};
//! # fn main() -> rust_robotics_core::RoboticsResult<()> {
//! # let chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
//! # let (joints, camera) = ([0.0; 6], Point3::new(1.0, 0.0, 1.0));
//! # let points = vec![Point3::new(0.5, 0.2, 0.3)];
//! let mut scene = PlanningScene::new(chain);
//! let mut map = VoxelMap::new(VoxelMapConfig::default())?;
//! // For each scan, in the frame of the robot's base:
//! let (news, known) = scene.sort_points(&joints, &points, 0.04);
//! map.add_scan(&camera, &news, &known);
//! let seen = Shape::Voxels(map.voxels().into());
//! scene.add_object(WorldObject::new("seen", seen, Isometry3::identity()));
//! # Ok(())
//! # }
//! ```

use std::collections::{HashMap, HashSet};

use nalgebra::{Point3, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::convex::Need;
use crate::mesh::Nearest;

/// Column, row and layer of a voxel.
pub(crate) type Cell = [i16; 3];

/// Voxels that are looked at together.
const BLOCK: usize = 4;

/// Occupied voxels, cubes of the same size in a common grid.
#[derive(Debug, Clone, PartialEq)]
pub struct Voxels {
    size: f64,
    pub(crate) cells: Vec<Cell>,
    /// Lowest and highest cell of the parts of `cells`: first of all of them,
    /// then those of its first half and all parts of that, then those of its
    /// second half, see [`split`].
    boxes: Vec<[Cell; 2]>,
}

/// Where the second half of a part starts, a whole number of blocks.
fn split(cells: usize) -> usize {
    cells.div_ceil(BLOCK).div_ceil(2) * BLOCK
}

/// Number of boxes that a part takes up.
fn boxes(cells: usize) -> usize {
    2 * cells.div_ceil(BLOCK) - 1
}

fn build(cells: &mut [Cell], tree: &mut Vec<[Cell; 2]>) {
    let mut bounds = [cells[0]; 2];
    for cell in &*cells {
        for i in 0..3 {
            bounds[0][i] = bounds[0][i].min(cell[i]);
            bounds[1][i] = bounds[1][i].max(cell[i]);
        }
    }
    tree.push(bounds);
    if cells.len() > BLOCK {
        let wide = |i: &usize| i32::from(bounds[1][*i]) - i32::from(bounds[0][*i]);
        let axis = (0..3).max_by_key(wide).unwrap_or(0);
        let half = split(cells.len());
        cells.select_nth_unstable_by_key(half, |cell| (cell[axis], *cell));
        let (first, second) = cells.split_at_mut(half);
        build(first, tree);
        build(second, tree);
    }
}

fn check_size(size: f64) -> RoboticsResult<()> {
    match size.is_finite() && size > 0.0 {
        true => Ok(()),
        false => Err(RoboticsError::InvalidParameter(
            "voxels need a positive size".to_string(),
        )),
    }
}

/// The voxel that a point is in, if the grid reaches that far.
fn cell_of(p: &Point3<f64>, size: f64) -> Option<Cell> {
    let mut cell = [0; 3];
    for i in 0..3 {
        let at = (p[i] / size).floor();
        if !(at >= f64::from(i16::MIN) && at <= f64::from(i16::MAX)) {
            return None;
        }
        cell[i] = at as i16;
    }
    Some(cell)
}

impl Voxels {
    /// The voxels with at least one of the points in them. Points that are not
    /// finite, as cameras give where they see nothing, are left out.
    pub fn from_points(points: &[Point3<f64>], size: f64) -> RoboticsResult<Self> {
        check_size(size)?;
        let cells = points.iter().filter_map(|p| cell_of(p, size)).collect();
        Ok(Self::new(cells, size))
    }

    pub(crate) fn new(mut cells: Vec<Cell>, size: f64) -> Self {
        cells.sort_unstable();
        cells.dedup();
        cells.shrink_to_fit();
        let mut tree = Vec::new();
        if !cells.is_empty() {
            tree.reserve_exact(boxes(cells.len()));
            build(&mut cells, &mut tree);
        }
        Self {
            size,
            cells,
            boxes: tree,
        }
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// Edge length of a voxel \[m\].
    pub fn size(&self) -> f64 {
        self.size
    }

    /// The middles of the voxels.
    pub fn centres(&self) -> impl Iterator<Item = Point3<f64>> + '_ {
        let cells = self.cells.iter();
        cells.map(|cell| self.cube(&[*cell; 2]).0.into())
    }

    /// Middle and half extents of the box from one cell to another.
    fn cube(&self, [low, high]: &[Cell; 2]) -> (Vector3<f64>, Vector3<f64>) {
        let of = |sign: f64| {
            Vector3::from_fn(|i, _| f64::from(high[i]) + 1.0 + sign * f64::from(low[i]))
                * (self.size / 2.0)
        };
        (of(1.0), of(-1.0))
    }

    /// Middle and half extents of the box around all of them.
    pub(crate) fn bounds(&self) -> Option<(Vector3<f64>, Vector3<f64>)> {
        self.boxes.first().map(|bounds| self.cube(bounds))
    }

    /// Distance to something, given a lower bound on how far that is from a
    /// box, by its middle and half extents, and how far it is from a voxel.
    pub(crate) fn distance(
        &self,
        from_box: impl Fn(&Vector3<f64>, &Vector3<f64>) -> f64,
        from_voxel: impl Fn(&Vector3<f64>, &Vector3<f64>, Need) -> f64,
        need: Need,
        mut note: impl FnMut(&Vector3<f64>, &Vector3<f64>),
    ) -> f64 {
        let mut nearest = Nearest::new(need);
        if self.is_empty() {
            return nearest.proven();
        }
        let bound = |part: usize| {
            let (middle, half) = self.cube(&self.boxes[part]);
            from_box(&middle, &half)
        };
        // Parts by their bound, box, and the first and number of their cells.
        let mut stack = vec![(bound(0), 0, 0, self.cells.len())];
        while let Some((least, part, first, count)) = stack.pop() {
            if !nearest.could_be(least) {
                continue;
            }
            if count <= BLOCK {
                for cell in &self.cells[first..first + count] {
                    let (middle, half) = self.cube(&[*cell; 2]);
                    if !nearest.could_be(from_box(&middle, &half)) {
                        continue;
                    }
                    let distance = from_voxel(&middle, &half, nearest.nearer());
                    if nearest.could_be(distance) {
                        note(&middle, &half);
                    }
                    if nearest.found(distance) {
                        return nearest.distance;
                    }
                }
                continue;
            }
            let half = split(count);
            let second = part + 1 + boxes(half);
            let a = (bound(part + 1), part + 1, first, half);
            let b = (bound(second), second, first + half, count - half);
            // The nearer one next.
            stack.extend(if a.0 < b.0 { [b, a] } else { [a, b] });
        }
        nearest.proven()
    }
}

/// Parameters of [`VoxelMap`].
#[derive(Debug, Clone, PartialEq)]
pub struct VoxelMapConfig {
    /// Edge length of a voxel \[m\].
    pub size: f64,
    /// Points further from the sensor than this are not trusted \[m\]. What is
    /// in front of them is still taken to be free.
    pub max_range: f64,
    /// A scan with a point in a voxel makes it count for this much more, one
    /// that sees through it for 1 less. At 0 it is free.
    pub hit: u8,
    /// Most that a voxel can count for, and so the number of scans that have
    /// to see through it before it is free.
    pub most: u8,
}

impl Default for VoxelMapConfig {
    fn default() -> Self {
        Self {
            size: 0.02,
            max_range: 3.0,
            hit: 2,
            most: 8,
        }
    }
}

/// Voxels that a sensor has seen something in, kept up to date from scan to
/// scan. What was never seen counts as free.
#[derive(Debug, Clone)]
pub struct VoxelMap {
    config: VoxelMapConfig,
    cells: HashMap<Cell, u8>,
}

impl VoxelMap {
    pub fn new(config: VoxelMapConfig) -> RoboticsResult<Self> {
        check_size(config.size)?;
        if !(config.max_range > 0.0 && config.hit > 0 && config.most >= config.hit) {
            return Err(RoboticsError::InvalidParameter(
                "max_range and hit must be positive and most no less than hit".to_string(),
            ));
        }
        Ok(Self {
            config,
            cells: HashMap::new(),
        })
    }

    /// Take in one scan, given in the same frame as the place it was seen
    /// from. Voxels between that and any of the points are seen through; only
    /// `news` become voxels, not what is `known` to the scene already, see
    /// [`PlanningScene::sort_points`](crate::PlanningScene::sort_points).
    pub fn add_scan(&mut self, sensor: &Point3<f64>, news: &[Point3<f64>], known: &[Point3<f64>]) {
        let VoxelMapConfig {
            size,
            max_range,
            hit,
            most,
        } = self.config;
        let mut hits = HashSet::new();
        // One line of sight per voxel is enough.
        let mut ends = HashMap::new();
        let news = news.iter().map(|p| (p, true));
        for (p, is_news) in news.chain(known.iter().map(|p| (p, false))) {
            let away = (p - sensor).norm();
            let seen = away <= max_range;
            let end = match seen {
                true => *p,
                false => sensor + (p - sensor) * (max_range / away),
            };
            if let Some(cell) = cell_of(&end, size) {
                ends.entry(cell).or_insert(end);
                if seen && is_news {
                    hits.insert(cell);
                }
            }
        }
        if let Some(bounds) = self.bounds() {
            let mut through = HashSet::new();
            for end in ends.values() {
                self.look_along(&bounds, sensor, end, |cell| {
                    if !hits.contains(&cell) {
                        through.insert(cell);
                    }
                });
            }
            for cell in through {
                if let Some(count) = self.cells.get_mut(&cell) {
                    *count -= 1;
                    if *count == 0 {
                        self.cells.remove(&cell);
                    }
                }
            }
        }
        for cell in hits {
            let count = self.cells.entry(cell).or_insert(0);
            *count = count.saturating_add(hit).min(most);
        }
    }

    /// The box around all voxels, half a voxel larger.
    fn bounds(&self) -> Option<[Vector3<f64>; 2]> {
        let mut cells = self.cells.keys().map(|cell| cell.map(f64::from));
        let first = Vector3::from(cells.next()?);
        let (low, high) = cells.fold((first, first), |(low, high), cell| {
            let cell = Vector3::from(cell);
            (low.inf(&cell), high.sup(&cell))
        });
        let size = self.config.size;
        Some([low.add_scalar(-0.5) * size, high.add_scalar(1.5) * size])
    }

    /// Calls `through` with the voxels on the way, the last one of it left
    /// out. All of them are within `bounds`.
    fn look_along(
        &self,
        bounds: &[Vector3<f64>; 2],
        from: &Point3<f64>,
        to: &Point3<f64>,
        mut through: impl FnMut(Cell),
    ) {
        let size = self.config.size;
        let Some(last) = cell_of(to, size) else {
            return;
        };
        // The shares of the way at which it gets into the bounds and out.
        let (mut enter, mut leave) = (0.0_f64, 1.0_f64);
        for i in 0..3 {
            let way = to[i] - from[i];
            if way == 0.0 {
                if from[i] < bounds[0][i] || from[i] > bounds[1][i] {
                    return;
                }
                continue;
            }
            let (a, b) = (
                (bounds[0][i] - from[i]) / way,
                (bounds[1][i] - from[i]) / way,
            );
            enter = enter.max(a.min(b));
            leave = leave.min(a.max(b));
        }
        if enter >= leave {
            return;
        }
        let from = &(from + (to - from) * enter);
        let leave = (leave - enter) / (1.0 - enter);
        let Some(mut cell) = cell_of(from, size) else {
            return;
        };
        let way = to - from;
        // Share of the way at which the next voxel starts, for each axis.
        let mut next = [f64::INFINITY; 3];
        for i in 0..3 {
            if way[i] != 0.0 {
                let side = f64::from(cell[i]) + if way[i] > 0.0 { 1.0 } else { 0.0 };
                next[i] = (side * size - from[i]) / way[i];
            }
        }
        while cell != last {
            if self.cells.contains_key(&cell) {
                through(cell);
            }
            let axis = (0..3).fold(0, |a, b| if next[b] < next[a] { b } else { a });
            // Rounding can lead past the last voxel.
            if next[axis] > leave {
                return;
            }
            cell[axis] += if way[axis] > 0.0 { 1 } else { -1 };
            next[axis] += size / way[axis].abs();
        }
    }

    /// Forget everything.
    pub fn clear(&mut self) {
        self.cells.clear();
    }

    /// The voxels that something is in now.
    pub fn voxels(&self) -> Voxels {
        Voxels::new(self.cells.keys().copied().collect(), self.config.size)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(x: f64) -> Vec<Point3<f64>> {
        let side = || (0..60).map(|k| -0.295 + 0.01 * f64::from(k));
        side()
            .flat_map(|y| side().map(move |z| Point3::new(x, y, z)))
            .collect()
    }

    #[test]
    fn tree_holds_every_voxel_once() {
        for n in 1..60 {
            let points: Vec<_> = (0..n)
                .map(|k| Point3::new(f64::from(k * 7 % 60), f64::from(k * k % 11), 0.5))
                .collect();
            let voxels = Voxels::from_points(&points, 1.0).unwrap();
            assert_eq!(voxels.len(), points.len());
            assert_eq!(voxels.boxes.len(), boxes(voxels.len()));
            for p in &points {
                let middle = p.coords + Vector3::new(0.5, 0.5, 0.0);
                assert!(voxels.centres().any(|c| (c.coords - middle).norm() < 1e-12));
                let from_box = |m: &Vector3<f64>, half: &Vector3<f64>| {
                    ((m - middle).abs() - half).sup(&Vector3::zeros()).norm()
                };
                let from_voxel = |m: &Vector3<f64>, _: &Vector3<f64>, _| (m - middle).norm();
                assert_eq!(
                    voxels.distance(from_box, from_voxel, Need::EXACT, |_, _| ()),
                    0.0
                );
            }
        }
        assert!(Voxels::from_points(&[], 0.0).is_err());
        assert!(Voxels::from_points(&[], f64::NAN).is_err());
    }

    #[test]
    fn what_has_moved_away_is_forgotten() {
        let mut map = VoxelMap::new(VoxelMapConfig::default()).unwrap();
        let eye = Point3::new(0.0, 0.0, 0.0);
        let near = |map: &VoxelMap| map.voxels().centres().filter(|p| p.x < 0.6).count();
        for _ in 0..10 {
            map.add_scan(&eye, &wall(0.505), &[]);
        }
        let seen = near(&map);
        assert_eq!(seen, 30 * 30);
        // Now a wall further away is seen through it.
        for _ in 0..7 {
            map.add_scan(&eye, &wall(0.905), &[]);
        }
        assert_eq!(near(&map), seen);
        map.add_scan(&eye, &wall(0.905), &[]);
        // Its rim is not on the way to the smaller looking wall behind.
        assert!(near(&map) < seen * 3 / 4, "{}", near(&map));
        let middle = |p: &Point3<f64>| p.x < 0.6 && p.y.abs() < 0.15 && p.z.abs() < 0.15;
        assert!(!map.voxels().centres().any(|p| middle(&p)));
        assert_eq!(map.voxels().centres().filter(|p| p.x > 0.6).count(), 900);
        // What is known behind it shows as well that a voxel is free.
        for _ in 0..8 {
            map.add_scan(&eye, &[], &wall(1.505));
        }
        assert!(!map
            .voxels()
            .centres()
            .any(|p| p.x > 0.6 && p.y.abs() < 0.15 && p.z.abs() < 0.15));
        assert!(map.voxels().centres().all(|p| p.x < 1.0));
        map.clear();
        assert!(map.voxels().is_empty());
    }

    #[test]
    fn what_is_hidden_is_remembered() {
        let mut map = VoxelMap::new(VoxelMapConfig::default()).unwrap();
        let eye = Point3::new(-0.3, 0.1, 0.05);
        map.add_scan(&eye, &wall(0.905), &[]);
        for _ in 0..20 {
            map.add_scan(&eye, &wall(0.505), &[]);
        }
        assert_eq!(map.voxels().centres().filter(|p| p.x > 0.6).count(), 900);
    }

    #[test]
    fn far_points_only_show_what_is_free() {
        let config = VoxelMapConfig {
            max_range: 1.0,
            ..VoxelMapConfig::default()
        };
        let mut map = VoxelMap::new(config).unwrap();
        let eye = Point3::origin();
        let far = [
            Point3::new(5.0, 0.01, 0.01),
            Point3::new(f64::NAN, 0.0, 0.0),
        ];
        map.add_scan(&eye, &far, &[]);
        assert!(map.voxels().is_empty());
        map.add_scan(&eye, &[Point3::new(0.51, 0.001, 0.001)], &[]);
        assert_eq!(map.voxels().len(), 1);
        for _ in 0..2 {
            map.add_scan(&eye, &far, &[]);
        }
        assert!(map.voxels().is_empty());
        let wrong = VoxelMapConfig {
            hit: 9,
            ..VoxelMapConfig::default()
        };
        assert!(VoxelMap::new(wrong).is_err());
    }
}
