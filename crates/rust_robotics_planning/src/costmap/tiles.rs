//! Occupancy maps cut into tiles, for places too large to hold cell by cell.
//!
//! [`PackedMap`] keeps every tile run-length encoded: rooms and corridors are
//! long runs of the same value, so a map takes a small part of the byte per
//! cell of an occupancy grid. [`TileFiles`] leaves the tiles on disk and
//! reads those that are asked for. Either feeds a [`TiledLayer`], which draws
//! only what lies under its costmap, such as a window around the robot.
//!
//! Autoware loads its point cloud maps in the same way, as tiles of 20 m near
//! the vehicle.

use super::costmap_2d::{CellBounds, Costmap2D, NO_INFORMATION};
use super::layers::{occupancy_costs, Layer, StaticLayerConfig};
use rust_robotics_core::{Pose2D, RoboticsError, RoboticsResult};
use std::any::Any;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Occupancy value of a cell nothing is known about.
const UNKNOWN: i8 = -1;
/// Name of the description next to the tiles of a [`TileFiles`].
const DESCRIPTION: &str = "tiles.txt";

fn invalid(message: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(message.into())
}

/// Size and place of a map cut into square tiles. Tiles in the last column
/// and row reach beyond the map if its size is not a multiple of theirs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TileLayout {
    /// Cells along x of the whole map.
    pub width: usize,
    /// Cells along y of the whole map.
    pub height: usize,
    /// Side of a cell \[m\].
    pub resolution: f64,
    /// World x of the map's lower left corner \[m\].
    pub origin_x: f64,
    /// World y of the map's lower left corner \[m\].
    pub origin_y: f64,
    /// Cells along each side of a tile.
    pub tile: usize,
}

impl TileLayout {
    fn validate(&self) -> RoboticsResult<()> {
        if self.tile == 0 || self.tile > 4096 {
            return Err(invalid("a tile must have 1 to 4096 cells along each side"));
        }
        if self.width == 0 || self.height == 0 || self.width.checked_mul(self.height).is_none() {
            return Err(invalid("a tiled map must have cells"));
        }
        if !(self.resolution.is_finite() && self.resolution > 0.0) {
            return Err(invalid("map resolution must be positive and finite"));
        }
        if !(self.origin_x.is_finite() && self.origin_y.is_finite()) {
            return Err(invalid("map origin must be finite"));
        }
        Ok(())
    }

    /// Tiles along x.
    pub fn columns(&self) -> usize {
        self.width.div_ceil(self.tile)
    }

    /// Tiles along y.
    pub fn rows(&self) -> usize {
        self.height.div_ceil(self.tile)
    }
}

/// Where the tiles of a map come from.
pub trait TileSource: std::fmt::Debug + Send + Sync {
    /// Size and place of the map.
    fn layout(&self) -> &TileLayout;

    /// Put the occupancy values of a tile into `cells`, row by row and
    /// `tile * tile` in number. Returns `false`, with `cells` in any state,
    /// for a tile of which nothing is known.
    fn read(&self, column: usize, row: usize, cells: &mut Vec<i8>) -> RoboticsResult<bool>;
}

/// Runs of equal values: a value and the length of its run in base 128,
/// lowest digits first, the top bit set on all but the last.
fn pack(cells: &[i8]) -> Vec<u8> {
    let mut packed = Vec::new();
    let mut rest = cells;
    while let Some(&value) = rest.first() {
        let mut run = rest.iter().take_while(|&&c| c == value).count();
        rest = &rest[run..];
        packed.push(value as u8);
        while run >= 0x80 {
            packed.push(run as u8 | 0x80);
            run >>= 7;
        }
        packed.push(run as u8);
    }
    packed.shrink_to_fit();
    packed
}

/// Undo [`pack`]; `None` unless it gives exactly `count` cells.
fn unpack(packed: &[u8], count: usize, cells: &mut Vec<i8>) -> Option<()> {
    cells.clear();
    let mut bytes = packed.iter();
    while let Some(&value) = bytes.next() {
        let (mut run, mut shift) = (0usize, 0);
        loop {
            let &byte = bytes.next()?;
            run |= usize::from(byte & 0x7f) << shift;
            shift += 7;
            if byte & 0x80 == 0 {
                break;
            }
            if shift > 28 {
                return None;
            }
        }
        if run > count - cells.len() {
            return None;
        }
        cells.resize(cells.len() + run, value as i8);
    }
    (cells.len() == count).then_some(())
}

/// A map held in memory with its tiles packed.
#[derive(Debug, Clone)]
pub struct PackedMap {
    layout: TileLayout,
    /// Row by row; empty where nothing is known.
    tiles: Vec<Vec<u8>>,
}

impl PackedMap {
    /// Cut up and pack row-major occupancy values, `-1` for unknown and
    /// otherwise 0 to 100.
    pub fn new(layout: TileLayout, occupancy: &[i8]) -> RoboticsResult<Self> {
        layout.validate()?;
        if occupancy.len() != layout.width * layout.height {
            return Err(invalid(format!(
                "occupancy has {} cells, expected {}x{}",
                occupancy.len(),
                layout.width,
                layout.height
            )));
        }
        let mut tiles = Vec::with_capacity(layout.columns() * layout.rows());
        let mut cells = Vec::new();
        for row in 0..layout.rows() {
            for column in 0..layout.columns() {
                let from = column * layout.tile;
                let to = (from + layout.tile).min(layout.width);
                cells.clear();
                cells.resize(layout.tile * layout.tile, UNKNOWN);
                let end = ((row + 1) * layout.tile).min(layout.height);
                for (y, line) in (row * layout.tile..end).zip(cells.chunks_mut(layout.tile)) {
                    line[..to - from].copy_from_slice(
                        &occupancy[y * layout.width + from..y * layout.width + to],
                    );
                }
                let known = cells.iter().any(|&c| c != UNKNOWN);
                tiles.push(if known { pack(&cells) } else { Vec::new() });
            }
        }
        Ok(Self { layout, tiles })
    }

    /// Memory taken by the tiles \[bytes\].
    pub fn bytes(&self) -> usize {
        self.tiles
            .iter()
            .map(|t| t.capacity() + std::mem::size_of::<Vec<u8>>())
            .sum()
    }

    /// Write the map into a folder for [`TileFiles`], made if necessary.
    /// Tiles of which nothing is known get no file.
    pub fn save(&self, folder: impl AsRef<Path>) -> RoboticsResult<()> {
        let folder = folder.as_ref();
        fs::create_dir_all(folder)?;
        for (i, packed) in self.tiles.iter().enumerate() {
            let file = tile_file(folder, i % self.layout.columns(), i / self.layout.columns());
            if !packed.is_empty() {
                fs::write(file, packed)?;
            } else if file.exists() {
                // Left over from an earlier map.
                fs::remove_file(file)?;
            }
        }
        let l = &self.layout;
        // Last, so that a map cut short is not taken for a whole one.
        fs::write(
            folder.join(DESCRIPTION),
            format!(
                "width {}\nheight {}\nresolution {}\norigin_x {}\norigin_y {}\ntile {}\n",
                l.width, l.height, l.resolution, l.origin_x, l.origin_y, l.tile
            ),
        )?;
        Ok(())
    }
}

impl TileSource for PackedMap {
    fn layout(&self) -> &TileLayout {
        &self.layout
    }

    fn read(&self, column: usize, row: usize, cells: &mut Vec<i8>) -> RoboticsResult<bool> {
        let Some(packed) = self.tiles.get(row * self.layout.columns() + column) else {
            return Ok(false);
        };
        if column >= self.layout.columns() || packed.is_empty() {
            return Ok(false);
        }
        unpack(packed, self.layout.tile * self.layout.tile, cells)
            .ok_or_else(|| invalid("a packed tile is damaged"))?;
        Ok(true)
    }
}

fn tile_file(folder: &Path, column: usize, row: usize) -> PathBuf {
    folder.join(format!("tile_{column}_{row}.rle"))
}

/// A map whose tiles stay on disk until they are needed, as written by
/// [`PackedMap::save`].
#[derive(Debug, Clone)]
pub struct TileFiles {
    layout: TileLayout,
    folder: PathBuf,
}

impl TileFiles {
    /// Open a folder; reads only the description of the map.
    pub fn open(folder: impl Into<PathBuf>) -> RoboticsResult<Self> {
        let folder = folder.into();
        let text = fs::read_to_string(folder.join(DESCRIPTION))?;
        let value = |name: &str| -> RoboticsResult<&str> {
            text.lines()
                .filter_map(|line| line.split_once(' '))
                .find_map(|(key, value)| (key == name).then_some(value.trim()))
                .ok_or_else(|| invalid(format!("{DESCRIPTION} has no {name}")))
        };
        let count = |name: &str| -> RoboticsResult<usize> {
            let found = value(name)?.parse();
            found.map_err(|_| invalid(format!("{name} in {DESCRIPTION} is not a count")))
        };
        let number = |name: &str| -> RoboticsResult<f64> {
            let found = value(name)?.parse();
            found.map_err(|_| invalid(format!("{name} in {DESCRIPTION} is not a number")))
        };
        let layout = TileLayout {
            width: count("width")?,
            height: count("height")?,
            resolution: number("resolution")?,
            origin_x: number("origin_x")?,
            origin_y: number("origin_y")?,
            tile: count("tile")?,
        };
        layout.validate()?;
        Ok(Self { layout, folder })
    }
}

impl TileSource for TileFiles {
    fn layout(&self) -> &TileLayout {
        &self.layout
    }

    fn read(&self, column: usize, row: usize, cells: &mut Vec<i8>) -> RoboticsResult<bool> {
        let packed = match fs::read(tile_file(&self.folder, column, row)) {
            Ok(packed) => packed,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(false),
            Err(e) => return Err(e.into()),
        };
        unpack(&packed, self.layout.tile * self.layout.tile, cells)
            .ok_or_else(|| invalid(format!("tile {column}, {row} is damaged")))?;
        Ok(true)
    }
}

/// Draws a tiled map into a costmap, reading only the tiles under the cells
/// that are being updated. What is not on the map, or cannot be read, is
/// unknown.
///
/// The costmap needs the resolution of the map and an origin a whole number
/// of cells away from the map's; one that rolls with the robot keeps to that
/// if it starts there.
#[derive(Debug)]
pub struct TiledLayer {
    name: String,
    config: StaticLayerConfig,
    source: Arc<dyn TileSource>,
    cells: Vec<i8>,
    dirty: bool,
    failed: usize,
}

impl TiledLayer {
    /// Draw the map of `source`.
    pub fn new(source: Arc<dyn TileSource>, config: StaticLayerConfig) -> Self {
        Self {
            name: "tiled_layer".to_string(),
            config,
            source,
            cells: Vec::new(),
            dirty: true,
            failed: 0,
        }
    }

    /// Size and place of the map.
    pub fn layout(&self) -> &TileLayout {
        self.source.layout()
    }

    /// How often a tile could not be read so far. It was left unknown.
    pub fn failed_reads(&self) -> usize {
        self.failed
    }

    /// Cells from the map's corner to the costmap's.
    fn offset(&self, master: &Costmap2D) -> (i64, i64) {
        let map = self.source.layout();
        let cells = |to: f64, from: f64| ((to - from) / map.resolution).round() as i64;
        (
            cells(master.origin_x(), map.origin_x),
            cells(master.origin_y(), map.origin_y),
        )
    }
}

impl Layer for TiledLayer {
    fn name(&self) -> &str {
        &self.name
    }

    fn on_initialize(&mut self, master: &Costmap2D) -> RoboticsResult<()> {
        let map = *self.source.layout();
        if (map.resolution - master.resolution()).abs() > 1e-9 {
            return Err(invalid("a tiled map and its costmap differ in resolution"));
        }
        let (x, y) = self.offset(master);
        let off = |origin: f64, from: f64, cells: i64| {
            ((origin - from) / map.resolution - cells as f64).abs() > 1e-3
        };
        if off(master.origin_x(), map.origin_x, x) || off(master.origin_y(), map.origin_y, y) {
            return Err(invalid("a costmap must lie on the cells of its tiled map"));
        }
        self.dirty = true;
        Ok(())
    }

    fn on_origin_changed(&mut self, _master: &Costmap2D) {
        self.dirty = true;
    }

    fn update_bounds(&mut self, _robot: Pose2D, master: &Costmap2D, bounds: &mut CellBounds) {
        if std::mem::take(&mut self.dirty) {
            bounds.union(&CellBounds::full(master.width(), master.height()));
        }
    }

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        if bounds.is_empty() {
            return;
        }
        master.fill_bounds(bounds, NO_INFORMATION);
        let map = *self.source.layout();
        let (dx, dy) = self.offset(master);
        let costs = occupancy_costs(&self.config);
        // The part of the bounds that is on the map, in cells of the map.
        let clip = |from: usize, to: usize, shift: i64, size: usize| {
            let size = size as i64;
            let place = |c: usize| (c as i64 + shift).clamp(0, size) as usize;
            (place(from), place(to))
        };
        let (x0, x1) = clip(bounds.min_x, bounds.max_x, dx, map.width);
        let (y0, y1) = clip(bounds.min_y, bounds.max_y, dy, map.height);
        if x0 >= x1 || y0 >= y1 {
            return;
        }
        let width = master.width();
        for row in y0 / map.tile..y1.div_ceil(map.tile) {
            for column in x0 / map.tile..x1.div_ceil(map.tile) {
                match self.source.read(column, row, &mut self.cells) {
                    Ok(true) if self.cells.len() == map.tile * map.tile => {}
                    Ok(false) => continue,
                    _ => {
                        self.failed += 1;
                        continue;
                    }
                }
                let (left, bottom) = (column * map.tile, row * map.tile);
                let (from, to) = (x0.max(left), x1.min(left + map.tile));
                for y in y0.max(bottom)..y1.min(bottom + map.tile) {
                    let line = (y - bottom) * map.tile;
                    let source = &self.cells[line + from - left..line + to - left];
                    let start = (y as i64 - dy) as usize * width + (from as i64 - dx) as usize;
                    let target = &mut master.data_mut()[start..start + to - from];
                    for (cost, &value) in target.iter_mut().zip(source) {
                        *cost = costs[usize::from(value as u8)];
                    }
                }
            }
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::{LayeredCostmap, StaticLayer, FREE_SPACE, LETHAL_OBSTACLE};

    /// Blocks, single cells and a corner without data; sizes that are no
    /// multiple of the tile.
    fn map() -> (TileLayout, Vec<i8>) {
        let layout = TileLayout {
            width: 70,
            height: 45,
            resolution: 0.1,
            origin_x: -1.3,
            origin_y: 2.0,
            tile: 16,
        };
        let cells = (0..70 * 45)
            .map(|i| match (i % 70, i / 70) {
                (x, y) if x >= 32 && y >= 32 => -1,
                (x, y) if (x / 9 + y / 7) % 5 == 0 => 100,
                (x, y) if (x * 7 + y * 13) % 29 == 0 => 60,
                _ => 0,
            })
            .collect();
        (layout, cells)
    }

    fn check(source: impl TileSource + 'static) {
        let (layout, cells) = map();
        let mut whole = StaticLayer::from_occupancy(70, 45, &cells).unwrap();
        let whole = {
            let blank = Costmap2D::new(70, 45, 0.1, -1.3, 2.0, FREE_SPACE).unwrap();
            whole.on_initialize(&blank).unwrap();
            whole.prior().clone()
        };
        let mut window = LayeredCostmap::new(
            Costmap2D::new(30, 30, 0.1, layout.origin_x, layout.origin_y, FREE_SPACE).unwrap(),
        )
        .with_rolling_window(true);
        window
            .add_layer(TiledLayer::new(
                Arc::new(source),
                StaticLayerConfig::default(),
            ))
            .unwrap();
        // Also off the map, in part and altogether.
        for (x, y) in [
            (0.0, 3.0),
            (2.0, 4.0),
            (5.5, 6.4),
            (-2.0, 1.5),
            (40.0, 40.0),
        ] {
            window.update_map(Pose2D::new(x, y, 0.0));
            let seen = window.costmap();
            for my in 0..30 {
                for mx in 0..30 {
                    let (wx, wy) = seen.map_to_world(mx, my);
                    let expected = whole.cost_at_world(wx, wy).unwrap_or(NO_INFORMATION);
                    assert_eq!(seen.cost(mx, my), expected, "({wx}, {wy})");
                }
            }
        }
    }

    #[test]
    fn a_window_shows_the_same_as_the_whole_map() {
        let (layout, cells) = map();
        check(PackedMap::new(layout, &cells).unwrap());
    }

    #[test]
    fn tiles_come_back_from_disk() {
        let (layout, cells) = map();
        let folder =
            std::env::temp_dir().join(format!("rust_robotics_tiles_{}", std::process::id()));
        PackedMap::new(layout, &cells)
            .unwrap()
            .save(&folder)
            .unwrap();
        let files = TileFiles::open(&folder).unwrap();
        assert_eq!(*files.layout(), layout);
        check(files.clone());
        // Nothing is known of the upper right corner.
        assert!(!tile_file(&folder, 3, 2).exists());

        // A damaged tile is unknown, and counted.
        fs::write(tile_file(&folder, 0, 0), [0u8, 0xff]).unwrap();
        let mut layer = TiledLayer::new(Arc::new(files), StaticLayerConfig::default());
        let mut master = Costmap2D::new(20, 5, 0.1, -1.3, 2.0, FREE_SPACE).unwrap();
        layer.on_initialize(&master).unwrap();
        layer.update_costs(&mut master, CellBounds::full(20, 5));
        assert_eq!(layer.failed_reads(), 1);
        assert_eq!(master.cost(3, 3), NO_INFORMATION);
        assert_ne!(master.cost(17, 3), NO_INFORMATION);
        fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn runs_survive_packing() {
        let mut cells = vec![0i8; 100_000];
        cells[5] = 100;
        cells[70_000..70_200].fill(-1);
        let packed = pack(&cells);
        assert!(packed.len() < 20, "{} bytes", packed.len());
        let mut back = Vec::new();
        unpack(&packed, cells.len(), &mut back).unwrap();
        assert_eq!(back, cells);
        assert!(unpack(&packed, cells.len() - 1, &mut back).is_none());
        assert!(unpack(&packed[..packed.len() - 1], cells.len(), &mut back).is_none());
    }

    #[test]
    fn rejects_what_does_not_fit() {
        let (layout, cells) = map();
        assert!(PackedMap::new(layout, &cells[1..]).is_err());
        assert!(PackedMap::new(TileLayout { tile: 0, ..layout }, &cells).is_err());
        let packed = PackedMap::new(layout, &cells).unwrap();
        let mut layer = TiledLayer::new(Arc::new(packed), StaticLayerConfig::default());
        let other = |resolution, x| Costmap2D::new(9, 9, resolution, x, 2.0, LETHAL_OBSTACLE);
        assert!(layer.on_initialize(&other(0.05, -1.3).unwrap()).is_err());
        assert!(layer.on_initialize(&other(0.1, -1.25).unwrap()).is_err());
        assert!(layer.on_initialize(&other(0.1, 7.7).unwrap()).is_ok());
    }
}
