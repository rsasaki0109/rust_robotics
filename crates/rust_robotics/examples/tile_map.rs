//! Cuts a map for `map_server` into tiles that a `Navigator` reads from disk
//! as the robot goes.
//!
//!     cargo run --release -p rust_robotics --example tile_map -- MAP.yaml FOLDER
//!
//! Then start `navigator_node` with `NAVIGATOR_MAP_TILES=FOLDER`. Reads PGM
//! and PNG images.

use std::error::Error;

use rust_robotics::navigation::tiles::{PackedMap, TileLayout};
use rust_robotics::navigation::MapFile;

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [map, folder] = &args[..] else {
        return Err("usage: tile_map MAP.yaml FOLDER".into());
    };
    let map = MapFile::read(map)?;
    let layout = TileLayout {
        width: map.width,
        height: map.height,
        resolution: map.resolution,
        origin_x: map.origin.x,
        origin_y: map.origin.y,
        // 10 m, as Navigator cuts maps itself.
        tile: (10.0 / map.resolution).round() as usize,
    };
    PackedMap::new(layout, &map.cells)?.save(folder)?;
    println!(
        "{} x {} cells in {} x {} tiles",
        map.width,
        map.height,
        layout.columns(),
        layout.rows()
    );
    Ok(())
}
