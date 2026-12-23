//! Cuts a map for `map_server` into tiles that a `Navigator` reads from disk
//! as the robot goes.
//!
//!     cargo run --release -p rust_robotics --example tile_map -- MAP.yaml FOLDER
//!
//! Then start `navigator_node` with `NAVIGATOR_MAP_TILES=FOLDER`. Reads
//! binary PGM images; every pixel becomes free, occupied or unknown.

use std::{error::Error, fs, path::Path};

use rust_robotics::navigation::tiles::{PackedMap, TileLayout};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [map, folder] = &args[..] else {
        return Err("usage: tile_map MAP.yaml FOLDER".into());
    };
    let text = fs::read_to_string(map)?;
    let value = |name: &str| {
        text.lines()
            .filter_map(|line| line.split_once(':'))
            .find_map(|(key, value)| (key.trim() == name).then_some(value.trim()))
            .ok_or_else(|| format!("{map} has no {name}"))
    };
    let resolution: f64 = value("resolution")?.parse()?;
    let origin = match value("origin")? {
        // The numbers follow in lines of their own.
        "" => {
            let after = text.lines().skip_while(|l| !l.starts_with("origin:"));
            let numbers = after.skip(1).map(|l| l.trim().trim_start_matches("- "));
            numbers.take(3).collect::<Vec<_>>().join(",")
        }
        line => line.trim_matches(['[', ']']).to_string(),
    };
    let origin: Vec<f64> = origin
        .split(',')
        .map(|v| v.trim().parse())
        .collect::<Result<_, _>>()?;
    if origin.len() != 3 || origin[2] != 0.0 {
        return Err("the origin must be x, y and a yaw of 0".into());
    }
    if value("mode").is_ok_and(|m| m != "trinary") || value("negate")? != "0" {
        return Err("only trinary maps that are not negated are supported".into());
    }
    let occupied: f64 = value("occupied_thresh")?.parse()?;
    let free: f64 = value("free_thresh")?.parse()?;

    let image = value("image")?.trim_matches(['"', '\'']);
    let folder_of_map = Path::new(map).parent().unwrap_or(Path::new(""));
    let (width, height, pixels) = read_pgm(&fs::read(folder_of_map.join(image))?)?;
    // An image starts at the top, a map at the bottom.
    let cells: Vec<i8> = pixels
        .chunks(width)
        .rev()
        .flatten()
        .map(|&p| match f64::from(255 - p) / 255.0 {
            o if o > occupied => 100,
            o if o < free => 0,
            _ => -1,
        })
        .collect();
    let layout = TileLayout {
        width,
        height,
        resolution,
        origin_x: origin[0],
        origin_y: origin[1],
        // 10 m, as Navigator cuts maps itself.
        tile: (10.0 / resolution).round() as usize,
    };
    PackedMap::new(layout, &cells)?.save(folder)?;
    println!(
        "{width} x {height} cells in {} x {} tiles",
        layout.columns(),
        layout.rows()
    );
    Ok(())
}

/// Width, height and pixels of a binary PGM with one byte per pixel.
fn read_pgm(data: &[u8]) -> Result<(usize, usize, Vec<u8>), Box<dyn Error>> {
    let mut words = Vec::new();
    let mut at = 0;
    while words.len() < 4 {
        match data.get(at) {
            None => return Err("the image ends early".into()),
            Some(b'#') => at += data[at..].iter().take_while(|&&b| b != b'\n').count(),
            Some(b) if b.is_ascii_whitespace() => at += 1,
            Some(_) => {
                let word = data[at..].iter().take_while(|b| !b.is_ascii_whitespace());
                let end = at + word.count();
                words.push(String::from_utf8_lossy(&data[at..end]).into_owned());
                at = end;
            }
        }
    }
    let (width, height): (usize, usize) = (words[1].parse()?, words[2].parse()?);
    let count = width.checked_mul(height).filter(|&n| n > 0);
    let count = count.ok_or("the image has no valid size")?;
    if words[0] != "P5" || words[3] != "255" {
        return Err("the image is not a binary PGM with values up to 255".into());
    }
    let pixels = data.get(at + 1..).and_then(|d| d.get(..count));
    Ok((
        width,
        height,
        pixels.ok_or("the image ends early")?.to_vec(),
    ))
}
