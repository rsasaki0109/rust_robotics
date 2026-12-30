//! Maps and zones from the files that ROS's `map_server` and Nav2 use, read
//! without either.

use std::path::{Path, PathBuf};
use std::{fs, io};

use super::zones::{SpeedUnit, Zones};
use super::*;

/// An [`OccupancyMap`] that holds its cells.
#[derive(Debug, Clone, PartialEq)]
pub struct MapFile {
    pub width: usize,
    pub height: usize,
    /// Side of a cell \[m\].
    pub resolution: f64,
    /// Corner of the first cell.
    pub origin: Point2D,
    /// `-1` for unknown, otherwise 0 to 100.
    pub cells: Vec<i8>,
}

impl MapFile {
    /// Read the YAML file of a map, or of a filter mask, and its image, as
    /// `map_server` does. The image has to be a PGM or PNG, and the map must
    /// not be rotated.
    pub fn read(yaml: impl AsRef<Path>) -> RoboticsResult<Self> {
        let yaml = yaml.as_ref();
        let named = |what: String| invalid(&format!("{}: {what}", yaml.display()));
        let settings = Settings::parse(&read_text(yaml)?);
        let text = |name: &str| {
            let value = settings.get(&[name]);
            value.ok_or_else(|| named(format!("there is no {name}")))
        };
        let number = |name: &str| {
            let value = text(name)?;
            let number = value.parse().ok().filter(|v: &f64| v.is_finite());
            number.ok_or_else(|| named(format!("{name} is not a number: '{value}'")))
        };
        let origin = text("origin")?;
        let origin: Vec<f64> = origin
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        let [x, y, yaw] = origin[..] else {
            return Err(named("the origin must be x, y and yaw".into()));
        };
        if yaw != 0.0 {
            return Err(named("the map is rotated, which is not supported".into()));
        }
        let mode = settings.get(&["mode"]).unwrap_or("trinary");
        let negate = matches!(text("negate")?, "1" | "true" | "True");
        // Only these modes look at them.
        let (occupied, free) = match mode {
            "trinary" | "scale" => (number("occupied_thresh")?, number("free_thresh")?),
            "raw" => (0.0, 0.0),
            other => return Err(named(format!("unknown mode '{other}'"))),
        };
        let resolution = number("resolution")?;
        let image = beside(yaml, text("image")?);
        let data = fs::read(&image).map_err(|e| unreadable(&image, &e))?;
        let value = |shade: f64, opaque: bool| {
            if !opaque && mode != "raw" {
                return -1;
            }
            let dark = if negate { shade } else { 1.0 - shade };
            match mode {
                "raw" => match (shade * 255.0).round() {
                    v if v <= 100.0 => v as i8,
                    _ => -1,
                },
                _ if dark >= occupied => 100,
                _ if dark <= free => 0,
                "scale" => ((dark - free) / (occupied - free) * 100.0).round_ties_even() as i8,
                _ => -1,
            }
        };
        let (width, height, mut cells) = if data.starts_with(PNG) {
            read_png(&data, value)
        } else {
            read_pgm(&data, value).map_err(String::from)
        }
        .map_err(|e| invalid(&format!("{}: {e}", image.display())))?;
        // An image starts at the top, a map at the bottom.
        for y in 0..height / 2 {
            let (upper, lower) = cells.split_at_mut((height - 1 - y) * width);
            upper[y * width..][..width].swap_with_slice(&mut lower[..width]);
        }
        Ok(Self {
            width,
            height,
            resolution,
            origin: Point2D::new(x, y),
            cells,
        })
    }

    /// Write a YAML file for `map_server`, and the image next to it as PGM. Cells
    /// are written as occupied, free or unknown.
    pub fn write(&self, yaml: impl AsRef<Path>) -> RoboticsResult<()> {
        let yaml = yaml.as_ref();
        let image = yaml.with_extension("pgm");
        let name = image.file_name().unwrap_or_default().to_string_lossy();
        let (text, data) = self.to_files(&name)?;
        let failed = |path: &Path, e: &io::Error| invalid(&format!("{}: {e}", path.display()));
        fs::write(&image, data).map_err(|e| failed(&image, &e))?;
        fs::write(yaml, text).map_err(|e| failed(yaml, &e))
    }

    /// What [`write`](Self::write) puts into the YAML file and into the image, which
    /// will be called `image`.
    pub fn to_files(&self, image: &str) -> RoboticsResult<(String, Vec<u8>)> {
        if self.width == 0 || self.cells.len() != self.width * self.height {
            return Err(invalid("the map has another number of cells than its size"));
        }
        let mut data = format!("P5\n{} {}\n255\n", self.width, self.height).into_bytes();
        for row in self.cells.chunks(self.width).rev() {
            data.extend(row.iter().map(|c| match c {
                65.. => 0,
                0..=19 => 254,
                _ => 205,
            }));
        }
        let text = format!(
            "image: {image}\nmode: trinary\nresolution: {}\norigin: [{}, {}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
            self.resolution, self.origin.x, self.origin.y
        );
        Ok((text, data))
    }

    /// As [`Navigator::new`] and [`Zones`] take it.
    pub fn map(&self) -> OccupancyMap<'_> {
        OccupancyMap {
            width: self.width,
            height: self.height,
            resolution: self.resolution,
            origin: self.origin,
            cells: &self.cells,
        }
    }
}

/// The zones of a parameter file made for Nav2: every
/// `costmap_filter_info_server` in it with the mask that a map server
/// publishes under its `mask_topic`. Paths are taken from the folder of the
/// file.
pub(super) fn zones_of_nav2(yaml: &Path) -> RoboticsResult<Zones> {
    let named = |what: String| invalid(&format!("{}: {what}", yaml.display()));
    let settings = Settings::parse(&read_text(yaml)?);
    // A node's parameters are those under its name.
    let nodes = |parameter: &str| -> Vec<Vec<String>> {
        let ends = ["ros__parameters", parameter];
        let found = settings
            .0
            .iter()
            .filter(|(path, _)| path.ends_with(&ends.map(String::from)));
        found
            .map(|(path, _)| path[..path.len() - 1].to_vec())
            .collect()
    };
    let value = |node: &[String], parameter: &str| {
        let mut path: Vec<&str> = node.iter().map(String::as_str).collect();
        path.push(parameter);
        settings.get(&path)
    };
    let bare = |topic: &str| topic.trim_start_matches('/').to_string();
    let mut zones = Zones::new();
    let filters = nodes("mask_topic");
    if filters.is_empty() {
        return Err(named(
            "no costmap_filter_info_server in it has a mask_topic".into(),
        ));
    }
    for filter in filters {
        let name = filter[..filter.len() - 1].join("/");
        let topic = bare(value(&filter, "mask_topic").unwrap_or_default());
        let servers = nodes("topic_name");
        let server = servers
            .iter()
            .find(|s| value(s, "topic_name").map(bare).as_ref() == Some(&topic));
        let file = server.and_then(|s| value(s, "yaml_filename"));
        let file = file.filter(|f| !f.is_empty()).ok_or_else(|| {
            named(format!(
                "no map server in it has a yaml_filename for the mask '{topic}' of {name}"
            ))
        })?;
        let mask = MapFile::read(beside(yaml, file))?;
        let number = |parameter: &str, default: f64| match value(&filter, parameter) {
            None => Ok(default),
            Some(v) => v
                .parse::<f64>()
                .map_err(|_| named(format!("{parameter} of {name} is not a number: '{v}'"))),
        };
        // The defaults of Nav2.
        let (base, multiplier) = (number("base", 0.0)?, number("multiplier", 1.0)?);
        let unit = match value(&filter, "type").unwrap_or("0") {
            "0" => {
                zones.add_keep_out(&mask.map())?;
                continue;
            }
            "1" => SpeedUnit::Percent,
            "2" => SpeedUnit::MetresPerSecond,
            other => {
                return Err(named(format!(
                    "{name} is a filter of type {other}; only 0 (keepout), 1 and 2 (speed limits) are supported"
                )))
            }
        };
        zones.add_speed_limits(&mask.map(), base, multiplier, unit)?;
    }
    Ok(zones)
}

pub(super) fn read_text(path: &Path) -> RoboticsResult<String> {
    fs::read_to_string(path).map_err(|e| unreadable(path, &e))
}

fn unreadable(path: &Path, error: &io::Error) -> RoboticsError {
    RoboticsError::IoError(io::Error::new(
        error.kind(),
        format!("{}: {error}", path.display()),
    ))
}

fn beside(file: &Path, other: &str) -> PathBuf {
    file.parent().unwrap_or(Path::new("")).join(other)
}

/// The single values of a YAML file, with the names that lead to them. Knows
/// as much of YAML as parameter files need: mappings, scalars and lists,
/// whose items are joined with commas.
pub(super) struct Settings(pub(super) Vec<(Vec<String>, String)>);

impl Settings {
    pub(super) fn parse(text: &str) -> Self {
        let found = lines(text).into_iter();
        Self(found.map(|l| (l.path, plain(&l.value).into())).collect())
    }

    fn get(&self, path: &[&str]) -> Option<&str> {
        let found = self.0.iter().find(|(names, _)| names == path);
        found.map(|(_, value)| value.as_str())
    }
}

/// A name in a YAML file.
#[derive(Debug, Clone)]
pub(super) struct Line {
    /// Those that lead to it, and itself.
    pub(super) path: Vec<String>,
    /// As it is written, in quotes or brackets if it is. A list with an item in
    /// each line is written in one here.
    pub(super) value: String,
    /// From 1.
    pub(super) number: usize,
}

pub(super) fn lines(text: &str) -> Vec<Line> {
    let mut found: Vec<Line> = Vec::new();
    let mut path: Vec<(usize, String)> = Vec::new();
    // The value of the last name goes on in the next line.
    let mut open = false;
    // Text whose lines are further in than this belongs to the last name.
    let mut block: Option<usize> = None;
    for (k, line) in text.lines().enumerate() {
        let line = without_comment(line);
        let bare = line.trim();
        if bare.is_empty() || bare == "---" {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        if let Some(last) = found.last_mut() {
            if open {
                last.value.push(' ');
                last.value.push_str(bare);
                open = goes_on(&last.value);
                continue;
            }
            if block.is_some_and(|b| indent > b) {
                last.value.push(' ');
                last.value.push_str(bare);
                continue;
            }
        }
        block = None;
        if bare == "-" || bare.starts_with("- ") {
            // Belongs to the last name, which may be as far in.
            if let Some(last) = found.last_mut() {
                let item = bare[1..].trim();
                let before = last.value.strip_suffix(']').unwrap_or("[");
                let comma = if before == "[" { "" } else { ", " };
                last.value = format!("{before}{comma}{item}]");
            }
            continue;
        }
        let named = bare.split_once(':');
        let Some((name, value)) = named.filter(|_| !bare.starts_with(['[', '{'])) else {
            // The value may begin below its name.
            if let Some(last) = found.last_mut().filter(|l| l.value.is_empty()) {
                last.value = bare.to_string();
                open = goes_on(bare);
            }
            continue;
        };
        path.retain(|(i, _)| *i < indent);
        path.push((indent, plain(name).to_string()));
        let value = value.trim();
        open = goes_on(value);
        if value.starts_with(['|', '>']) {
            block = Some(indent);
        }
        found.push(Line {
            path: path.iter().map(|(_, n)| n.clone()).collect(),
            value: value.to_string(),
            number: k + 1,
        });
    }
    let mut all = Vec::new();
    found.into_iter().for_each(|l| spread(l, &mut all));
    all
}

/// Mappings within one line are like those over several.
fn spread(line: Line, all: &mut Vec<Line>) {
    let inside = line.value.strip_prefix('{');
    let Some(inside) = inside.and_then(|v| v.strip_suffix('}')) else {
        all.push(line);
        return;
    };
    let below: Vec<Line> = items(inside)
        .iter()
        .filter_map(|item| item.split_once(':'))
        .map(|(name, value)| Line {
            path: [&line.path[..], &[plain(name).to_string()]].concat(),
            value: value.trim().to_string(),
            number: line.number,
        })
        .collect();
    all.push(Line {
        value: String::new(),
        ..line
    });
    below.into_iter().for_each(|l| spread(l, all));
}

/// What commas separate, outside of quotes and further brackets.
pub(super) fn items(list: &str) -> Vec<&str> {
    let (mut found, mut start) = (Vec::new(), 0);
    let (mut deep, mut quote) = (0, None);
    for (i, c) in list.char_indices() {
        match (quote, c) {
            (Some(q), _) if c == q => quote = None,
            (Some(_), _) => {}
            (None, '"' | '\'') => quote = Some(c),
            (None, '[' | '{') => deep += 1,
            (None, ']' | '}') => deep -= 1,
            (None, ',') if deep == 0 => {
                found.push(list[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    found.push(list[start..].trim());
    // There may be a comma after the last one.
    if found.last() == Some(&"") {
        found.pop();
    }
    found
}

/// Whether a list or text begins here that does not end.
fn goes_on(value: &str) -> bool {
    let more = |a: char, b: char| value.matches(a).count() > value.matches(b).count();
    match value.chars().next() {
        Some('[') => more('[', ']'),
        Some('{') => more('{', '}'),
        Some(quote @ ('"' | '\'')) => value.matches(quote).count() == 1,
        _ => false,
    }
}

pub(super) fn without_comment(line: &str) -> &str {
    let mut quote = None;
    let mut before = ' ';
    for (i, c) in line.char_indices() {
        match quote {
            Some(q) if c == q => quote = None,
            Some(_) => {}
            None if c == '"' || c == '\'' => quote = Some(c),
            None if c == '#' && before.is_whitespace() => return &line[..i],
            None => {}
        }
        before = c;
    }
    line
}

pub(super) fn plain(value: &str) -> &str {
    let value = value.trim();
    let within = |a: char, b: char| value.strip_prefix(a).and_then(|v| v.strip_suffix(b));
    within('"', '"')
        .or_else(|| within('\'', '\''))
        .or_else(|| within('[', ']'))
        .unwrap_or(value)
}

/// Width, height and cells, from the top. The cells are made of the shade, from
/// 0, black, to 1, and whether nothing shines through.
type Image = (usize, usize, Vec<i8>);

/// How a PNG starts.
const PNG: &[u8] = b"\x89PNG\r\n\x1a\n";

fn read_png(data: &[u8], value: impl Fn(f64, bool) -> i8) -> Result<Image, String> {
    // Maps may be large; the size is checked below.
    let limits = png::Limits { bytes: usize::MAX };
    let mut decoder = png::Decoder::new_with_limits(data, limits);
    // No palettes, and at least 8 bits.
    decoder.set_transformations(png::Transformations::EXPAND);
    let mut reader = decoder.read_info().map_err(|e| e.to_string())?;
    let (width, height) = (reader.info().width as usize, reader.info().height as usize);
    // Packed data grows no more than 1032 times, so do not believe a header
    // that says so and ask for memory.
    let raw = reader.info().raw_bytes().saturating_sub(height);
    if raw / 1100 > data.len() {
        return Err("the image ends early".into());
    }
    let mut pixels = vec![0; reader.output_buffer_size()];
    let frame = reader.next_frame(&mut pixels).map_err(|e| e.to_string())?;
    let samples = frame.color_type.samples();
    let bytes = frame.buffer_size() / (width * height * samples);
    let sample = |pixel: &[u8], k: usize| match bytes {
        1 => u32::from(pixel[k]) * 257,
        _ => u32::from(u16::from_be_bytes([pixel[2 * k], pixel[2 * k + 1]])),
    };
    let cells = pixels[..frame.buffer_size()]
        .chunks_exact(samples * bytes)
        .map(|pixel| {
            let grey = match samples {
                1 | 2 => sample(pixel, 0),
                // As the image library of map_server weighs them.
                _ => {
                    let [r, g, b] = [0, 1, 2].map(|k| sample(pixel, k));
                    (299 * r + 587 * g + 114 * b + 500) / 1000
                }
            };
            let clear = samples % 2 == 0 && sample(pixel, samples - 1) < 65535;
            // It keeps 8 bits.
            value(f64::from(grey / 257) / 255.0, !clear)
        })
        .collect();
    Ok((width, height, cells))
}

fn read_pgm(data: &[u8], value: impl Fn(f64, bool) -> i8) -> Result<Image, &'static str> {
    const ENDS: &str = "the image ends early";
    let mut at = 0;
    let mut word = || {
        loop {
            match data.get(at) {
                None => return Err(ENDS),
                Some(b'#') => at += data[at..].iter().take_while(|&&b| b != b'\n').count(),
                Some(b) if b.is_ascii_whitespace() => at += 1,
                Some(_) => break,
            }
        }
        let start = at;
        at += data[at..]
            .iter()
            .take_while(|b| !b.is_ascii_whitespace())
            .count();
        Ok((std::str::from_utf8(&data[start..at]).unwrap_or(""), at))
    };
    let kind = word()?.0;
    if kind != "P5" && kind != "P2" {
        return Err("the image is neither a PGM nor a PNG; other kinds have to be converted");
    }
    let mut number = || word().map(|(w, at)| (w.parse::<usize>().unwrap_or(0), at));
    let (width, height) = (number()?.0, number()?.0);
    let (most, header) = number()?;
    let count = width.checked_mul(height).filter(|&n| n > 0);
    let count = count.ok_or("the image has no valid size")?;
    if most == 0 || most > 255 {
        return Err("the image must have values up to 255");
    }
    let cell = |v: usize| value((v as f64 / most as f64).min(1.0), true);
    let cells = if kind == "P5" {
        let pixels = data.get(header + 1..).and_then(|d| d.get(..count));
        pixels
            .ok_or(ENDS)?
            .iter()
            .map(|&p| cell(p.into()))
            .collect()
    } else {
        // The count may be wrong, so memory is not asked for in advance.
        let mut cells = Vec::new();
        for _ in 0..count {
            cells.push(cell(number()?.0));
        }
        cells
    };
    Ok((width, height, cells))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_are_read_however_they_are_written() {
        let text = "a:\n  - 1 # one\n  - 'x, y'\nb: {c: 2, d: {e: [3, 4]}}\nf:\n  [5,\n   6]\ng: |\n  7: 8\nh: \"9\n  10\"\n";
        let found = lines(text).into_iter();
        let found: Vec<_> = found
            .map(|l| (l.path.join("."), l.value, l.number))
            .collect();
        let expected = [
            ("a", "[1, 'x, y']", 1),
            ("b", "", 4),
            ("b.c", "2", 4),
            ("b.d", "", 4),
            ("b.d.e", "[3, 4]", 4),
            ("f", "[5, 6]", 5),
            ("g", "| 7: 8", 8),
            ("h", "\"9 10\"", 10),
        ];
        let expected = expected.map(|(n, v, k)| (n.to_string(), v.to_string(), k));
        assert_eq!(found, expected);
        assert_eq!(items("1, [2, 3], 'a, b',"), ["1", "[2, 3]", "'a, b'"]);
    }

    /// A folder that goes away again.
    struct Folder(PathBuf);

    impl Folder {
        fn new(name: &str) -> Self {
            let name = format!("rust_robotics_{name}_{}", std::process::id());
            let path = std::env::temp_dir().join(name);
            fs::create_dir_all(&path).unwrap();
            Self(path)
        }

        fn write(&self, name: &str, data: impl AsRef<[u8]>) -> PathBuf {
            let path = self.0.join(name);
            fs::write(&path, data).unwrap();
            path
        }
    }

    impl Drop for Folder {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    // The rules were checked against the map_server of ROS 2 Jazzy.
    #[test]
    fn reads_maps_as_the_map_server_does() {
        let folder = Folder::new("maps");
        let image: Vec<u8> = [
            &b"P5\n# by hand\n3 2\n255\n"[..],
            &[0, 100, 128, 205, 220, 254],
        ]
        .concat();
        folder.write("m.pgm", image);
        folder.write("m2.pgm", "P2 3 2 255\n0 100 128\n205 220 254\n");
        let read = |mode: &str, negate: u8, image: &str| {
            let text = format!(
                "image: \"{image}\"  # the picture\nmode: {mode}\nresolution: 0.05\norigin:\n- -1.0\n- 2.5\n- 0\nnegate: {negate}\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
            );
            MapFile::read(folder.write("m.yaml", text))
        };
        let map = read("trinary", 0, "m.pgm").unwrap();
        assert_eq!((map.width, map.height, map.resolution), (3, 2, 0.05));
        assert_eq!(map.origin, Point2D::new(-1.0, 2.5));
        assert_eq!(map.cells, [-1, 0, 0, 100, -1, -1]);
        assert_eq!(read("trinary", 0, "m2.pgm").unwrap(), map);
        let scale = read("scale", 0, "m.pgm").unwrap().cells;
        assert_eq!(scale, [0, 0, 0, 100, 91, 67]);
        assert_eq!(
            read("raw", 0, "m.pgm").unwrap().cells,
            [-1, -1, -1, 0, 100, -1]
        );
        assert_eq!(
            read("trinary", 1, "m.pgm").unwrap().cells,
            [100, 100, 100, 0, -1, -1]
        );
        let error = read("trinary", 0, "none.pgm").unwrap_err().to_string();
        assert!(error.contains("none.pgm"), "{error}");
        folder.write("m.png", b"\x89PNG\r\n");
        let error = read("trinary", 0, "m.png").unwrap_err().to_string();
        assert!(error.contains("m.png"), "{error}");
        folder.write("short.pgm", b"P5 9 9 255\n123");
        assert!(read("trinary", 0, "short.pgm").is_err());
    }

    fn png(width: u32, colour: png::ColorType, depth: png::BitDepth, data: &[u8]) -> Vec<u8> {
        let mut file = Vec::new();
        let mut encoder = png::Encoder::new(&mut file, width, 1);
        encoder.set_color(colour);
        encoder.set_depth(depth);
        if colour == png::ColorType::Indexed {
            encoder.set_palette(vec![0, 0, 0, 250, 250, 250, 128, 128, 128]);
        }
        let mut writer = encoder.write_header().unwrap();
        writer.write_image_data(data).unwrap();
        writer.finish().unwrap();
        file
    }

    // The rules were found by comparing with the map_server of ROS 2 Jazzy.
    #[test]
    fn reads_png_images_as_the_map_server_does() {
        use png::{BitDepth::*, ColorType::*};
        let folder = Folder::new("png");
        let read = |mode: &str, image: &[u8]| {
            folder.write("m.png", image);
            let text = format!("image: m.png\nmode: {mode}\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
            MapFile::read(folder.write("m.yaml", text))
        };
        let cells = |mode: &str, image: &[u8]| read(mode, image).unwrap().cells;
        let grey = png(4, Grayscale, Eight, &[0, 100, 205, 254]);
        assert_eq!(cells("trinary", &grey), [100, -1, -1, 0]);
        assert_eq!(cells("raw", &grey), [0, 100, -1, -1]);
        // Colours are weighed; the second is 109.999, which counts as 110.
        let colours = png(3, Rgb, Eight, &[255, 0, 0, 187, 70, 114, 0, 255, 0]);
        assert_eq!(cells("raw", &colours), [76, -1, -1]);
        assert_eq!(cells("scale", &colours), [100, 82, 48]);
        // What is not opaque is unknown, but not in raw mode.
        let clear = png(3, GrayscaleAlpha, Eight, &[0, 255, 0, 254, 9, 0]);
        assert_eq!(cells("trinary", &clear), [100, -1, -1]);
        assert_eq!(cells("raw", &clear), [0, 0, 9]);
        let palette = png(4, Indexed, Two, &[0b00_01_10_00]);
        assert_eq!(cells("trinary", &palette), [100, 0, -1, 100]);
        // 30 * 257 - 1 is not yet 30.
        let wide = png(2, Grayscale, Sixteen, &[0x1e, 0x1d, 0x1e, 0x1e]);
        assert_eq!(cells("raw", &wide), [29, 30]);

        assert!(read("raw", &grey[..grey.len() / 2]).is_err());
        // A header that asks for far more memory than there is data for.
        let mut header = b"IHDR\x40\0\0\0\x40\0\0\0\x08\0\0\0\0".to_vec();
        let mut crc = !0u32;
        for &byte in &header {
            crc ^= u32::from(byte);
            for _ in 0..8 {
                crc = (crc >> 1) ^ (0xedb8_8320 & (crc & 1).wrapping_neg());
            }
        }
        header.extend((!crc).to_be_bytes());
        let huge = [PNG, &[0, 0, 0, 13], &header, &grey[33..]].concat();
        let error = read("raw", &huge).unwrap_err().to_string();
        assert!(error.contains("ends early"), "{error}");
    }

    #[test]
    fn reads_the_filters_of_a_nav2_parameter_file() {
        let folder = Folder::new("filters");
        for name in ["keepout", "speed"] {
            folder.write(&format!("{name}.pgm"), b"P5 2 1 255\n\x00\x80");
            let text = format!("image: {name}.pgm\nresolution: 1.0\norigin: [0.0, 0.0, 0.0]\nnegate: 0\nmode: scale\noccupied_thresh: 1.0\nfree_thresh: 0.0\n");
            folder.write(&format!("{name}.yaml"), text);
        }
        let params = r#"
bt_navigator:
  ros__parameters:
    type: something else
/robot:
  keepout_info_server:
    ros__parameters:
      type: 0
      filter_info_topic: "/keepout_info"
      mask_topic: "/keepout_mask"
      base: 0.0
      multiplier: 1.0
  keepout_mask_server:
    ros__parameters:
      topic_name: "keepout_mask"
      yaml_filename: "keepout.yaml"
speed_info_server:
  ros__parameters:
    type: 1
    mask_topic: /speed_mask # percent
    base: 100.0
    multiplier: -1.0
speed_mask_server:
  ros__parameters:
    topic_name: /speed_mask
    yaml_filename: 'speed.yaml'
"#;
        let zones = Zones::from_nav2(folder.write("params.yaml", params)).unwrap();
        let (left, right) = (Point2D::new(0.5, 0.5), Point2D::new(1.5, 0.5));
        assert_eq!(
            (zones.is_closed(left), zones.is_closed(right)),
            (true, false)
        );
        // 100 leaves nothing, which means no limit; 50 is half the speed.
        assert_eq!(zones.speed_limit(left, 0.4), None);
        assert_eq!(zones.speed_limit(right, 0.4), Some(0.2));

        let error = |text: String| {
            let error = Zones::from_nav2(folder.write("bad.yaml", text)).unwrap_err();
            error.to_string()
        };
        let other = error(params.replace("type: 1", "type: 3"));
        assert!(
            other.contains("speed_info_server is a filter of type 3"),
            "{other}"
        );
        let other = error(params.replace("topic_name: /speed_mask", "topic_name: /other"));
        assert!(other.contains("'speed_mask'"), "{other}");
        assert!(error("a: 1".into()).contains("mask_topic"));
    }
}
