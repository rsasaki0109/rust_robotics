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
    /// `map_server` does. The image has to be a PGM, and the map must not be
    /// rotated.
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
        let (width, height, shades) =
            read_pgm(&data).map_err(|e| invalid(&format!("{}: {e}", image.display())))?;
        let value = |shade: f64| {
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
        Ok(Self {
            width,
            height,
            resolution,
            origin: Point2D::new(x, y),
            // An image starts at the top, a map at the bottom.
            cells: shades
                .chunks(width)
                .rev()
                .flatten()
                .map(|&s| value(s))
                .collect(),
        })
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

fn read_text(path: &Path) -> RoboticsResult<String> {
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
struct Settings(Vec<(Vec<String>, String)>);

impl Settings {
    fn parse(text: &str) -> Self {
        let mut found: Vec<(Vec<String>, String)> = Vec::new();
        let mut path: Vec<(usize, String)> = Vec::new();
        for line in text.lines() {
            let line = without_comment(line);
            let bare = line.trim();
            if bare.is_empty() || bare == "---" {
                continue;
            }
            let indent = line.len() - line.trim_start().len();
            if let Some(item) = bare.strip_prefix("- ") {
                // Belongs to the last name, which may be as far in.
                if let Some((_, value)) = found.last_mut() {
                    if !value.is_empty() {
                        value.push(',');
                    }
                    value.push_str(plain(item));
                }
                continue;
            }
            let Some((name, value)) = bare.split_once(':') else {
                continue;
            };
            path.retain(|(i, _)| *i < indent);
            path.push((indent, plain(name).to_string()));
            let names = path.iter().map(|(_, n)| n.clone()).collect();
            found.push((names, plain(value).to_string()));
        }
        Self(found)
    }

    fn get(&self, path: &[&str]) -> Option<&str> {
        let found = self.0.iter().find(|(names, _)| names == path);
        found.map(|(_, value)| value.as_str())
    }
}

fn without_comment(line: &str) -> &str {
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

fn plain(value: &str) -> &str {
    let value = value.trim();
    let within = |a: char, b: char| value.strip_prefix(a).and_then(|v| v.strip_suffix(b));
    within('"', '"')
        .or_else(|| within('\'', '\''))
        .or_else(|| within('[', ']'))
        .unwrap_or(value)
}

/// Width, height and the shades of a PGM from 0, black, to 1.
fn read_pgm(data: &[u8]) -> Result<(usize, usize, Vec<f64>), &'static str> {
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
        return Err("the image is not a PGM; other kinds, such as PNG, have to be converted");
    }
    let mut number = || word().map(|(w, at)| (w.parse::<usize>().unwrap_or(0), at));
    let (width, height) = (number()?.0, number()?.0);
    let (most, header) = number()?;
    let count = width.checked_mul(height).filter(|&n| n > 0);
    let count = count.ok_or("the image has no valid size")?;
    if most == 0 || most > 255 {
        return Err("the image must have values up to 255");
    }
    let shade = |v: usize| (v as f64 / most as f64).min(1.0);
    let shades = if kind == "P5" {
        let pixels = data.get(header + 1..).and_then(|d| d.get(..count));
        pixels
            .ok_or(ENDS)?
            .iter()
            .map(|&p| shade(p.into()))
            .collect()
    } else {
        // The count may be wrong, so memory is not asked for in advance.
        let mut shades = Vec::new();
        for _ in 0..count {
            shades.push(shade(number()?.0));
        }
        shades
    };
    Ok((width, height, shades))
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(error.contains("not a PGM"), "{error}");
        folder.write("short.pgm", b"P5 9 9 255\n123");
        assert!(read("trinary", 0, "short.pgm").is_err());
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
