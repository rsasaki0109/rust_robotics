//! Reads the points of 3D maps and scans from the files that they come in: PCD,
//! PLY, LAS and plain text. Colours and all else are left out.
//!
//! ```
//! let file = b"ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\n\
//! property float y\nproperty float z\nend_header\n0 1 2\n3 4 5.5\n";
//! let points = rust_robotics_core::point_cloud_file::read(file).unwrap();
//! assert_eq!((points.len(), points[1].z), (2, 5.5));
//! ```

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::{Point3D, RoboticsError, RoboticsResult};

/// More bytes than this is no number and no list of them.
const LONGEST_HEADER: usize = 1 << 16;

/// The points of a file, whatever format it is in. Those that are not finite are
/// left out. The PCD formats ascii, binary and binary_compressed can be read, PLY
/// in ascii and binary, LAS but not the compressed LAZ, and text with x, y and z at
/// the start of each line, with a space, a comma or a semicolon between them.
pub fn read(file: &[u8]) -> RoboticsResult<Vec<Point3D>> {
    let mut points = if file.starts_with(b"LASF") {
        las(file)?
    } else if file.starts_with(b"ply\n") || file.starts_with(b"ply\r") {
        ply(file)?
    } else if is_pcd(file) {
        pcd(file)?
    } else {
        text(file)?
    };
    points.retain(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
    if points.is_empty() {
        return Err(wrong("there are no points in it"));
    }
    Ok(points)
}

fn wrong(why: &str) -> RoboticsError {
    RoboticsError::InvalidParameter(why.into())
}

fn short() -> RoboticsError {
    wrong("the file ends before its last point")
}

fn bytes<const N: usize>(file: &[u8], at: usize) -> RoboticsResult<[u8; N]> {
    let part = file.get(at..at.checked_add(N).ok_or_else(short)?);
    part.and_then(|b| b.try_into().ok()).ok_or_else(short)
}

/// A line, and where the next one starts.
fn line(file: &[u8], at: usize) -> Option<(&str, usize)> {
    let rest = file.get(at..).filter(|rest| !rest.is_empty())?;
    let end = rest.iter().take(LONGEST_HEADER).position(|b| *b == b'\n');
    let next = end.map_or(file.len(), |end| at + end + 1);
    let line = &rest[..end.unwrap_or(rest.len().min(LONGEST_HEADER))];
    Some((core::str::from_utf8(line).unwrap_or("").trim(), next))
}

/// How a number is kept.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Signed(usize),
    Unsigned(usize),
    Float(usize),
}

impl Kind {
    fn size(self) -> usize {
        match self {
            Self::Signed(n) | Self::Unsigned(n) | Self::Float(n) => n,
        }
    }

    fn read(self, file: &[u8], at: usize, big: bool) -> RoboticsResult<f64> {
        let mut raw = [0; 8];
        let n = self.size();
        let part = file.get(at..at.checked_add(n).ok_or_else(short)?);
        raw[..n].copy_from_slice(part.ok_or_else(short)?);
        if big {
            raw[..n].reverse();
        }
        let all = u64::from_le_bytes(raw);
        Ok(match self {
            Self::Float(4) => f64::from(f32::from_bits(all as u32)),
            Self::Float(_) => f64::from_bits(all),
            Self::Unsigned(_) => all as f64,
            Self::Signed(n) => {
                let unused = 64 - 8 * n as u32;
                (((all << unused) as i64) >> unused) as f64
            }
        })
    }
}

/// Where x, y and z are in each of the points, which are `stride` apart.
struct Layout {
    at: [(usize, Kind); 3],
    stride: usize,
    big: bool,
}

impl Layout {
    fn read(&self, file: &[u8], count: usize) -> RoboticsResult<Vec<Point3D>> {
        if too_many(count, self.stride, file.len()) {
            return Err(short());
        }
        (0..count)
            .map(|k| {
                let one = |n: usize| {
                    let (at, kind) = self.at[n];
                    kind.read(file, k * self.stride + at, self.big)
                };
                Ok(Point3D::new(one(0)?, one(1)?, one(2)?))
            })
            .collect()
    }
}

/// So many points of this size do not fit into `size` bytes.
fn too_many(count: usize, each: usize, size: usize) -> bool {
    count.checked_mul(each).map_or(true, |all| all > size)
}

/// Numbers in the columns `at` of each line.
fn columns(file: &[u8], from: usize, count: usize, at: [usize; 3]) -> RoboticsResult<Vec<Point3D>> {
    let mut points = Vec::new();
    let mut next = from;
    while points.len() < count {
        let (words, after) = line(file, next).ok_or_else(short)?;
        next = after;
        if words.is_empty() {
            continue;
        }
        let one = |n: usize| {
            let word = words.split_whitespace().nth(at[n]);
            // As PCL writes what is not a number.
            word.and_then(|w| w.parse::<f64>().ok())
                .ok_or_else(|| wrong(&format!("point {} is no three numbers", points.len() + 1)))
        };
        points.push(Point3D::new(one(0)?, one(1)?, one(2)?));
    }
    Ok(points)
}

fn is_pcd(file: &[u8]) -> bool {
    let mut at = 0;
    while let Some((words, next)) = line(file, at) {
        if !words.is_empty() && !words.starts_with('#') {
            return words.starts_with("VERSION") || words.starts_with("FIELDS");
        }
        at = next;
    }
    false
}

fn pcd(file: &[u8]) -> RoboticsResult<Vec<Point3D>> {
    let (mut fields, mut sizes, mut types, mut counts): (Vec<String>, Vec<usize>, _, Vec<usize>) =
        (Vec::new(), Vec::new(), Vec::<String>::new(), Vec::new());
    let (mut width, mut height, mut points) = (0, 1, None);
    let mut at = 0;
    let data = loop {
        let header = line(file, at).filter(|_| at < LONGEST_HEADER);
        let (words, next) = header.ok_or_else(|| wrong("the PCD header has no DATA line"))?;
        at = next;
        let mut words = words.split_whitespace();
        let name = words.next().unwrap_or("#");
        let values: Vec<String> = words.map(Into::into).collect();
        let numbers = || -> RoboticsResult<Vec<usize>> {
            let each = values.iter().map(|v| v.parse().ok());
            each.collect::<Option<_>>()
                .ok_or_else(|| wrong(&format!("the PCD header has a bad {name} line")))
        };
        let first = || numbers().map(|n| n.first().copied().unwrap_or(0));
        match name {
            "FIELDS" => fields.clone_from(&values),
            "SIZE" => sizes = numbers()?,
            "TYPE" => types.clone_from(&values),
            "COUNT" => counts = numbers()?,
            "WIDTH" => width = first()?,
            "HEIGHT" => height = first()?,
            "POINTS" => points = Some(first()?),
            "DATA" => break values.first().cloned().unwrap_or_default(),
            _ => {}
        }
    };
    let grid = || width.checked_mul(height).ok_or_else(short);
    let count: usize = points.map_or_else(grid, Ok)?;
    if counts.is_empty() {
        counts = alloc::vec![1; fields.len()];
    }
    if fields.len() != sizes.len() || fields.len() != types.len() || fields.len() != counts.len() {
        return Err(wrong(
            "FIELDS, SIZE, TYPE and COUNT of the PCD header do not match",
        ));
    }
    // Column, place in a point and kind of each.
    let (mut column, mut place) = (0, 0usize);
    let mut found = [None; 3];
    for (k, name) in fields.iter().enumerate() {
        if let Some(n) = ["x", "y", "z"].iter().position(|w| w == name) {
            let kind = match (&types[k][..], sizes[k]) {
                ("F", n @ (4 | 8)) => Kind::Float(n),
                ("I", n @ (1 | 2 | 4 | 8)) => Kind::Signed(n),
                ("U", n @ (1 | 2 | 4 | 8)) => Kind::Unsigned(n),
                _ => return Err(wrong(&format!("field {name} is of an unknown type"))),
            };
            found[n] = Some((column, place, kind));
        }
        column += counts[k];
        let wide = sizes[k].checked_mul(counts[k]).ok_or_else(short)?;
        place = place.checked_add(wide).ok_or_else(short)?;
    }
    let [Some(x), Some(y), Some(z)] = found else {
        return Err(wrong("the file has no fields x, y and z"));
    };
    let layout = |stride| Layout {
        at: [x, y, z].map(|f| (f.1, f.2)),
        stride,
        big: false,
    };
    match &data[..] {
        "ascii" => columns(file, at, count, [x.0, y.0, z.0]),
        "binary" => layout(place).read(&file[at..], count),
        "binary_compressed" => {
            let packed = u32::from_le_bytes(bytes(file, at)?) as usize;
            let size = u32::from_le_bytes(bytes(file, at + 4)?) as usize;
            let packed = file[at + 8..].get(..packed).ok_or_else(short)?;
            let all = unpack(packed, size)?;
            if too_many(count, place, all.len()) {
                return Err(short());
            }
            // All of a field after one another, then the next field.
            let one = |k: usize, f: (usize, usize, Kind)| {
                f.2.read(&all, f.1 * count + k * f.2.size(), false)
            };
            (0..count)
                .map(|k| Ok(Point3D::new(one(k, x)?, one(k, y)?, one(k, z)?)))
                .collect()
        }
        other => Err(wrong(&format!("PCD data of kind '{other}' cannot be read"))),
    }
}

/// Undo LZF, the compression in PCD files.
fn unpack(packed: &[u8], size: usize) -> RoboticsResult<Vec<u8>> {
    let bad = || wrong("the compressed points are damaged");
    // A byte becomes no more than 264.
    if size > packed.len().saturating_mul(264) {
        return Err(bad());
    }
    let mut out = Vec::with_capacity(size);
    let mut at = 0;
    let mut next = || {
        at += 1;
        packed.get(at - 1).map(|b| *b as usize)
    };
    while let Some(control) = next() {
        if control < 32 {
            for _ in 0..=control {
                out.push(next().ok_or_else(bad)? as u8);
            }
        } else {
            let mut long = control >> 5;
            if long == 7 {
                long += next().ok_or_else(bad)?;
            }
            let back = ((control & 31) << 8) + next().ok_or_else(bad)? + 1;
            let from = out.len().checked_sub(back).ok_or_else(bad)?;
            for k in from..from + long + 2 {
                out.push(out[k]);
            }
        }
        if out.len() > size {
            return Err(bad());
        }
    }
    if out.len() == size {
        Ok(out)
    } else {
        Err(bad())
    }
}

fn ply(file: &[u8]) -> RoboticsResult<Vec<Point3D>> {
    /// Name, how many, and the properties: name and kind, none for a list.
    struct Element {
        name: String,
        count: usize,
        properties: Vec<(String, Option<Kind>)>,
    }
    let (mut elements, mut format): (Vec<Element>, String) = (Vec::new(), String::new());
    let (_, mut at) = line(file, 0).ok_or_else(short)?;
    loop {
        let header = line(file, at).filter(|_| at < LONGEST_HEADER);
        let (words, next) = header.ok_or_else(|| wrong("the PLY header does not end"))?;
        at = next;
        let words: Vec<&str> = words.split_whitespace().collect();
        let bad = || {
            wrong(&format!(
                "the PLY header has a bad line: {}",
                words.join(" ")
            ))
        };
        match words[..] {
            ["format", kind, ..] => format = kind.into(),
            ["element", name, count] => elements.push(Element {
                name: name.into(),
                count: count.parse().map_err(|_| bad())?,
                properties: Vec::new(),
            }),
            ["property", "list", _, _, name] => {
                let element = elements.last_mut().ok_or_else(bad)?;
                element.properties.push((name.into(), None));
            }
            ["property", kind, name] => {
                let kind = match kind {
                    "char" | "int8" => Kind::Signed(1),
                    "uchar" | "uint8" => Kind::Unsigned(1),
                    "short" | "int16" => Kind::Signed(2),
                    "ushort" | "uint16" => Kind::Unsigned(2),
                    "int" | "int32" => Kind::Signed(4),
                    "uint" | "uint32" => Kind::Unsigned(4),
                    "float" | "float32" => Kind::Float(4),
                    "double" | "float64" => Kind::Float(8),
                    _ => return Err(bad()),
                };
                let element = elements.last_mut().ok_or_else(bad)?;
                element.properties.push((name.into(), Some(kind)));
            }
            ["end_header"] => break,
            _ => {}
        }
    }
    let ascii = match &format[..] {
        "ascii" => true,
        "binary_little_endian" | "binary_big_endian" => false,
        _ => return Err(wrong("the PLY header names no known format")),
    };
    for element in &elements {
        let vertex = element.name == "vertex";
        let list = element.properties.iter().any(|p| p.1.is_none());
        if list && (vertex || !ascii) {
            return Err(wrong(
                "there are lists before or in the points of the PLY file",
            ));
        }
        let (mut stride, mut found) = (0, [None; 3]);
        for (column, (name, kind)) in element.properties.iter().enumerate() {
            let Some(kind) = kind else { continue };
            if let Some(n) = ["x", "y", "z"].iter().position(|w| w == name) {
                found[n] = Some((column, stride, *kind));
            }
            stride += kind.size();
        }
        if vertex {
            let [Some(x), Some(y), Some(z)] = found else {
                return Err(wrong("the vertices of the PLY file have no x, y and z"));
            };
            if ascii {
                return columns(file, at, element.count, [x.0, y.0, z.0]);
            }
            let layout = Layout {
                at: [x, y, z].map(|f| (f.1, f.2)),
                stride,
                big: format == "binary_big_endian",
            };
            return layout.read(file.get(at..).ok_or_else(short)?, element.count);
        }
        if ascii {
            for _ in 0..element.count {
                at = line(file, at).ok_or_else(short)?.1;
            }
        } else {
            let long = element.count.checked_mul(stride).ok_or_else(short)?;
            at = at.checked_add(long).ok_or_else(short)?;
        }
    }
    Err(wrong("the PLY file has no vertices"))
}

fn las(file: &[u8]) -> RoboticsResult<Vec<Point3D>> {
    let at = u32::from_le_bytes(bytes(file, 96)?) as usize;
    let [kind] = bytes(file, 104)?;
    if kind & 0x80 != 0 {
        return Err(wrong(
            "this is a compressed LAZ file; save it as LAS, PLY or PCD first",
        ));
    }
    let stride = usize::from(u16::from_le_bytes(bytes(file, 105)?));
    let mut count = u64::from(u32::from_le_bytes(bytes(file, 107)?));
    let [minor] = bytes(file, 25)?;
    if minor >= 4 && count == 0 {
        count = u64::from_le_bytes(bytes(file, 247)?);
    }
    if stride < 12 {
        return Err(wrong("the LAS header is damaged"));
    }
    let number = |at: usize| bytes(file, at).map(f64::from_le_bytes);
    let mut to = [(0.0, 0.0); 3];
    for (k, to) in to.iter_mut().enumerate() {
        *to = (number(131 + 8 * k)?, number(155 + 8 * k)?);
    }
    let layout = Layout {
        at: [0, 4, 8].map(|at| (at, Kind::Signed(4))),
        stride,
        big: false,
    };
    let count = usize::try_from(count).map_err(|_| short())?;
    let mut points = layout.read(file.get(at..).ok_or_else(short)?, count)?;
    for p in &mut points {
        *p = Point3D::new(
            p.x * to[0].0 + to[0].1,
            p.y * to[1].0 + to[1].1,
            p.z * to[2].0 + to[2].1,
        );
    }
    Ok(points)
}

fn text(file: &[u8]) -> RoboticsResult<Vec<Point3D>> {
    if file.iter().take(1000).any(|b| *b == 0) {
        return Err(wrong("this is no PCD, PLY, LAS or text file with points"));
    }
    let (mut points, mut at, mut before) = (Vec::new(), 0, 0);
    while let Some((words, next)) = line(file, at) {
        at = next;
        let mut numbers = words
            .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
            .filter(|w| !w.is_empty())
            .map_while(|w| w.parse::<f64>().ok());
        if let (Some(x), Some(y), Some(z)) = (numbers.next(), numbers.next(), numbers.next()) {
            points.push(Point3D::new(x, y, z));
        } else if !words.is_empty() && !words.starts_with(['#', '/']) {
            // Names of the columns, or how many points there are.
            before += 1;
            if before > 2 {
                return Err(wrong("the lines do not start with the numbers x, y and z"));
            }
        }
    }
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::ToString;

    const P: [[f32; 3]; 3] = [[1.0, 2.0, 3.0], [-4.5, 0.25, 6.0], [7.0, -8.0, 9.5]];

    fn check(file: &[u8]) {
        let points = read(file).unwrap();
        assert_eq!(points.len(), 3);
        for (p, q) in points.iter().zip(&P) {
            assert_eq!([p.x, p.y, p.z], q.map(f64::from));
        }
    }

    fn header(data: &str) -> Vec<u8> {
        format!(
            "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z rgb normal\n\
             SIZE 4 4 4 1 4\nTYPE F F F U F\nCOUNT 1 1 1 1 3\nWIDTH 3\nHEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 3\nDATA {data}\n"
        )
        .into_bytes()
    }

    /// Only with literal runs and one reference back.
    fn pack(raw: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        for part in raw.chunks(32) {
            out.push(part.len() as u8 - 1);
            out.extend(part);
        }
        out
    }

    #[test]
    fn reads_pcd() {
        let mut file = header("ascii");
        for p in P {
            file.extend(format!("{} {} {} 7 0 0 1\n", p[0], p[1], p[2]).bytes());
        }
        check(&file);

        let mut file = header("binary");
        for p in P {
            p.iter().for_each(|v| file.extend(v.to_le_bytes()));
            file.extend([9; 13]);
        }
        check(&file);
        // Cut off.
        file.truncate(file.len() - 1);
        assert!(read(&file).unwrap_err().to_string().contains("ends before"));

        let mut raw: Vec<u8> = Vec::new();
        for k in 0..3 {
            P.iter().for_each(|p| raw.extend(p[k].to_le_bytes()));
        }
        raw.extend([9; 39]);
        let mut packed = pack(&raw[..36]);
        // 39 nines: one, and 38 times the one before.
        packed.extend([0, 9, 7 << 5, 38 - 9, 0]);
        let mut file = header("binary_compressed");
        file.extend((packed.len() as u32).to_le_bytes());
        file.extend((raw.len() as u32).to_le_bytes());
        file.extend(&packed);
        check(&file);
        let last = file.len() - 3;
        file[last] = 250;
        assert!(read(&file).is_err());
    }

    #[test]
    fn reads_ply() {
        for (format, big) in [("binary_little_endian", false), ("binary_big_endian", true)] {
            let mut file = format!(
                "ply\nformat {format} 1.0\ncomment made up\nelement camera 2\nproperty double fov\n\
                 element vertex 3\nproperty uchar red\nproperty float x\nproperty double y\n\
                 property float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n"
            )
            .into_bytes();
            file.extend([1; 16]);
            let mut put = |raw: &[u8]| {
                let mut raw = raw.to_vec();
                if big {
                    raw.reverse();
                }
                file.extend(raw);
            };
            for p in P {
                put(&[200]);
                put(&p[0].to_le_bytes());
                put(&f64::from(p[1]).to_le_bytes());
                put(&p[2].to_le_bytes());
            }
            file.extend([3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
            check(&file);
        }
        let mut file = b"ply\r\nformat ascii 1.0\r\nelement vertex 3\r\nproperty float z\r\nproperty float x\r\nproperty float y\r\nend_header\r\n".to_vec();
        for p in P {
            file.extend(format!("{} {} {}\r\n", p[2], p[0], p[1]).bytes());
        }
        check(&file);
    }

    #[test]
    fn reads_las_and_text() {
        let mut file = alloc::vec![0; 227];
        file[..4].copy_from_slice(b"LASF");
        file[25] = 2;
        file[96] = 227;
        file[105] = 20;
        file[107] = 3;
        for k in 0..3 {
            file[131 + 8 * k..139 + 8 * k].copy_from_slice(&0.25f64.to_le_bytes());
            file[155 + 8 * k..163 + 8 * k].copy_from_slice(&500.0f64.to_le_bytes());
        }
        for p in P {
            for v in p {
                file.extend((((f64::from(v) - 500.0) * 4.0) as i32).to_le_bytes());
            }
            file.extend([0; 8]);
        }
        check(&file);
        file[104] = 0x83;
        assert!(read(&file).unwrap_err().to_string().contains("LAZ"));

        check(b"x,y,z,intensity\n1,2,3,7\n-4.5,0.25,6.0,7\n\n7,-8,9.5,7\n");
        check(b"# made up\n3\n1 2 3 a\n-4.5\t0.25 6\n7;-8;9.5");
    }

    #[test]
    fn says_what_is_wrong() {
        for (file, what) in [
            (&b""[..], "no points"),
            (b"hello\nthere\nyou\n", "do not start"),
            (b"\x89PNG\0\0", "no PCD"),
            (
                b"VERSION 0.7\nFIELDS a\nSIZE 4\nTYPE F\nWIDTH 1\nPOINTS 1\nDATA ascii\n1\n",
                "no fields",
            ),
            (b"VERSION 0.7\nFIELDS x y z\n", "no DATA"),
            (b"ply\nformat ascii 1.0\nend_header\n", "no vertices"),
            (b"LASF", "ends before"),
        ] {
            let why = read(file).unwrap_err().to_string();
            assert!(why.contains(what), "{why}");
        }
        // Lengths that cannot be.
        let huge = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS {}\nDATA binary\n",
            usize::MAX
        );
        assert!(read(huge.as_bytes()).is_err());
    }
}
