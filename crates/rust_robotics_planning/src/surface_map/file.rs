//! A [`SurfaceMap`] in a file.

use std::io::{self, Read, Write};

use super::*;

const MAGIC: &[u8; 8] = b"RRGND\x00\x00\x01";

impl SurfaceMap {
    /// Write it down, for [`load`](Self::load). That is smaller than the points it
    /// was made from, and has the limits too. Writes little at once: give it a
    /// `BufWriter`.
    pub fn save(&self, to: impl Write) -> io::Result<()> {
        let mut to = Summed::new(to);
        to.write_all(MAGIC)?;
        let c = self.config;
        for v in [
            c.resolution,
            c.robot_radius,
            c.robot_height,
            c.max_step,
            c.max_slope,
            c.fill_gaps,
            c.scatter.unwrap_or(f64::NAN),
            self.measured.unwrap_or(f64::NAN),
            self.origin.x,
            self.origin.y,
        ] {
            to.write_all(&v.to_le_bytes())?;
        }
        to.put(self.width as u64)?;
        to.put(self.height as u64)?;
        // Of each cell with points: how many without any were before it, how many
        // heights there are, and those.
        let mut empty = 0;
        for ends in self.first_seen.windows(2) {
            let column = &self.seen[ends[0] as usize..ends[1] as usize];
            if column.is_empty() {
                empty += 1;
                continue;
            }
            to.put(empty)?;
            to.put(column.len() as u64)?;
            for (z, count) in column {
                to.write_all(&z.to_le_bytes())?;
                to.put(u64::from(*count))?;
            }
            empty = 0;
        }
        to.put(empty)?;
        to.put(0)?;
        let sum = to.sum;
        to.write_all(&sum.to_le_bytes())
    }

    /// Read what [`save`](Self::save) wrote. It is the same map again, bit for bit.
    /// Reads little at once: give it a `BufReader`.
    pub fn load(from: impl Read) -> RoboticsResult<Self> {
        let mut from = Summed::new(from);
        let (config, measured, origin, size, first, seen) =
            read(&mut from).map_err(RoboticsError::IoError)?;
        config.validate()?;
        Self::smoothed(config, measured, origin, size, first, seen)
    }
}

type Parts = (
    SurfaceConfig,
    Option<f64>,
    Point2D,
    (usize, usize),
    Vec<u32>,
    Vec<(f32, u32)>,
);

fn read(from: &mut Summed<impl Read>) -> io::Result<Parts> {
    if &from.bytes::<8>()? != MAGIC {
        return Err(broken());
    }
    let mut v = [0.0; 10];
    for v in &mut v {
        *v = f64::from_le_bytes(from.bytes()?);
    }
    let given = |v: f64| Some(v).filter(|v| !v.is_nan());
    let config = SurfaceConfig {
        resolution: v[0],
        robot_radius: v[1],
        robot_height: v[2],
        max_step: v[3],
        max_slope: v[4],
        fill_gaps: v[5],
        scatter: given(v[6]),
    };
    let (measured, origin) = (given(v[7]), Point2D::new(v[8], v[9]));
    let (width, height) = (from.number()?, from.number()?);
    let fine = width >= 3 && height >= 3 && (width as f64) * (height as f64) <= MOST_CELLS;
    let known = measured.map_or(true, |m| (0.0..=SCATTER.1).contains(&m))
        && origin.x.is_finite()
        && origin.y.is_finite();
    if !fine || !known {
        return Err(broken());
    }
    let cells = (width * height) as usize;
    let (mut first, mut seen) = (vec![0u32], Vec::new());
    loop {
        let empty = from.number()?;
        let n = from.number()?;
        let left = (cells + 1 - first.len()) as u64;
        if empty > left || (n > 0 && empty == left) || (n == 0 && empty != left) {
            return Err(broken());
        }
        first.resize(first.len() + empty as usize, seen.len() as u32);
        if n == 0 {
            break;
        }
        let mut last = f32::NEG_INFINITY;
        for _ in 0..n {
            let z = f32::from_le_bytes(from.bytes()?);
            let count = u32::try_from(from.number()?).map_err(|_| broken())?;
            if !z.is_finite() || z < last || seen.len() >= u32::MAX as usize {
                return Err(broken());
            }
            seen.push((z, count));
            last = z;
        }
        first.push(seen.len() as u32);
    }
    let sum = from.sum;
    if u64::from_le_bytes(from.bytes()?) != sum {
        return Err(broken());
    }
    Ok((
        config,
        measured,
        origin,
        (width as usize, height as usize),
        first,
        seen,
    ))
}

fn broken() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "not a map of ground, or broken")
}

/// Keeps a checksum of what goes through: FNV-1a, which tells accidents, not intent.
struct Summed<T> {
    inner: T,
    sum: u64,
}

impl<T> Summed<T> {
    fn new(inner: T) -> Self {
        Self {
            inner,
            sum: 0xcbf2_9ce4_8422_2325,
        }
    }

    fn add(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.sum = (self.sum ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3);
        }
    }
}

impl<W: Write> Summed<W> {
    fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.add(bytes);
        self.inner.write_all(bytes)
    }

    /// Seven bits in each byte, so that small ones are short.
    fn put(&mut self, mut v: u64) -> io::Result<()> {
        while v >= 0x80 {
            self.write_all(&[v as u8 | 0x80])?;
            v >>= 7;
        }
        self.write_all(&[v as u8])
    }
}

impl<R: Read> Summed<R> {
    fn bytes<const N: usize>(&mut self) -> io::Result<[u8; N]> {
        let mut bytes = [0; N];
        self.inner.read_exact(&mut bytes)?;
        self.add(&bytes);
        Ok(bytes)
    }

    fn number(&mut self) -> io::Result<u64> {
        let mut v = 0;
        for k in 0..9 {
            let [byte] = self.bytes()?;
            v |= u64::from(byte & 0x7f) << (7 * k);
            if byte < 0x80 {
                return Ok(v);
            }
        }
        Err(broken())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn made() -> SurfaceMap {
        let mut points = Vec::new();
        for i in 0..200 {
            for j in 0..40 {
                let (x, y) = (0.05 * f64::from(i), 0.05 * f64::from(j) - 3.0);
                let rough = 0.03 * f64::from((i * 7 + j * 13) % 5);
                points.push(Point3D::new(x, y, 0.1 * x + rough));
                if i > 100 {
                    points.push(Point3D::new(x, y, 3.0));
                }
            }
        }
        SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap()
    }

    #[test]
    fn is_the_same_map_again() {
        let map = made();
        let mut file = Vec::new();
        map.save(&mut file).unwrap();
        let again = SurfaceMap::load(&file[..]).unwrap();
        assert_eq!(again.surfaces, map.surfaces);
        assert_eq!(again.next, map.next);
        assert_eq!(again.config, map.config);
        assert_eq!(again.scatter.to_bits(), map.scatter.to_bits());
        assert_eq!((again.origin, again.size()), (map.origin, map.size()));
        let mut twice = Vec::new();
        again.save(&mut twice).unwrap();
        assert!(twice == file);
        // With other limits too.
        let other = SurfaceConfig {
            scatter: Some(0.05),
            ..*map.config()
        };
        let changed = map.with_config(other).unwrap();
        let mut file = Vec::new();
        changed.save(&mut file).unwrap();
        let again = SurfaceMap::load(&file[..]).unwrap();
        assert_eq!(again.surfaces, changed.surfaces);
        assert_eq!(again.measured, changed.measured);
    }

    #[test]
    fn refuses_what_is_broken() {
        let mut file = Vec::new();
        made().save(&mut file).unwrap();
        for n in [0, 7, 50, 95, file.len() / 2, file.len() - 1] {
            assert!(SurfaceMap::load(&file[..n]).is_err(), "{n}");
        }
        for at in (0..file.len()).step_by(file.len() / 60) {
            let mut other = file.clone();
            other[at] ^= 0x15;
            assert!(SurfaceMap::load(&other[..]).is_err(), "{at}");
        }
    }
}
