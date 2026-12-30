//! Which square cells were taken already.

use nalgebra::Vector2;
use std::collections::HashSet;
use std::hash::{BuildHasherDefault, Hasher};

/// A set of cells. The usual hash is made for keys that somebody picks to do harm, and
/// took a fifth of the time of the mapping.
#[derive(Default)]
pub(crate) struct Cells(HashSet<(i64, i64), BuildHasherDefault<Mix>>);

impl Cells {
    /// Whether this is the first point in its cell of side `size`.
    pub fn is_first(&mut self, point: &Vector2<f64>, size: f64) -> bool {
        self.0
            .insert((floor(point.x / size), floor(point.y / size)))
    }
}

/// `v.floor() as i64`, which is a call into the C library on many processors.
fn floor(v: f64) -> i64 {
    let whole = v as i64;
    whole.saturating_sub(i64::from(v < whole as f64))
}

#[derive(Default)]
struct Mix(u64);

impl Hasher for Mix {
    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.write_i64(i64::from(*b));
        }
    }

    fn write_i64(&mut self, v: i64) {
        self.0 = (self.0.rotate_left(29) ^ v as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }

    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounds_down() {
        for v in [0.0, -0.0, 0.3, -0.3, 2.0, -2.0, 7.9, -7.9, 1e30, -1e30] {
            assert_eq!(floor(v), v.floor() as i64, "{v}");
        }
        assert_eq!(floor(f64::NAN), 0);
    }

    #[test]
    fn takes_each_cell_once() {
        let mut cells = Cells::default();
        for (x, y, first) in [(0.1, 0.1, true), (0.4, 0.4, false), (-0.1, 0.1, true)] {
            assert_eq!(cells.is_first(&Vector2::new(x, y), 0.5), first);
        }
    }
}
