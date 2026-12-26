//! Reads .zip files, as robot descriptions are downloaded in them.

use std::ops::Range;
use std::rc::Rc;

/// Nothing larger is unpacked \[bytes\].
const MOST: usize = 256 << 20;

/// A file in an archive, unpacked when it is asked for.
#[derive(Clone)]
pub struct Packed {
    archive: Rc<[u8]>,
    data: Range<usize>,
    deflated: bool,
    size: usize,
}

fn number(bytes: &[u8], at: usize, count: usize) -> Option<usize> {
    let part = bytes.get(at..at.checked_add(count)?)?;
    let number = part
        .iter()
        .rev()
        .fold(0_u64, |n, b| (n << 8) | u64::from(*b));
    usize::try_from(number).ok()
}

/// The files in an archive by their paths.
pub fn list(archive: &Rc<[u8]>) -> Result<Vec<(String, Packed)>, String> {
    entries(archive).ok_or_else(|| "it is not a .zip file, or not a whole one".to_owned())
}

fn entries(archive: &Rc<[u8]>) -> Option<Vec<(String, Packed)>> {
    // The table of contents is at the end, before a comment of any length.
    const END: usize = 22;
    let last = archive.len().checked_sub(END)?;
    let from = last.saturating_sub(usize::from(u16::MAX));
    let end = (from..=last)
        .rev()
        .find(|&at| archive[at..].starts_with(b"PK\x05\x06"))?;
    let count = number(archive, end + 10, 2)?;
    let mut at = number(archive, end + 16, 4)?;
    let mut all = Vec::new();
    for _ in 0..count {
        if !archive.get(at..)?.starts_with(b"PK\x01\x02") {
            return None;
        }
        let field = |offset, count| number(archive, at + offset, count);
        let (locked, method) = (field(8, 2)? & 1 == 1, field(10, 2)?);
        let (packed, size) = (field(20, 4)?, field(24, 4)?);
        let (name, extra, comment) = (field(28, 2)?, field(30, 2)?, field(32, 2)?);
        let header = field(42, 4)?;
        let path = archive.get(at + 46..at + 46 + name)?;
        let path = String::from_utf8_lossy(path).into_owned();
        at += 46 + name + extra + comment;
        let start =
            header + 30 + number(archive, header + 26, 2)? + number(archive, header + 28, 2)?;
        let data = start..start.checked_add(packed)?;
        archive.get(data.clone())?;
        if path.ends_with('/') || locked || ![0, 8].contains(&method) {
            continue;
        }
        let packed = Packed {
            archive: archive.clone(),
            data,
            deflated: method == 8,
            size,
        };
        all.push((path, packed));
    }
    Some(all)
}

impl Packed {
    pub fn unpack(&self) -> Result<Vec<u8>, String> {
        let data = &self.archive[self.data.clone()];
        if !self.deflated {
            return Ok(data.to_vec());
        }
        if self.size > MOST {
            return Err("it is too large".to_owned());
        }
        miniz_oxide::inflate::decompress_to_vec_with_limit(data, self.size)
            .map_err(|_| "it is damaged".to_owned())
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// An archive of these files, every other one deflated.
    pub fn archive(files: &[(&str, &[u8])]) -> Vec<u8> {
        let (mut all, mut table) = (Vec::new(), Vec::new());
        for (k, (name, bytes)) in files.iter().enumerate() {
            let method = if k % 2 == 0 { 8_u16 } else { 0 };
            let data = match method {
                8 => miniz_oxide::deflate::compress_to_vec(bytes, 6),
                _ => bytes.to_vec(),
            };
            let mut common = vec![20, 0, 0, 0];
            common.extend(method.to_le_bytes());
            common.extend([0; 8]);
            common.extend((data.len() as u32).to_le_bytes());
            common.extend((bytes.len() as u32).to_le_bytes());
            common.extend((name.len() as u16).to_le_bytes());
            common.extend([0; 2]);
            table.extend(b"PK\x01\x02\x14\x00");
            table.extend(&common);
            table.extend([0; 10]);
            table.extend((all.len() as u32).to_le_bytes());
            table.extend(name.as_bytes());
            all.extend(b"PK\x03\x04");
            all.extend(common);
            all.extend(name.as_bytes());
            all.extend(data);
        }
        let start = all.len() as u32;
        let size = table.len() as u32;
        all.extend(table);
        all.extend(b"PK\x05\x06\0\0\0\0");
        all.extend((files.len() as u16).to_le_bytes());
        all.extend((files.len() as u16).to_le_bytes());
        all.extend(size.to_le_bytes());
        all.extend(start.to_le_bytes());
        all.extend([0; 2]);
        all
    }

    #[test]
    fn unpacks_what_is_in_an_archive() {
        let long = b"solid ".repeat(1000);
        let files = [
            ("a/b.stl", &long[..]),
            ("a/", b""),
            ("c.urdf", b"<robot/>"),
            ("d", b""),
        ];
        let bytes = archive(&files);
        let all = list(&bytes.clone().into()).unwrap();
        let names: Vec<&str> = all.iter().map(|(name, _)| &name[..]).collect();
        assert_eq!(names, ["a/b.stl", "c.urdf", "d"]);
        assert_eq!(all[0].1.unpack().unwrap(), long);
        assert_eq!(all[1].1.unpack().unwrap(), b"<robot/>");
        assert_eq!(all[2].1.unpack().unwrap(), b"");
        // Nothing that is cut short or changed breaks it.
        for end in 0..bytes.len() {
            assert!(list(&bytes[..end].into()).is_err(), "{end}");
        }
        for at in 0..bytes.len() {
            let mut bytes = bytes.clone();
            bytes[at] ^= 0xff;
            for (_, file) in list(&bytes.into()).unwrap_or_default() {
                let _ = file.unpack();
            }
        }
    }
}
