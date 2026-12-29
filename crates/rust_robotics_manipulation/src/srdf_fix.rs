//! Takes lines out of an SRDF file and leaves everything else as it was written,
//! also where the file is made with xacro.

use std::collections::BTreeMap;
use std::ops::Range;
use std::path::{Path, PathBuf};

use rust_robotics_core::RoboticsResult;

use crate::collision::Overlooked;
use crate::files::{Packages, Source};
use crate::moveit::{read_srdf_text, Srdf};

/// A file without the lines that let links go through each other.
#[derive(Debug, Clone, PartialEq)]
pub struct FixedFile {
    /// The file that it is to replace.
    pub original: PathBuf,
    /// Its path from the folder with the packages, such as
    /// `arm_moveit_config/config/arm.srdf`.
    pub path: PathBuf,
    pub text: String,
    /// The lines that are only a comment now, counted from 1.
    pub lines: Vec<usize>,
}

/// What takes the place of the files of a MoveIt configuration.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FixedSrdf {
    pub files: Vec<FixedFile>,
    /// Links whose lines came from the same place in a xacro file, so that MoveIt
    /// checks them as well from now on. That does no harm.
    pub also: Vec<(String, String)>,
    /// The lines were not found in the xacro files, so that the one file is what
    /// xacro makes, to be used instead of them.
    pub expanded: bool,
}

/// Whether a text with `${...}` and `$(...)` in it can become `name`.
fn can_be(text: &str, name: &str) -> bool {
    let starts = ["${", "$("].iter().filter_map(|open| text.find(open));
    let Some(start) = starts.min() else {
        return text == name;
    };
    let Some(rest) = name.strip_prefix(&text[..start]) else {
        return false;
    };
    let close = if text[start..].starts_with("${") {
        '}'
    } else {
        ')'
    };
    let Some(end) = text[start..].find(close) else {
        return false;
    };
    let after = &text[start + end + 1..];
    let mut places = rest.char_indices().map(|(k, _)| k).chain([rest.len()]);
    places.any(|k| can_be(after, &rest[k..]))
}

/// Where the lines for these pairs are, and whether the links are not checked
/// against any others either, so that they have to be named.
fn lines_for(text: &str, pairs: &[(&str, &str)]) -> Vec<(Range<usize>, bool)> {
    let options = roxmltree::ParsingOptions {
        allow_dtd: true,
        ..Default::default()
    };
    let Ok(xml) = roxmltree::Document::parse_with_options(text, options) else {
        return Vec::new();
    };
    let of = |node: roxmltree::Node, name: &str, link: &str| {
        let value = node.attribute(name).unwrap_or_default();
        can_be(value.trim(), link)
    };
    let named = |tag: &'static str| xml.descendants().filter(move |n| n.has_tag_name(tag));
    let mut found = Vec::new();
    for node in named("disable_collisions") {
        let is_it = |(a, b): &&(&str, &str)| {
            of(node, "link1", a) && of(node, "link2", b)
                || of(node, "link1", b) && of(node, "link2", a)
        };
        if let Some((a, b)) = pairs.iter().find(is_it) {
            let mut defaults = named("disable_default_collisions");
            let default = defaults.any(|n| of(n, "link", a) || of(n, "link", b));
            found.push((node.range(), default));
        }
    }
    found
}

/// The text with those lines as a comment, and the numbers of the lines.
fn without(text: &str, pairs: &[(&str, &str)]) -> (String, Vec<usize>) {
    let mut fixed = String::new();
    let mut lines = Vec::new();
    let mut done = 0;
    for (range, default) in lines_for(text, pairs) {
        let line = &text[range.clone()];
        fixed.push_str(&text[done..range.start]);
        fixed.push_str("<!-- They do touch: ");
        fixed.push_str(&line.replace("--", "- -"));
        fixed.push_str(" -->");
        if default {
            fixed.push_str(&line.replace("disable_collisions", "enable_collisions"));
        }
        lines.push(text[..range.start].matches('\n').count() + 1);
        done = range.end;
    }
    fixed.push_str(&text[done..]);
    (fixed, lines)
}

type Pair = (String, String);

/// All links that are not checked, those with one reason only `Never` first.
fn disabled(srdf: &Srdf) -> BTreeMap<Pair, bool> {
    let mut all = BTreeMap::new();
    for (a, b, reason) in &srdf.disabled {
        let never = all.entry(sorted(a, b)).or_insert(true);
        *never &= reason == "Never";
    }
    all
}

fn sorted(a: &str, b: &str) -> Pair {
    let (a, b) = (a.to_string(), b.to_string());
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// The path of a file from the folder that its package is in, or its name.
pub(crate) fn in_package(source: Source, file: &Path) -> PathBuf {
    let mut up = file.ancestors().skip(1);
    let package = up.find(|dir| source.is_file(&dir.join("package.xml")));
    let above = package.and_then(Path::parent);
    let inside = above.and_then(|dir| file.strip_prefix(dir).ok());
    let name = file.file_name().unwrap_or_default();
    inside.unwrap_or(Path::new(name)).to_path_buf()
}

/// What the SRDF `path` has to become for MoveIt to check these links.
pub(crate) fn fix(
    path: &Path,
    packages: &mut Packages,
    arguments: &[(String, String)],
    overlooked: &[Overlooked],
) -> RoboticsResult<FixedSrdf> {
    let pairs: Vec<(&str, &str)> = (overlooked.iter())
        .map(|o| (&o.first[..], &o.second[..]))
        .collect();
    let wanted: Vec<Pair> = pairs.iter().map(|(a, b)| sorted(a, b)).collect();
    let (whole, files) = read_srdf_text(path, packages, arguments)?;
    let before = disabled(&Srdf::parse(&whole)?);
    let is_wanted = |pair: &Pair| wanted.contains(pair);
    let any = before.keys().any(is_wanted);
    if !any {
        return Ok(FixedSrdf::default());
    }

    let mut lines = BTreeMap::new();
    for file in &files {
        let text = String::from_utf8(packages.read(file)?).unwrap_or_default();
        let (text, changed) = without(&text, &pairs);
        if !changed.is_empty() {
            packages.edited.insert(file.clone(), text);
            lines.insert(file.clone(), changed);
        }
    }
    // Which links are checked now, if it is still in order.
    let now_checked = |packages: &Packages| -> Option<Vec<Pair>> {
        let (text, _) = read_srdf_text(path, packages, arguments).ok()?;
        let after = disabled(&Srdf::parse(&text).ok()?);
        let gone = before.iter().filter(|(pair, _)| !after.contains_key(*pair));
        let gone: Vec<_> = gone.collect();
        // The others only if somebody took them for as useless.
        let fine = gone.iter().all(|(pair, never)| **never || is_wanted(pair));
        let missed = wanted.iter().any(|pair| after.contains_key(pair));
        (fine && !missed).then(|| gone.into_iter().map(|(pair, _)| pair.clone()).collect())
    };
    let mut checked = now_checked(packages);
    if checked.is_some() {
        // Files that only look as if they had something to do with it stay.
        for file in &files {
            let Some(text) = packages.edited.remove(file) else {
                continue;
            };
            match now_checked(packages) {
                Some(same) => checked = Some(same),
                None => {
                    packages.edited.insert(file.clone(), text);
                }
            }
        }
    }
    let edited = std::mem::take(&mut packages.edited);
    let source = packages.source;
    let entry = |original: &Path, text: String, lines: Vec<usize>| FixedFile {
        path: in_package(source, original),
        original: original.to_path_buf(),
        text,
        lines,
    };
    let Some(checked) = checked else {
        let (text, changed) = without(&whole, &pairs);
        let mut file = entry(path, text, changed);
        if file.path.extension().is_some_and(|e| e == "xacro") {
            file.path.set_extension("");
        }
        return Ok(FixedSrdf {
            files: vec![file],
            also: Vec::new(),
            expanded: true,
        });
    };
    let files = edited.into_iter().map(|(file, text)| {
        let lines = lines.remove(&file).unwrap_or_default();
        entry(&file, text, lines)
    });
    Ok(FixedSrdf {
        files: files.collect(),
        also: checked.into_iter().filter(|p| !is_wanted(p)).collect(),
        expanded: false,
    })
}

/// The same for whoever has only the paths.
pub(crate) fn fix_from(
    path: &Path,
    dirs: &[PathBuf],
    source: Source,
    arguments: &[(String, String)],
    overlooked: &[Overlooked],
) -> RoboticsResult<FixedSrdf> {
    let mut packages = Packages::new(path, dirs, source);
    fix(path, &mut packages, arguments, overlooked)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_with_parts_to_be_filled_in() {
        for (text, name, fits) in [
            ("link1", "link1", true),
            ("link1", "link11", false),
            ("${prefix}link1", "left_link1", true),
            ("${prefix}link1", "link1", true),
            ("${prefix}link1", "link2", false),
            ("$(arg side)_a_${k}", "left_a_7", true),
            ("$(arg side)_a_${k}", "left_b_7", false),
            ("${open", "${open", false),
        ] {
            assert_eq!(can_be(text, name), fits, "{text} {name}");
        }
    }

    #[test]
    fn links_that_are_not_checked_by_default_are_named() {
        let text = r#"<robot><disable_default_collisions link="a"/>
<disable_collisions link1="b" link2="a" reason="--"/></robot>"#;
        let (fixed, lines) = without(text, &[("a", "b")]);
        assert_eq!(lines, [2]);
        let xml = roxmltree::Document::parse(&fixed).unwrap();
        let tags = xml.descendants().filter(|n| n.is_element());
        let tags: Vec<_> = tags.map(|n| n.tag_name().name()).collect();
        assert_eq!(
            tags,
            ["robot", "disable_default_collisions", "enable_collisions"]
        );
        assert_eq!(without(text, &[("a", "c")]).0, text);
    }
}
