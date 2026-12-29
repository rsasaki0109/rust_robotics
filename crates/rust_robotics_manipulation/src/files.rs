//! The files of a robot description, on the disk or in memory, and the packages
//! that they refer to.

use std::collections::BTreeMap;
use std::path::{Component, Path, PathBuf};

use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::robot_model::RobotModel;

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

/// A robot description that is not on a disk, such as a folder that was dropped
/// on a web page: files by their paths, with `/` between the folders. The
/// contents can come later, as a description often has more meshes than one robot
/// needs: add all with `None`, ask [`Files::meshes_of`] a URDF, and add those
/// again.
#[derive(Debug, Clone, Default)]
pub struct Files {
    all: BTreeMap<PathBuf, Option<Vec<u8>>>,
}

/// The path without `.` and `..`.
pub(crate) fn plain(path: &Path) -> PathBuf {
    let mut plain = PathBuf::new();
    for part in path.components() {
        match part {
            Component::Normal(part) => plain.push(part),
            Component::ParentDir => {
                plain.pop();
            }
            _ => {}
        }
    }
    plain
}

impl Files {
    pub fn add(&mut self, path: impl AsRef<Path>, contents: Option<Vec<u8>>) {
        self.all.insert(plain(path.as_ref()), contents);
    }

    /// The meshes that a URDF among the files needs and that are there, whether
    /// or not their contents are.
    pub fn meshes_of(&self, urdf: impl AsRef<Path>) -> RoboticsResult<Vec<PathBuf>> {
        let urdf = urdf.as_ref();
        let (model, _) = RobotModel::parse(&self.text(urdf)?, true)?;
        let packages = Packages::new(urdf, &[], Source::Files(self));
        let names = model.unread_meshes().into_iter();
        let mut found: Vec<_> = names.filter_map(|name| packages.find(name).ok()).collect();
        found.sort_unstable();
        found.dedup();
        Ok(found)
    }

    /// The text of a file whose contents are there.
    pub fn text(&self, path: impl AsRef<Path>) -> RoboticsResult<String> {
        // Whatever is not UTF-8 is in a comment or a name nobody asks for.
        Source::Files(self)
            .read(path.as_ref())
            .map(|bytes| String::from_utf8_lossy(&bytes).into_owned())
    }

    /// The file whose path ends most like this one. For meshes without the
    /// folders that they belong into.
    fn like(&self, path: &Path) -> Option<&PathBuf> {
        let common = |file: &Path| {
            let pairs = file.components().rev().zip(path.components().rev());
            pairs.take_while(|(a, b)| a == b).count()
        };
        let most = self.all.keys().map(|file| common(file)).max()?;
        let mut best = self.all.keys().filter(|file| common(file) == most);
        let first = best.next().filter(|_| most > 0);
        // One of several could be the wrong one.
        first.filter(|_| best.next().is_none())
    }
}

/// Where files are read from.
#[derive(Clone, Copy)]
pub(crate) enum Source<'a> {
    Disk,
    Files(&'a Files),
}

impl Source<'_> {
    pub fn is_file(self, path: &Path) -> bool {
        match self {
            Self::Disk => path.is_file(),
            Self::Files(files) => files.all.contains_key(&plain(path)),
        }
    }

    pub fn is_dir(self, path: &Path) -> bool {
        match self {
            Self::Disk => path.is_dir(),
            Self::Files(files) => {
                let path = plain(path);
                files.all.keys().any(|file| file.starts_with(&path))
            }
        }
    }

    /// What is in a folder, in order.
    pub fn names(self, dir: &Path) -> Vec<String> {
        let mut names: Vec<String> = match self {
            Self::Disk => match std::fs::read_dir(dir) {
                Ok(all) => {
                    let names = all.flatten().map(|entry| entry.file_name());
                    names.filter_map(|name| name.into_string().ok()).collect()
                }
                Err(_) => Vec::new(),
            },
            Self::Files(files) => {
                let dir = plain(dir);
                let inside = files.all.keys().filter_map(|f| f.strip_prefix(&dir).ok());
                let first = inside.filter_map(|f| f.components().next());
                first
                    .map(|c| c.as_os_str().to_string_lossy().into_owned())
                    .collect()
            }
        };
        names.sort_unstable();
        names.dedup();
        names
    }

    pub fn read(self, path: &Path) -> RoboticsResult<Vec<u8>> {
        let read = match self {
            Self::Disk => std::fs::read(path).map_err(|e| e.to_string()),
            Self::Files(files) => match files.all.get(&plain(path)) {
                Some(Some(bytes)) => Ok(bytes.clone()),
                Some(None) => Err("it has no contents yet".to_string()),
                None => Err("there is no such file".to_string()),
            },
        };
        read.map_err(|e| invalid(format!("cannot read '{}': {e}", path.display())))
    }
}

/// Folders that a mesh `package://NAME/...` may be in, given where the URDF
/// file is: for each, the name of the package that it is, if it is one.
pub(crate) struct Packages<'a> {
    pub source: Source<'a>,
    /// Folders with packages in them.
    dirs: Vec<PathBuf>,
    /// Folders that are a package, by their name and that in `package.xml`.
    roots: Vec<(String, PathBuf)>,
    /// All around the file.
    around: Vec<PathBuf>,
    /// Files that are taken to have other contents than they do.
    pub edited: BTreeMap<PathBuf, String>,
}

/// The whole path without links, or the same if there is no such file. Without the
/// `\\?\` that Windows puts before `C:\`, which not all programs understand.
pub fn real_path(path: &Path) -> PathBuf {
    let full = path.canonicalize().unwrap_or(path.to_path_buf());
    let drive = full.to_str().and_then(|name| name.strip_prefix(r"\\?\"));
    match drive {
        Some(name) if name.get(1..3) == Some(r":\") => name.into(),
        _ => full,
    }
}

impl<'a> Packages<'a> {
    pub fn new(urdf: &Path, given: &[PathBuf], source: Source<'a>) -> Self {
        let full = match source {
            Source::Disk => real_path(urdf),
            Source::Files(_) => plain(urdf),
        };
        let around: Vec<PathBuf> = full.ancestors().skip(1).map(Path::to_path_buf).collect();
        let mut dirs = given.to_vec();
        dirs.extend(around.iter().cloned());
        let mut known: Vec<PathBuf> = given.iter().chain(&around).cloned().collect();
        match source {
            Source::Disk => {
                let listed = |name: &str| std::env::var_os(name).unwrap_or_default();
                for dir in std::env::split_paths(&listed("AMENT_PREFIX_PATH")) {
                    dirs.push(dir.join("share"));
                }
                dirs.extend(std::env::split_paths(&listed("ROS_PACKAGE_PATH")));
                if let Ok(all) = std::fs::read_dir("/opt/ros") {
                    dirs.extend(all.flatten().map(|ros| ros.path().join("share")));
                }
            }
            // All of them can be looked at.
            Source::Files(files) => {
                let lists = files.all.keys().filter(|f| f.ends_with("package.xml"));
                for package in lists.filter_map(|f| f.parent()) {
                    known.push(package.to_path_buf());
                    dirs.extend(package.parent().map(Path::to_path_buf));
                }
            }
        }
        let named = |dir: PathBuf| {
            let text = source.read(&dir.join("package.xml")).ok()?;
            let text = String::from_utf8(text).ok()?;
            let xml = roxmltree::Document::parse(&text).ok()?;
            let name = xml.root_element();
            let name = name.children().find(|n| n.has_tag_name("name"))?;
            Some((name.text()?.trim().to_string(), dir))
        };
        let roots = known.into_iter().filter_map(named).collect();
        Self {
            source,
            dirs,
            roots,
            around,
            edited: BTreeMap::new(),
        }
    }

    pub fn read(&self, path: &Path) -> RoboticsResult<Vec<u8>> {
        let known = match self.source {
            Source::Disk => self.edited.get(path),
            Source::Files(_) => self.edited.get(&plain(path)),
        };
        known.map_or_else(
            || self.source.read(path),
            |text| Ok(text.clone().into_bytes()),
        )
    }

    /// The folder of a package.
    pub fn package(&self, name: &str) -> Option<PathBuf> {
        if name.is_empty() || name.contains(['/', '\\']) || name == ".." {
            return None;
        }
        let root = self.roots.iter().find(|(known, _)| known == name);
        root.map(|(_, dir)| dir.clone()).or_else(|| {
            let mut all = self.dirs.iter().map(|dir| dir.join(name));
            all.find(|dir| self.source.is_dir(dir))
        })
    }

    pub fn find(&self, name: &str) -> RoboticsResult<PathBuf> {
        self.find_exactly(name).or_else(|error| {
            let Source::Files(files) = self.source else {
                return Err(error);
            };
            let path = name.split_once("://").map_or(name, |(_, path)| path);
            files.like(&plain(Path::new(path))).cloned().ok_or(error)
        })
    }

    fn find_exactly(&self, name: &str) -> RoboticsResult<PathBuf> {
        let is_file = |file: &PathBuf| self.source.is_file(file);
        // Both, one after the other, where xacro did not find the package.
        let name = name.strip_prefix("file://").unwrap_or(name);
        let inner = ["package://", "model://"]
            .iter()
            .find_map(|p| name.strip_prefix(p));
        let Some(inner) = inner else {
            let next = self.around.first().map(|dir| dir.join(name));
            // Paths of the computer that the file was made on do not hold here.
            let parts: Vec<&str> = name.split('/').filter(|p| !p.is_empty()).collect();
            let known = (0..parts.len()).map(|k| parts[k..].join("/"));
            let moved = known
                .filter(|inner| inner.contains('/'))
                .flat_map(|inner| self.dirs.iter().map(move |dir| dir.join(&inner)));
            let found = next.into_iter().chain(moved).find(is_file);
            // Said once for all files that are missing in a folder.
            return found.ok_or_else(|| {
                invalid(match name.rsplit_once('/') {
                    Some((folder, _)) => format!("they are not in '{folder}'"),
                    None => format!("there is no '{name}'"),
                })
            });
        };
        let (package, rest) = inner.split_once('/').unwrap_or((inner, ""));
        let in_dirs = self.dirs.iter().map(|dir| dir.join(inner));
        let roots = self.roots.iter().filter(|(name, _)| name == package);
        let in_roots = roots.map(|(_, dir)| dir.join(rest));
        // A folder that was renamed, and says nothing of what it is.
        let renamed = self.around.iter().map(|dir| dir.join(rest));
        let mut all = in_dirs.chain(in_roots).chain(renamed);
        all.find(is_file).ok_or_else(|| {
            let known = self.dirs.iter().any(|dir| self.source.is_dir(&dir.join(package)));
            invalid(match (known, self.source) {
                (true, _) => format!("package '{package}' has no '{rest}'"),
                (_, Source::Disk) => format!(
                    "package '{package}' was not found around the file or in $AMENT_PREFIX_PATH; give the folder that it is in"
                ),
                (_, Source::Files(_)) => format!(
                    "package '{package}' is not among the files; add the folder that it is in"
                ),
            })
        })
    }
}
