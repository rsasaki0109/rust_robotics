//! The versions of ROS 2, and what MoveIt and ros2_control of each know.

use std::fmt;
use std::str::FromStr;

/// A version of ROS 2, with the MoveIt and the ros2_control that belong to it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[non_exhaustive]
pub enum Distro {
    /// MoveIt 2.5
    Humble,
    /// MoveIt 2.12
    #[default]
    Jazzy,
    /// MoveIt 2.14
    Kilted,
    /// MoveIt 2.15
    Lyrical,
}

impl Distro {
    /// From the oldest to the newest.
    pub const ALL: [Self; 4] = [Self::Humble, Self::Jazzy, Self::Kilted, Self::Lyrical];

    /// As in `/opt/ros/jazzy`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Humble => "humble",
            Self::Jazzy => "jazzy",
            Self::Kilted => "kilted",
            Self::Lyrical => "lyrical",
        }
    }

    /// Its table: owner, name, kind.
    pub(super) fn names(self) -> impl Iterator<Item = (&'static str, &'static str, &'static str)> {
        let table = match self {
            Self::Humble => include_str!("names/humble.tsv"),
            Self::Jazzy => include_str!("names/jazzy.tsv"),
            Self::Kilted => include_str!("names/kilted.tsv"),
            Self::Lyrical => include_str!("names/lyrical.tsv"),
        };
        let lines = table.lines().filter(|l| !l.starts_with('#'));
        lines.filter_map(|line| {
            let mut parts = line.split('\t');
            Some((parts.next()?, parts.next()?, parts.next()?))
        })
    }

    /// All names of an owner, and their kinds.
    pub(super) fn of(self, owner: &str) -> Vec<(&'static str, &'static str)> {
        let own = self.names().filter(|(o, ..)| *o == owner);
        own.map(|(_, name, kind)| (name, kind)).collect()
    }

    pub(super) fn has(self, owner: &str, name: &str) -> bool {
        self.names().any(|(o, n, _)| o == owner && n == name)
    }

    /// The other versions that have such a name, if this one does not.
    pub(super) fn elsewhere(self, owner: &str, name: &str) -> Option<String> {
        if self.has(owner, name) {
            return None;
        }
        let others = Self::ALL.into_iter().filter(|other| other.has(owner, name));
        let others: Vec<String> = others.map(|other| other.to_string()).collect();
        (!others.is_empty()).then(|| super::join(&others))
    }
}

impl fmt::Display for Distro {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = self.name();
        write!(f, "{}{}", name[..1].to_uppercase(), &name[1..])
    }
}

impl FromStr for Distro {
    type Err = String;

    fn from_str(text: &str) -> Result<Self, String> {
        let all = Self::ALL.into_iter();
        let mut same = all.filter(|distro| text.eq_ignore_ascii_case(distro.name()));
        same.next().ok_or_else(|| {
            let names = Self::ALL.map(Self::name);
            format!("'{text}' is none of {}", names.join(", "))
        })
    }
}
