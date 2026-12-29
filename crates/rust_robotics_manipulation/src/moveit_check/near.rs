//! What somebody may have meant.

/// How many letters have to be put in, taken out, changed or swapped.
fn distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    let mut rows = vec![(0..=b.len()).collect::<Vec<usize>>()];
    for i in 1..=a.len() {
        let mut row = vec![i];
        for j in 1..=b.len() {
            let change = usize::from(a[i - 1] != b[j - 1]);
            let mut best = (rows[i - 1][j] + 1)
                .min(row[j - 1] + 1)
                .min(rows[i - 1][j - 1] + change);
            if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                best = best.min(rows[i - 2][j - 2] + 1);
            }
            row.push(best);
        }
        rows.push(row);
    }
    rows[a.len()][b.len()]
}

/// The one name that is close enough to be meant, if there is only one.
pub(super) fn near<'a>(name: &str, all: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    let bare = |name: &str| {
        let name = name.chars().filter(|c| !"_-".contains(*c));
        name.collect::<String>().to_ascii_lowercase()
    };
    // `has_jerk` is not meant to be `max_jerk`.
    let first = |name: &str| {
        let first = name.split('_').next().unwrap_or_default().to_owned();
        ["has", "max", "min"].contains(&&first[..]).then_some(first)
    };
    let own = bare(name);
    let mut all: Vec<&str> = all.collect();
    all.retain(|other| match (first(name), first(other)) {
        (Some(a), Some(b)) => a == b,
        _ => true,
    });
    let mut longer = all
        .iter()
        .filter(|n| own.len() >= 6 && bare(n).starts_with(&own));
    if let (Some(one), None) = (longer.next(), longer.next()) {
        return Some(one);
    }
    let mut best: Option<(usize, &str)> = None;
    let mut several = false;
    for other in all {
        let with = bare(other);
        let shorter = own.chars().count().min(with.chars().count());
        let most = match shorter {
            0..=2 => 0,
            3..=6 => 1,
            7..=19 => 2,
            _ => 3,
        };
        if own.len().abs_diff(with.len()) > 4 * most {
            continue;
        }
        let far = match own == with {
            true => 0,
            false => distance(&own, &with),
        };
        if far > most {
            continue;
        }
        match best {
            Some((nearest, _)) if nearest < far => {}
            Some((nearest, before)) if nearest == far => several |= before != other,
            _ => (best, several) = (Some((far, other)), false),
        }
    }
    best.filter(|_| !several).map(|(_, name)| name)
}

#[cfg(test)]
mod tests {
    use super::near;

    #[test]
    fn only_what_is_close_is_meant() {
        let names = ["max_velocity", "max_acceleration", "max_jerk", "type"];
        let of = |name| near(name, names.into_iter());
        assert_eq!(of("max_velocty"), Some("max_velocity"));
        assert_eq!(of("maxVelocity"), Some("max_velocity"));
        assert_eq!(of("typ"), Some("type"));
        assert_eq!(of("max_effort"), None);
        assert_eq!(of("t"), None);
        assert_eq!(of("min_velocity"), None);
        let jerk = ["has_jerk_limits", "max_jerk"];
        assert_eq!(near("has_jerk", jerk.into_iter()), Some("has_jerk_limits"));
        // Which of the two?
        assert_eq!(near("joint_3", ["joint_1", "joint_2"].into_iter()), None);
        assert_eq!(near("joint11", ["joint_1"].into_iter()), Some("joint_1"));
    }
}
