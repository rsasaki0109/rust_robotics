//! Looks for links of a whole robot that touch although somebody wrote down that
//! they never do.

use super::*;
use crate::robot_model::{Joint, JointType};

/// Two links that an SRDF calls `Never`, so that MoveIt lets them go through each
/// other, but that do touch.
#[derive(Debug, Clone, PartialEq)]
pub struct Overlooked {
    pub first: String,
    pub second: String,
    /// Of random states; may be 0, as rare ones are looked for.
    pub share: f64,
    /// Where they touch, for the joints between them and those that are not at zero,
    /// or as near to it as they can be, as something else would touch there.
    pub state: Vec<(String, f64)>,
    /// In that state nothing else touches that is checked, so that MoveIt takes it
    /// for a good one. If no such state was found, it sees that something is wrong
    /// by other links.
    pub unseen: bool,
}

impl Overlooked {
    /// They touch so often that hardly any motion were left if that was checked: the
    /// shapes are to be looked at, and not the SRDF.
    pub fn mostly(&self) -> bool {
        self.share >= 0.5
    }
}

impl std::fmt::Display for Overlooked {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Self { first, second, .. } = self;
        write!(f, "{first} and {second} do touch, ")?;
        match self.share * 100.0 {
            share if share <= 0.0 => write!(f, "in rare states")?,
            share if share < 1.0 => write!(f, "in less than 1 % of all states")?,
            share => write!(f, "in {share:.0} % of all states")?,
        }
        let state = self.state.iter().map(|(name, q)| format!("{name}={q:.4}"));
        let state: Vec<_> = state.collect();
        write!(f, ", such as at {}", state.join(", "))?;
        match self.unseen {
            true => write!(f, ", where MoveIt sees nothing wrong"),
            false => write!(f, ", where MoveIt sees other links touch"),
        }
    }
}

/// How the links of a robot move, whether or not they are on one chain.
struct Robot<'a> {
    model: &'a RobotModel,
    /// From the root on: the joint, the links before and after it, and which of
    /// `ranges` moves it, how far, and from where.
    joints: Vec<(&'a Joint, usize, usize, Option<By>)>,
    /// Limits of the joints that do not follow another.
    ranges: Vec<(&'a str, f64, f64)>,
    /// By their links.
    bodies: Vec<Vec<Body>>,
}

type By = (usize, f64, f64);
type State = Vec<f64>;

impl<'a> Robot<'a> {
    fn new(model: &'a RobotModel) -> Self {
        let index: HashMap<&str, usize> = (model.links.iter().enumerate())
            .map(|(k, link)| (&link.name[..], k))
            .collect();
        let moves = |joint: &Joint| {
            let kind = joint.joint_type;
            kind == JointType::Revolute
                || kind == JointType::Continuous
                || kind == JointType::Prismatic
        };
        let mut ranges = Vec::new();
        for joint in model.joints.iter().filter(|j| moves(j)) {
            if model.leader(joint).is_none() {
                let turns = joint.joint_type == JointType::Continuous;
                let limits = joint.limits.filter(|l| !turns && l.lower <= l.upper);
                let (lower, upper) = limits
                    .map_or((-std::f64::consts::PI, std::f64::consts::PI), |l| {
                        (l.lower, l.upper)
                    });
                ranges.push((&joint.name[..], lower, upper));
            }
        }
        let of = |name: &str| ranges.iter().position(|r| r.0 == name);
        let mut joints = Vec::new();
        let mut known = vec![false; model.links.len()];
        for (link, known) in model.links.iter().zip(&mut known) {
            *known = model.joints.iter().all(|j| j.child != link.name);
        }
        loop {
            let before = joints.len();
            for joint in &model.joints {
                let ends = index
                    .get(&joint.parent[..])
                    .zip(index.get(&joint.child[..]));
                let Some((&parent, &child)) = ends else {
                    continue;
                };
                if !known[parent] || known[child] {
                    continue;
                }
                known[child] = true;
                let by = match model.leader(joint) {
                    _ if !moves(joint) => None,
                    Some((leader, times, plus)) => of(&leader.name).map(|k| (k, times, plus)),
                    None => of(&joint.name).map(|k| (k, 1.0, 0.0)),
                };
                joints.push((joint, parent, child, by));
            }
            if joints.len() == before {
                break;
            }
        }
        let bodies = model.links.iter().enumerate().map(|(k, link)| {
            let each = link.collisions.iter().filter_map(|shape| {
                Some(Body {
                    link: k,
                    local: bounding_capsule(&shape.geometry, &shape.origin)?,
                    solid: form_of(&shape.geometry).map(|form| Solid {
                        pose: Frame::new(&shape.origin),
                        form,
                    }),
                    held: None,
                    owner: link.name.clone(),
                })
            });
            each.collect()
        });
        Self {
            model,
            joints,
            bodies: bodies.collect(),
            ranges,
        }
    }

    /// Where the links are, as seen from the root.
    fn frames(&self, q: &[f64]) -> Vec<Frame> {
        let mut poses = vec![Isometry3::identity(); self.model.links.len()];
        for &(joint, parent, child, by) in &self.joints {
            let at = by.map_or(0.0, |(k, times, plus)| times * q[k] + plus);
            let moved = joint.axis.into_inner() * at;
            let moved = match joint.joint_type {
                JointType::Prismatic => Isometry3::new(moved, Vector3::zeros()),
                _ => Isometry3::new(Vector3::zeros(), moved),
            };
            poses[child] = poses[parent] * joint.origin * moved;
        }
        poses.iter().map(Frame::new).collect()
    }

    fn placed(&self, frames: &[Frame], link: usize) -> Vec<Placed> {
        let bodies = self.bodies[link].iter();
        bodies.map(|body| body.placed(&frames[link])).collect()
    }

    /// The joints that move one of these links past the other.
    fn between(&self, links: (usize, usize)) -> Vec<usize> {
        let above = |mut link: usize| {
            let mut all = BTreeSet::new();
            while let Some(joint) = self.joints.iter().position(|j| j.2 == link) {
                all.insert(joint);
                link = self.joints[joint].1;
            }
            all
        };
        let (a, b) = (above(links.0), above(links.1));
        let moved = a.symmetric_difference(&b);
        let moved: BTreeSet<usize> = moved
            .filter_map(|&k| self.joints[k].3.map(|by| by.0))
            .collect();
        moved.into_iter().collect()
    }

    fn random(&self, rng: &mut StdRng) -> State {
        let each = self.ranges.iter().map(|&(_, lower, upper)| {
            if lower < upper {
                rng.random_range(lower..=upper)
            } else {
                lower
            }
        });
        each.collect()
    }

    /// The nearest to zero, but for the joints that are given.
    fn state(&self, given: &[(String, f64)]) -> State {
        let each = self.ranges.iter().map(|&(name, lower, upper)| {
            let given = given.iter().find(|(n, _)| n == name);
            given.map_or(0.0, |(_, q)| *q).max(lower).min(upper)
        });
        each.collect()
    }

    fn distance(&self, q: &[f64], links: (usize, usize), enough: f64) -> f64 {
        let frames = self.frames(q);
        let (a, b) = (self.placed(&frames, links.0), self.placed(&frames, links.1));
        least(&a, &b, 0.0, enough)
    }

    /// With the joints that make no difference at rest.
    fn only(&self, q: &[f64], joints: &[usize], rest: &State) -> State {
        let mut state = rest.clone();
        for &k in joints {
            state[k] = q[k];
        }
        state
    }

    /// Whether any of these pairs touches.
    fn any_touch(&self, q: &[f64], pairs: &[(usize, usize)]) -> bool {
        let frames = self.frames(q);
        let links = 0..self.bodies.len();
        let placed: Vec<_> = links.map(|link| self.placed(&frames, link)).collect();
        let mut pairs = pairs.iter();
        pairs.any(|&(a, b)| least(&placed[a], &placed[b], 0.0, MOTION_MARGIN) <= 0.0)
    }

    /// Goes from random states to where they are ever closer. The first where they
    /// touch and none of `checked` do, or else the first where they touch.
    fn search(
        &self,
        links: (usize, usize),
        joints: &[usize],
        checked: &[(usize, usize)],
        rest: &State,
        seed: u64,
    ) -> Option<(State, bool)> {
        const STARTS: usize = 20;
        const STEPS: usize = 100;
        let mut rng = StdRng::seed_from_u64(seed);
        let mut any = None;
        let alone = (0..STARTS).find_map(|_| {
            let mut q = self.random(&mut rng);
            let mut nearest = self.distance(&q, links, f64::INFINITY);
            let mut step = 0.3;
            for _ in 0..STEPS {
                if nearest <= 0.0 {
                    break;
                }
                let mut next = q.clone();
                for &k in joints {
                    let (_, lower, upper) = self.ranges[k];
                    let by = step * (upper - lower) * rng.random_range(-1.0..=1.0);
                    next[k] = (q[k] + by).max(lower).min(upper);
                }
                let there = self.distance(&next, links, nearest);
                if there < nearest {
                    (q, nearest) = (next, there);
                } else {
                    step *= 0.93;
                }
            }
            if nearest > 0.0 {
                return None;
            }
            let q = self.only(&q, joints, rest);
            if !self.any_touch(&q, checked) {
                return Some(q);
            }
            any.get_or_insert(q);
            None
        });
        alone.map(|q| (q, true)).or(any.map(|q| (q, false)))
    }
}

/// The first state, unless only the second is one where nothing else touches.
fn better(a: Option<(State, bool)>, b: Option<(State, bool)>) -> Option<(State, bool)> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.1 && !a.1 { b } else { a }),
        (a, b) => a.or(b),
    }
}

fn least(a: &[Placed], b: &[Placed], padding: f64, enough: f64) -> f64 {
    let need = Need {
        padding,
        least: enough,
        enough,
    };
    let each = a
        .iter()
        .flat_map(|a| b.iter().map(move |b| a.distance(b, need)));
    each.fold(f64::INFINITY, f64::min)
}

/// Which of these links touch, looked for in this many random states of the whole
/// robot and, for those that come close in one, on purpose. Those that touch in
/// one of `poses`, where somebody has been, or in nearly all states are believed
/// not to matter. `states` are looked at as well. `disabled` are all links that are
/// not checked, for whatever reason.
pub(crate) fn overlooked(
    model: &RobotModel,
    never: &[(&str, &str)],
    disabled: &HashSet<(&str, &str)>,
    poses: &[&[(String, f64)]],
    states: &[Vec<(String, f64)>],
    samples: usize,
    seed: u64,
) -> Vec<Overlooked> {
    /// Links that touch in more of all states do so by design.
    const ALWAYS: f64 = 0.95;
    /// Links that stay further apart than this \[m\] in all random states are not
    /// looked at again.
    const CLOSE: f64 = 0.02;
    let robot = Robot::new(model);
    let index = |name: &str| model.links.iter().position(|l| l.name == name);
    let mut pairs = Vec::new();
    for (a, b) in never {
        let Some(links) = index(a).zip(index(b)) else {
            continue;
        };
        let shaped = |k: usize| !robot.bodies[k].is_empty();
        let joints = robot.between(links);
        if links.0 != links.1 && shaped(links.0) && shaped(links.1) && !joints.is_empty() {
            pairs.push((links, joints));
        }
    }
    let mut checked = Vec::new();
    for (a, one) in model.links.iter().enumerate() {
        for (b, other) in model.links.iter().enumerate().skip(a + 1) {
            let (x, y) = (&one.name[..], &other.name[..]);
            let ignored = disabled.contains(&(x, y)) || disabled.contains(&(y, x));
            if !ignored && !robot.bodies[a].is_empty() && !robot.bodies[b].is_empty() {
                checked.push((a, b));
            }
        }
    }
    let used: BTreeSet<usize> = pairs.iter().flat_map(|((a, b), _)| [*a, *b]).collect();
    let zero = robot.state(&[]);
    // Not one where something else touches, which would be all that is seen.
    let mut rng = StdRng::seed_from_u64(seed);
    let together = robot.state(&poses.concat());
    let more = (0..100).map(|_| robot.random(&mut rng));
    let mut rests = [zero.clone(), together].into_iter().chain(more);
    let rest = rests.find(|q| !robot.any_touch(q, &checked));
    let rest = rest.unwrap_or(zero.clone());
    // How often each two touch, the first state where they do and whether it is one
    // where only such links do, and whether they come close.
    type Seen = (usize, Option<(State, bool)>, bool);
    let look = |states: &[State]| {
        let mut seen: Vec<Seen> = vec![(0, None, false); pairs.len()];
        for q in states {
            let frames = robot.frames(q);
            let mut placed = vec![Vec::new(); model.links.len()];
            for &link in &used {
                placed[link] = robot.placed(&frames, link);
            }
            for ((hits, first, close), (links, joints)) in seen.iter_mut().zip(&pairs) {
                let near = if *close { 0.0 } else { CLOSE };
                let nearest = least(
                    &placed[links.0],
                    &placed[links.1],
                    0.0,
                    near + MOTION_MARGIN,
                );
                *close |= nearest <= near;
                if nearest <= 0.0 {
                    *hits += 1;
                    if first.as_ref().map_or(true, |f| !f.1) {
                        let q = robot.only(q, joints, &rest);
                        let alone = !robot.any_touch(&q, &checked);
                        *first = better(first.take(), Some((q, alone)));
                    }
                }
            }
        }
        seen
    };
    let poses: Vec<State> = poses.iter().map(|given| robot.state(given)).collect();
    let in_poses = look(&poses);
    let given: Vec<State> = states.iter().map(|given| robot.state(given)).collect();
    let in_given = look(&given);
    let mut rng = StdRng::seed_from_u64(seed);
    let random: Vec<State> = (0..samples).map(|_| robot.random(&mut rng)).collect();
    let mut seen: Vec<Seen> = vec![(0, None, false); pairs.len()];
    for part in in_threads(&random, look) {
        for (all, more) in seen.iter_mut().zip(part) {
            all.0 += more.0;
            all.1 = better(all.1.take(), more.1);
            all.2 |= more.2;
        }
    }
    let is_alone = |state: &Option<(State, bool)>| state.as_ref().is_some_and(|s| s.1);
    let mut found = Vec::new();
    for (k, (links, joints)) in pairs.iter().enumerate() {
        let (hits, first, close) = seen[k].clone();
        let share = hits as f64 / samples.max(1) as f64;
        if in_poses[k].0 > 0 || share >= ALWAYS {
            continue;
        }
        let mut state = better(first, in_given[k].1.clone());
        if close && !is_alone(&state) {
            state = better(state, robot.search(*links, joints, &checked, &rest, seed));
        }
        if let Some((state, unseen)) = state {
            let name = |k: usize| model.links[k].name.clone();
            let is_told = |k: &usize| joints.contains(k) || state[*k] != zero[*k];
            let each = (0..state.len()).filter(is_told);
            found.push(Overlooked {
                first: name(links.0),
                second: name(links.1),
                share,
                unseen,
                state: each
                    .map(|k| (robot.ranges[k].0.to_string(), state[k]))
                    .collect(),
            });
        }
    }
    found.sort_by(|a, b| {
        let by_share = b.share.total_cmp(&a.share);
        b.unseen.cmp(&a.unseen).then(by_share)
    });
    found
}
