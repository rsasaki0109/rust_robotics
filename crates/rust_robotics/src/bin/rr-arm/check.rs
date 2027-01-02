//! `rr-arm --check`: says what is wrong and nothing else, for programs that look at
//! every change of a robot. On GitHub it marks the lines.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use rust_robotics::manipulation::moveit;
use rust_robotics::manipulation::moveit_check::{Advice, Config};
use rust_robotics::manipulation::real_path;
use rust_robotics::manipulation::setup::{ArmSetup, Finding, Severity};

use super::{read, use_moveit, Options, Result};

/// Something that is wrong, and where.
struct Problem {
    severity: Severity,
    file: PathBuf,
    line: Option<usize>,
    what: String,
}

/// What makes trouble once the arm moves.
struct Trouble {
    file: PathBuf,
    advice: Advice,
}

/// On one line, whatever the names in a file are made of.
fn plain(text: &str) -> String {
    let text = text.replace(['\r', '\n'], " ");
    text.chars().filter(|c| !c.is_control()).collect()
}

fn word(severity: Severity) -> &'static str {
    match severity {
        Severity::Error => "error",
        Severity::Warning => "warning",
        Severity::Note => "note",
    }
}

/// Where a pose is written: in the SRDF, or in a xacro file next to it.
fn place_of_pose(srdf: &Path, name: &str) -> (PathBuf, Option<usize>) {
    let mut files = vec![srdf.to_path_buf()];
    if srdf.extension().is_some_and(|e| e == "xacro") {
        let beside = srdf.parent().and_then(|dir| std::fs::read_dir(dir).ok());
        let mut beside: Vec<_> = (beside.into_iter().flatten().flatten())
            .map(|entry| entry.path())
            .filter(|path| path.extension().is_some_and(|e| e == "xacro"))
            .collect();
        beside.sort_unstable();
        files.append(&mut beside);
    }
    let found = (files.into_iter()).find_map(|f| line_of_pose(&f, name).map(|k| (f, Some(k))));
    found.unwrap_or((srdf.to_path_buf(), None))
}

fn line_of_pose(file: &Path, name: &str) -> Option<usize> {
    let text = std::fs::read_to_string(file).ok()?;
    let is_it = |line: &str| {
        let named = [format!("name=\"{name}\""), format!("name='{name}'")];
        line.contains("<group_state") && named.iter().any(|n| line.contains(n))
    };
    text.lines().position(is_it).map(|k| k + 1)
}

/// What there is to say of a robot and its settings.
#[derive(Default)]
struct Said {
    problems: Vec<Problem>,
    trouble: Vec<Trouble>,
    /// Pairs of links that were looked at.
    never: usize,
    /// The YAML files that were looked at.
    parts: Vec<&'static str>,
}

/// What is wrong with the YAML files, and how many there are.
fn in_config(options: &Options) -> Result<Said> {
    let Some(found) = &options.found else {
        return Ok(Said::default());
    };
    let mut config = Config::read(found, &options.setup.package_dirs)?;
    config.distro = options.ros;
    if let Some(folder) = &options.fix_all {
        super::fix_config(folder, &config, options)?;
    }
    let path = |part| config.files.get(part).map(|file| file.path.clone());
    let check = match options.upgrade_from {
        Some(from) => config.upgrade(from),
        None => config.check(),
    };
    let problems = check.findings.into_iter().map(|finding| Problem {
        severity: finding.severity,
        file: path(finding.part).unwrap_or_default(),
        line: Some(finding.line),
        what: finding.to_string(),
    });
    let names = config.files.files.iter().map(|file| file.part.name());
    let trouble = check.advice.into_iter().map(|advice| Trouble {
        file: path(advice.part).unwrap_or_default(),
        advice,
    });
    Ok(Said {
        problems: problems.collect(),
        trouble: trouble.collect(),
        never: 0,
        parts: names.collect(),
    })
}

/// What is wrong with one robot and its settings, and what was looked at.
fn look(options: &Options) -> Result<Said> {
    let (urdf, _) = read(options)?;
    let mut said = in_config(options)?;
    if options.upgrade_from.is_some() {
        // The robot is the same with every version.
        return Ok(said);
    }
    let mut problems = std::mem::take(&mut said.problems);
    let mut setup = ArmSetup::from_urdf_str(&urdf, &options.file, &options.setup);
    let broken = |p: &Problem| p.severity == Severity::Error;
    if setup.is_err() && options.setup.joint_limits.is_some() && problems.iter().any(broken) {
        // It is no YAML, which was said.
        let mut without = options.setup.clone();
        without.joint_limits = None;
        setup = ArmSetup::from_urdf_str(&urdf, &options.file, &without);
    }
    let setup = setup?;
    let srdf = options.found.as_ref().map(|found| &found.srdf);
    for finding in &setup.findings {
        let robot = (options.file.clone(), None);
        let (file, line) = match (finding, srdf) {
            // All of these are looked at below, on the whole robot.
            (Finding::NotNever { .. }, Some(_)) => continue,
            (Finding::BadPose { name, .. }, Some(srdf)) => place_of_pose(srdf, name),
            (Finding::NotThere(_) | Finding::NoGroup(_) | Finding::Ignored { .. }, Some(srdf)) => {
                (srdf.clone(), None)
            }
            (Finding::Wider(_) | Finding::Slowed { .. }, _) => match &options.setup.joint_limits {
                Some(limits) => (limits.clone(), None),
                None => robot,
            },
            _ => robot,
        };
        problems.push(Problem {
            severity: finding.severity(),
            file,
            line,
            what: finding.to_string(),
        });
    }
    let Some(found) = &options.found else {
        said.problems = problems;
        return Ok(said);
    };
    for pair in setup.overlooked(&options.setup) {
        let one = std::slice::from_ref(&pair);
        let fixed = found.without(one, &options.setup.package_dirs)?;
        let (severity, more) = match (pair.unseen, pair.mostly()) {
            // MoveIt takes a robot that touches itself for a good one.
            (true, false) => (
                Severity::Error,
                "Take the line out, so that it is checked. If they cannot touch on the real arm, write reason=\"User\"",
            ),
            (true, true) => (
                Severity::Error,
                "Hardly any motion would be left if that was checked, so look at their shapes. If they cannot touch on the real arm, write reason=\"User\"",
            ),
            (false, _) => (Severity::Warning, "The line is better taken out"),
        };
        let what = format!("The SRDF says never, but {pair}. {more}");
        let places: Vec<_> = match fixed.expanded {
            true => vec![(found.srdf.clone(), None)],
            false => (fixed.files.iter())
                .flat_map(|f| f.lines.iter().map(|&line| (f.original.clone(), Some(line))))
                .collect(),
        };
        // It is one mistake, even if several lines are to blame.
        for (file, line) in places.into_iter().take(1) {
            problems.push(Problem {
                severity,
                file,
                line,
                what: what.clone(),
            });
        }
    }
    if let Some(folder) = &options.fix {
        super::fix_srdf(folder, options, &setup)?;
    }
    let settings = setup.moveit.iter().flat_map(|m| &m.srdf.disabled);
    said.never = settings.filter(|(.., reason)| reason == "Never").count();
    problems.sort_by_key(|p| std::cmp::Reverse(p.severity));
    said.problems = problems;
    Ok(said)
}

/// All SRDF files in a folder.
fn srdfs_in(dir: &Path, deep: usize, found: &mut Vec<PathBuf>) {
    let all = std::fs::read_dir(dir).into_iter().flatten().flatten();
    for path in all.map(|entry| entry.path()) {
        if path.is_dir() && deep > 0 {
            srdfs_in(&path, deep - 1, found);
        } else if moveit::is_srdf(&path) {
            found.push(path);
        }
    }
}

/// Tells people and, if it runs there, GitHub.
struct Report {
    /// The checkout on GitHub, where files can be marked.
    workspace: Option<PathBuf>,
    here: PathBuf,
    /// For the page of the run.
    summary: String,
}

impl Report {
    fn new() -> Self {
        let on_github = std::env::var_os("GITHUB_ACTIONS").is_some_and(|v| v == "true");
        let workspace = std::env::var_os("GITHUB_WORKSPACE").filter(|_| on_github);
        Self {
            workspace: workspace.map(|dir| real_path(Path::new(&dir))),
            here: std::env::current_dir().map_or(PathBuf::new(), |dir| real_path(&dir)),
            summary: String::new(),
        }
    }

    /// As short as it can be named.
    fn name(&self, file: &Path) -> String {
        let full = real_path(file);
        let root = self.workspace.as_ref().unwrap_or(&self.here);
        let name = plain(&full.strip_prefix(root).unwrap_or(&full).to_string_lossy());
        // GitHub wants them so on Windows, too.
        match cfg!(windows) {
            true => name.replace('\\', "/"),
            false => name,
        }
    }

    fn problem(&mut self, problem: &Problem) {
        let (name, what) = (self.name(&problem.file), plain(&problem.what));
        let word = word(problem.severity);
        let place = match problem.line {
            Some(line) => format!("{name}:{line}"),
            None => name.clone(),
        };
        println!("{place}: {word}: {what}");
        if problem.severity != Severity::Note {
            self.mark(word, &name, problem.line, &what);
        }
    }

    fn trouble(&mut self, trouble: &Trouble) {
        let (name, advice) = (self.name(&trouble.file), &trouble.advice);
        println!("  {name}:{}: {advice}", advice.line);
        let better = advice.better();
        let better = better.map_or(String::new(), |b| format!("; better: {b}"));
        let what = format!(
            "{}: {}{better} (measured: {})",
            advice.setting, advice.what, advice.seen
        );
        self.mark("notice", &name, Some(advice.line), &plain(&what));
    }

    /// For the page of the run, and on GitHub at the line.
    fn mark(&mut self, word: &str, name: &str, line: Option<usize>, what: &str) {
        let place = match line {
            Some(line) => format!("{name}:{line}"),
            None => name.to_owned(),
        };
        let (what_, place_) = (what.replace('|', "\\|"), place.replace('|', "\\|"));
        let what_ = what_.replace('&', "&amp;").replace('<', "&lt;");
        let _ = writeln!(self.summary, "| {word} | `{place_}` | {what_} |");
        if self.workspace.is_some() {
            let text = what.replace('%', "%25");
            let mut at = String::new();
            if !Path::new(name).is_absolute() {
                let name = name.replace('%', "%25");
                let name = name.replace(':', "%3A").replace(',', "%2C");
                let _ = write!(at, "file={name},");
                if let Some(line) = line {
                    let _ = write!(at, "line={line},");
                }
            }
            println!("::{word} {at}title=rr-arm::{text}");
        }
    }

    fn write(&self) -> Result<()> {
        let path = std::env::var_os("GITHUB_STEP_SUMMARY").filter(|p| !p.is_empty());
        if let (Some(path), true) = (path, self.workspace.is_some()) {
            let mut file = std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(path)?;
            file.write_all(self.summary.as_bytes())?;
        }
        Ok(())
    }
}

/// Checks a robot, or all of a `*_moveit_config` that is for several. Whether all is
/// well; an error if something could not be looked at.
pub fn check(options: &Options, strict: bool) -> Result<bool> {
    let mut all = vec![options.clone()];
    let mut srdf = &options.file;
    let mut urdf = None;
    if let Some(moveit) = &options.moveit {
        (srdf, urdf) = (moveit, Some(&options.file));
    }
    if srdf.is_dir() {
        let setup = &options.setup;
        let urdf = urdf.map(PathBuf::as_path);
        let found = moveit::find(srdf, urdf, &setup.xacro_arguments, &setup.package_dirs);
        if let Err(error) = found {
            if !error.choices.is_empty() {
                let each = error.choices.into_iter().map(|choice| {
                    let mut one = options.clone();
                    match &mut one.moveit {
                        Some(moveit) => *moveit = choice,
                        None => one.file = choice,
                    }
                    one
                });
                all = each.collect();
            }
        }
    }
    let mut report = Report::new();
    if let Some(from) = options.upgrade_from {
        let what = format!(
            "What changes in the YAML files for MoveIt from ROS 2 {from} to {}:",
            options.ros
        );
        println!("{what}");
        let _ = writeln!(report.summary, "{what}");
    }
    let mut looked_at = Vec::new();
    let (mut errors, mut warnings, mut failed) = (0, 0, 0);
    for mut one in all {
        let asked = one.moveit.as_ref().unwrap_or(&one.file).clone();
        let looked = use_moveit(&mut one).and_then(|()| look(&one));
        let known = one.found.as_ref().map_or(&asked, |f| &f.srdf);
        looked_at.push(real_path(known));
        let name = report.name(one.found.as_ref().map_or(&asked, |f| &f.srdf));
        let _ = writeln!(report.summary, "\n### {}\n", name.replace('<', "&lt;"));
        let rows = "| | Where | What |\n|---|---|---|\n";
        match looked {
            Ok(said) => {
                let (problems, never) = (&said.problems, said.never);
                let count = |severity| problems.iter().filter(|p| p.severity == severity).count();
                let now = (count(Severity::Error), count(Severity::Warning));
                if now != (0, 0) || !said.trouble.is_empty() {
                    report.summary.push_str(rows);
                }
                for problem in problems {
                    report.problem(problem);
                }
                if !said.trouble.is_empty() {
                    println!("MoveIt takes these, and they make trouble once the arm moves:");
                }
                for trouble in &said.trouble {
                    report.trouble(trouble);
                }
                let parts = match said.parts.is_empty() {
                    true => "none".to_owned(),
                    false => said.parts.join(", "),
                };
                let trouble = match said.trouble.len() {
                    0 => String::new(),
                    n => format!("trouble once it moves: {n}, "),
                };
                let what = format!(
                    "errors: {}, warnings: {}, {trouble}pairs of links called Never that were looked at: {never}, files of settings: {parts}",
                    now.0, now.1
                );
                println!("{name}: {what}");
                let _ = writeln!(report.summary, "\n{what}");
                errors += now.0;
                warnings += now.1;
            }
            Err(error) => {
                failed += 1;
                report.summary.push_str(rows);
                report.problem(&Problem {
                    severity: Severity::Error,
                    file: asked,
                    line: None,
                    what: format!("could not be checked: {error}"),
                });
            }
        }
    }
    if srdf.is_dir() {
        let mut others = Vec::new();
        srdfs_in(srdf, 5, &mut others);
        others.retain(|path| {
            let full = real_path(path);
            !looked_at.contains(&full)
        });
        others.sort_unstable();
        let names: Vec<_> = others.iter().map(|path| report.name(path)).collect();
        if !names.is_empty() {
            let what = format!(
                "Not looked at, as they are a part of others or no robot was found for them (name one to see why): {}",
                names.join(", ")
            );
            println!("{what}");
            let _ = writeln!(report.summary, "\n{}", what.replace('<', "&lt;"));
        }
    }
    report.write()?;
    if failed > 0 {
        return Err(format!("{failed} could not be checked").into());
    }
    Ok(errors == 0 && (warnings == 0 || !strict))
}
