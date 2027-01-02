//! `rr-nav --check`: what is wrong with parameter files for Nav2 itself. On GitHub it
//! marks the lines.

use std::fmt::Write as _;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use rust_robotics::navigation::nav2::check::{Check, Known, Outcome};

use super::Result;

/// On one line, whatever the names in a file are made of.
fn plain(text: &str) -> String {
    let text = text.replace(['\r', '\n'], " ");
    text.chars().filter(|c| !c.is_control()).collect()
}

/// The name of a file from the top of the checkout on GitHub, for its marks.
fn on_github(file: &Path) -> Option<String> {
    let top = std::env::var_os("GITHUB_WORKSPACE")?;
    let top = Path::new(&top).canonicalize().ok()?;
    let file = file.canonicalize().ok()?;
    let name = plain(&file.strip_prefix(top).ok()?.to_string_lossy());
    let name = if cfg!(windows) {
        name.replace('\\', "/")
    } else {
        name
    };
    let name = name.replace('%', "%25").replace(':', "%3A");
    Some(name.replace(',', "%2C"))
}

/// Which Nav2 the files are for.
#[derive(Debug, Default)]
pub struct Versions {
    pub nav2: Option<String>,
    /// The one before, to look only at what is different.
    pub from: Option<String>,
    /// A table of another one.
    pub parameters: Option<PathBuf>,
    /// Parameter files that the trees are used with, which are not checked themselves.
    pub with: Vec<PathBuf>,
}

fn version(name: &str) -> Result<Known> {
    let known = Known::of(name);
    known.ok_or_else(|| {
        let all: Vec<&str> = Known::distros().collect();
        format!(
            "there is no Nav2 for '{name}' here, only {}",
            all.join(", ")
        )
        .into()
    })
}

/// Whether all is well; an error if a file could not be looked at.
pub fn check(
    files: &[PathBuf],
    versions: &Versions,
    strict: bool,
    fix: Option<&Path>,
    tune: bool,
) -> Result<bool> {
    let mut known = match (&versions.parameters, &versions.nav2) {
        (Some(_), Some(_)) => return Err("--parameters and --nav2 are two versions".into()),
        (Some(file), None) => Known::parse(&std::fs::read_to_string(file)?)?,
        (None, Some(name)) => version(name)?,
        (None, None) => Known::default(),
    };
    let mut from = versions.from.as_deref().map(version).transpose()?;
    if from.is_some() && versions.nav2.is_none() && versions.parameters.is_none() {
        return Err("--upgrade-from needs --nav2 with the new version".into());
    }
    if from.as_ref().is_some_and(|f| f.distro() == known.distro()) {
        return Err("--nav2 and --upgrade-from are the same version".into());
    }
    // Trees can only ask for what the parameter files among these list.
    let given = files.iter().map(|f| (f, false));
    for (file, needed) in given.chain(versions.with.iter().map(|f| (f, true))) {
        let text = match std::fs::read_to_string(file) {
            Ok(text) => text,
            Err(e) if needed => return Err(format!("{}: {e}", file.display()).into()),
            // It is said below.
            Err(_) => continue,
        };
        let name = plain(&file.display().to_string());
        known = known.with_parameters(&name, &text);
        from = from.map(|f| f.with_parameters(&name, &text));
    }
    let github = std::env::var_os("GITHUB_ACTIONS").is_some_and(|v| v == "true");
    let mut summary = String::new();
    let (mut well, mut failed) = (true, 0);
    for file in files {
        let name = plain(&file.display().to_string());
        let looked = std::fs::read_to_string(file).map_err(|e| e.to_string());
        let text = looked.as_ref().cloned().unwrap_or_default();
        let mut moved = String::new();
        let looked = looked.and_then(|t| {
            let Some(from) = &from else {
                return Check::parse(&t, &known).map_err(|e| e.to_string());
            };
            let upgrade = Check::upgrade(&t, from, &known).map_err(|e| e.to_string())?;
            moved = upgrade.defaults();
            Ok(upgrade.check)
        });
        println!("{name}:");
        let _ = writeln!(summary, "\n### {}\n", name.replace('<', "&lt;"));
        let mut check = match looked {
            Ok(check) => check,
            Err(e) => {
                println!("could not be checked: {e}\n");
                let _ = writeln!(summary, "could not be checked");
                failed += 1;
                continue;
            }
        };
        println!("{moved}{check}\n");
        if let Some(out) = fix {
            let corrected = match tune {
                true => Check::take_advice(&text, &known)?,
                false => Check::correct_from(&text, from.as_ref(), &known)?,
            };
            std::fs::write(out, &corrected.text).map_err(|e| format!("{}: {e}", out.display()))?;
            for change in &corrected.changes {
                let done = if tune { "changed" } else { "corrected" };
                println!("{done} {change}");
            }
            check = corrected.check;
            let left = check.to_string();
            let left = left.lines().last().unwrap_or("");
            println!("{} written. {left}\n", plain(&out.display().to_string()));
        }
        well &= check.count(Outcome::Fails) == 0 && !(strict && check.count(Outcome::Ignored) > 0);
        if !github {
            continue;
        }
        for line in moved.lines() {
            let _ = writeln!(summary, "- {}", plain(line.trim()).replace('<', "&lt;"));
        }
        let place = on_github(file);
        if !check.findings.is_empty() || !check.advice.is_empty() {
            summary.push_str("| | Line | Setting | |\n|---|---|---|---|\n");
        }
        let findings = check.findings.iter().map(|found| {
            let word = match found.outcome {
                Outcome::Fails => "error",
                Outcome::Ignored => "warning",
                _ => "notice",
            };
            (word, found.line, &found.setting, found.what.clone())
        });
        let advice = check.advice.iter().map(|a| {
            let better = a
                .better()
                .map_or(String::new(), |b| format!("; better: {b}"));
            let what = format!("{}{better} (measured: {})", a.what, a.seen);
            ("notice", a.line, &a.setting, what)
        });
        for (word, line, setting, what) in findings.chain(advice) {
            let (setting, what) = (plain(setting), plain(&what));
            let cell = |t: &str| {
                t.replace('|', "\\|")
                    .replace('&', "&amp;")
                    .replace('<', "&lt;")
            };
            let row = (cell(&setting), cell(&what));
            let _ = writeln!(summary, "| {word} | {line} | `{}` | {} |", row.0, row.1);
            if let Some(place) = &place {
                let text = format!("{setting}: {what}").replace('%', "%25");
                println!("::{word} file={place},line={line},title=rr-nav::{text}");
            }
        }
        let last = check.to_string();
        let _ = writeln!(summary, "\n{}", last.lines().last().unwrap_or(""));
    }
    let page = std::env::var_os("GITHUB_STEP_SUMMARY").filter(|p| github && !p.is_empty());
    if let Some(page) = page {
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(page);
        file?.write_all(summary.as_bytes())?;
    }
    if failed > 0 {
        return Err(format!("{failed} could not be checked").into());
    }
    Ok(well)
}
