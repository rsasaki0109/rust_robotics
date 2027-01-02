//! An arm from the files of its description, dropped on the page: what was found
//! out about it, what is wrong with it, and plans to wherever its tool is
//! dragged. All of that is `rust_robotics::manipulation::setup`, without a disk.

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics::manipulation::constrained::{
    ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint,
};
use rust_robotics::manipulation::explain::{ExplainConfig, Goal};
use rust_robotics::manipulation::ik::{solve_ik, IkConfig};
use rust_robotics::manipulation::moveit::{self, MoveItError, MoveItFiles};
use rust_robotics::manipulation::moveit_check::{Check, Config, Distro};
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::sample_robots::{arm6_with_fingers, ARM6_URDF};
use rust_robotics::manipulation::setup::{
    find_arms, ArmSetup, Files, Finding, SetupConfig, Severity, Trial,
};
use rust_robotics::manipulation::xacro::{self, Argument};
use rust_robotics::manipulation::{
    PlanRecord, PlanningScene, RecordedGoal, RobotModel, Shape, WorldObject,
};
use rust_robotics_core::RoboticsError;

use crate::files::{self, ending, Folder, Handle, Reader};
use crate::plan_replay::case::{Case, Record};
use crate::plan_replay::{view, PlanReplayDemo, Show};
use crate::ui_kit::{hint, section};

const WARNING: egui::Color32 = egui::Color32::from_rgb(255, 200, 90);
/// Random goals to try.
const TRIES: usize = 50;
/// How far the tool may tilt at first, and at most \[deg\].
const TILT: [f64; 2] = [5.0, 45.0];
/// Robots that can be chosen without a list to open.
const CHIPS: usize = 6;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sample {
    Six,
    Mistakes,
}

impl Sample {
    const ALL: [Self; 2] = [Self::Six, Self::Mistakes];

    fn slug(self) -> &'static str {
        match self {
            Self::Six => "arm",
            Self::Mistakes => "mistakes",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Six => "Six joints",
            Self::Mistakes => "With mistakes",
        }
    }

    fn folder(self) -> Folder {
        let urdf = match self {
            Self::Six => arm6_with_fingers(),
            // What goes wrong most often: a mesh that is not there, and
            // degrees where there should be radians.
            Self::Mistakes => ARM6_URDF
                .replace(
                    r#"<cylinder radius="0.05" length="0.4"/>"#,
                    r#"<mesh filename="package://my_arm/meshes/upper_arm.stl"/>"#,
                )
                .replace(r#"lower="-2.1" upper="2.1""#, r#"lower="-120" upper="120""#),
        };
        let handle = Handle::Bytes(urdf.into_bytes().into());
        vec![(format!("{}.urdf", self.slug()), handle)]
    }
}

/// How far it is with a robot.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Step {
    /// Nothing to do.
    Idle,
    /// The archives in what came last.
    Unpacking,
    Reading,
    /// As soon as the page has said so.
    SetUp {
        waited: bool,
    },
}

/// Where the tool is to get.
struct Aim {
    /// A state in which it is there, or was when there was one.
    q: Vec<f64>,
    pose: Isometry3<f64>,
    /// Roll, pitch and yaw \[deg\], as turning the tool by one of them changes
    /// what the others have to be.
    angles: [f64; 3],
    reached: bool,
    /// The joints were set, not the place of the tool.
    by_joints: bool,
}

impl Aim {
    fn at(scene: &PlanningScene, q: Vec<f64>) -> Self {
        let pose = scene.chain().forward_kinematics(&q);
        Self {
            q,
            angles: angles(&pose),
            pose,
            reached: true,
            by_joints: true,
        }
    }
}

/// Makes a URDF from a xacro file. Where the value of an argument makes no sense
/// and it was not given, one that does is chosen.
fn make(
    files: &Files,
    path: &str,
    given: &mut Vec<(String, String)>,
) -> Result<xacro::Xacro, Box<xacro::XacroError>> {
    const TRIES: usize = 4;
    for _ in 0..TRIES {
        let error = match xacro::from_files(files, path, given) {
            Ok(made) => return Ok(made),
            Err(error) => error,
        };
        match error.closest_choice() {
            Some((name, value)) if given.iter().all(|(n, _)| *n != name) => {
                given.push((name, value));
            }
            _ => return Err(error),
        }
    }
    xacro::from_files(files, path, given)
}

/// One argument to choose or to write; what it is now, if that changed.
fn argument_ui(
    ui: &mut egui::Ui,
    replay: &mut PlanReplayDemo,
    argument: &mut Argument,
) -> Option<(String, String)> {
    let before = argument.value.clone();
    let mut done = true;
    let place = format!("argument_{}", argument.name);
    if argument.choices.len() > 1 {
        ui.horizontal(|ui| {
            ui.label(&argument.name);
            let list = egui::ComboBox::from_id_salt(&place)
                .selected_text(&argument.value)
                .show_ui(ui, |ui| {
                    for choice in &argument.choices {
                        ui.selectable_value(&mut argument.value, choice.clone(), choice);
                    }
                });
            replay.place(place, &list.response);
        });
    } else if let "true" | "false" = &argument.value.to_lowercase()[..] {
        let mut on = argument.value.eq_ignore_ascii_case("true");
        let toggle = ui.checkbox(&mut on, &argument.name);
        replay.place(place, &toggle);
        if toggle.changed() {
            argument.value = on.to_string();
        }
    } else {
        ui.horizontal(|ui| {
            ui.label(&argument.name);
            // What is written is kept until it is finished.
            let id = ui.id().with(&place);
            let mut text = ui.data(|d| d.get_temp(id)).unwrap_or(before.clone());
            let field = ui.text_edit_singleline(&mut text);
            replay.place(place, &field);
            done = field.lost_focus();
            if field.has_focus() {
                ui.data_mut(|d| d.insert_temp(id, text));
            } else {
                ui.data_mut(|d| d.remove::<String>(id));
                argument.value = text;
            }
        });
    }
    (done && argument.value != before).then(|| (argument.name.clone(), argument.value.clone()))
}

fn is_srdf(path: &str) -> bool {
    moveit::is_srdf(std::path::Path::new(path))
}

fn angles(pose: &Isometry3<f64>) -> [f64; 3] {
    let (roll, pitch, yaw) = pose.rotation.euler_angles();
    [roll, pitch, yaw].map(f64::to_degrees)
}

pub struct YourArmDemo {
    sample: Option<Sample>,
    /// All that was dropped, by path, and its contents as far as they were read.
    handles: BTreeMap<String, Handle>,
    files: Files,
    /// What was asked for already.
    asked: BTreeSet<String>,
    reader: Reader,
    /// What came last, while its archives are unpacked.
    came: Folder,
    step: Step,
    error: Option<String>,
    /// Robots among the files, those with an arm first.
    robots: Vec<String>,
    robot: String,
    /// The URDF of it, which is another file where it is made from xacro.
    urdf: String,
    /// What a xacro file was given, and all that it can be given.
    given: Vec<(String, String)>,
    arguments: Vec<Argument>,
    /// Those that were chosen here, as those in the file do not work.
    guessed: Vec<String>,
    /// Packages that it names and that are not there.
    lacking: Vec<String>,
    /// The settings that were made for MoveIt, if there are any for this robot.
    moveit: Option<MoveItFiles>,
    /// Its YAML files and what is wrong with them.
    config: Option<(Config, Check)>,
    /// The version of ROS 2 that they are for, and the one that they were for.
    distros: (Distro, Option<Distro>),
    /// The group in them that was chosen.
    group: Option<String>,
    /// First and last link that were chosen.
    links: Option<(String, String)>,
    setup: Option<ArmSetup>,
    /// How long that took.
    took: Duration,
    /// Where it starts, if not at home.
    start: Option<Vec<f64>>,
    aim: Option<Aim>,
    /// How far the tool may tilt from how it is at the start \[deg\], if it is
    /// not to do as it likes.
    upright: Option<f64>,
    /// Something in the way.
    obstacle: Option<WorldObject>,
    /// Put it there once the arm is set up.
    box_next: bool,
    seed: u64,
    trial: Option<Trial>,
    trying: bool,
    saved: Option<String>,
    replay: PlanReplayDemo,
    /// The plan that was looked at last.
    seen: Option<u64>,
}

impl Default for YourArmDemo {
    fn default() -> Self {
        let mut replay = PlanReplayDemo::empty();
        replay.view.movable = true;
        Self {
            // Set up when it is first looked at.
            sample: Some(Sample::Six),
            handles: BTreeMap::new(),
            files: Files::default(),
            asked: BTreeSet::new(),
            reader: Reader::default(),
            came: Vec::new(),
            step: Step::Idle,
            error: None,
            robots: Vec::new(),
            robot: String::new(),
            urdf: String::new(),
            given: Vec::new(),
            arguments: Vec::new(),
            guessed: Vec::new(),
            lacking: Vec::new(),
            moveit: None,
            config: None,
            distros: Default::default(),
            group: None,
            links: None,
            setup: None,
            took: Duration::ZERO,
            start: None,
            aim: None,
            upright: None,
            obstacle: None,
            box_next: false,
            seed: 0,
            trial: None,
            trying: false,
            saved: None,
            replay,
            seen: None,
        }
    }
}

impl YourArmDemo {
    pub fn share_query(&self) -> String {
        // Files are not shared: only their owner has them.
        let sample = self.sample.unwrap_or(Sample::Six).slug();
        let boxed = u8::from(self.obstacle.is_some());
        let upright = self.upright.map(|tilt| format!("&urdf_upright={tilt:.0}"));
        let upright = upright.unwrap_or_default();
        format!("tab=urdf&urdf_sample={sample}&urdf_box={boxed}{upright}")
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let slug = crate::share::value(query, "urdf_sample");
        let sample = Sample::ALL.into_iter().find(|s| Some(s.slug()) == slug);
        if let Some(sample) = sample {
            self.choose(sample);
            self.box_next = crate::share::boolean(query, "urdf_box") == Some(true);
            let upright = crate::share::value(query, "urdf_upright");
            let upright = upright.and_then(|v| v.parse::<f64>().ok());
            self.upright = upright.map(|tilt| tilt.clamp(1.0, TILT[1]));
        }
    }

    fn choose(&mut self, sample: Sample) {
        self.forget();
        self.sample = Some(sample);
    }

    /// Nothing is known any more.
    fn forget(&mut self) {
        self.sample = None;
        self.box_next = false;
        self.handles.clear();
        self.files = Files::default();
        self.asked.clear();
        self.reader = Reader::default();
        self.robots.clear();
        self.choose_robot(String::new());
        self.drop_setup();
    }

    fn choose_robot(&mut self, robot: String) {
        self.robot = robot;
        self.urdf = self.robot.clone();
        self.links = None;
        (self.moveit, self.group) = (None, None);
        self.given.clear();
        self.arguments.clear();
        self.guessed.clear();
        self.lacking.clear();
    }

    /// The robot stays, what was made of it does not.
    fn drop_setup(&mut self) {
        self.step = Step::Idle;
        self.config = None;
        (self.setup, self.start, self.aim) = (None, None, None);
        self.obstacle = None;
        (self.trial, self.trying, self.saved) = (None, false, None);
        self.error = None;
        self.seen = None;
        self.replay.clear(String::new(), "");
    }

    /// Takes files that were dropped or chosen.
    pub fn open(&mut self, folder: Folder) {
        self.error = None;
        if folder.is_empty() {
            self.error = Some(
                "There is nothing of a robot in this: no .urdf, .xacro, .zip, .stl, .obj or .dae"
                    .into(),
            );
            return;
        }
        self.reader = Reader::default();
        self.came = folder;
        self.step = Step::Unpacking;
    }

    /// Whether files are missing that are named in the robot shown.
    fn lacks_meshes(&self) -> bool {
        let findings = self.setup.iter().flat_map(|s| &s.findings);
        let mut missing = findings.filter(|f| matches!(f, Finding::MeshesMissing { .. }));
        missing.next().is_some()
    }

    /// What came with nothing more to unpack: a robot, or what one lacks.
    fn sort_in(&mut self) {
        let came = std::mem::take(&mut self.came);
        let mut parts = came.iter().flat_map(|(path, _)| path.split('/'));
        let needed = parts.any(|part| self.lacking.iter().any(|l| l == part));
        // Settings for MoveIt go with the robot that is shown.
        let settings = came.iter().any(|(path, _)| is_srdf(path));
        let shown = self.sample.is_none() && !self.robot.is_empty();
        let needed = needed || settings && shown;
        if needed || self.lacks_meshes() {
            let mut files = self.files.clone();
            // One that was there before is read again: it may have been changed.
            for (path, _) in &came {
                files.add(path, None);
            }
            let count = |files: &Files| files.meshes_of(&self.urdf).map_or(0, |m| m.len());
            if needed || count(&files) > count(&self.files) {
                self.files = files;
                for (path, handle) in came {
                    self.asked.remove(&path);
                    self.handles.insert(path, handle);
                }
                self.drop_setup();
                self.step = Step::Reading;
                return;
            }
        }
        let robots = ["urdf", "xacro"];
        if !came
            .iter()
            .any(|(path, _)| robots.contains(&&ending(path)[..]) || is_srdf(path))
        {
            self.step = Step::Idle;
            let why = match self.lacks_meshes() {
                true => "The meshes that are missing are not in this.",
                false => "There is no .urdf and no .xacro in this.",
            };
            self.error = Some(why.to_owned());
            return;
        }
        self.forget();
        for (path, handle) in came {
            self.files.add(&path, None);
            self.handles.insert(path, handle);
        }
        self.step = Step::Reading;
    }

    /// Asks for those that were not asked for yet; whether there were any.
    fn ask(&mut self, ctx: &egui::Context, wanted: impl Fn(&str) -> bool) -> bool {
        let all = self.handles.iter();
        let new = all.filter(|(path, _)| wanted(path) && !self.asked.contains(*path));
        let new: Folder = new.map(|(p, h)| (p.clone(), h.clone())).collect();
        self.asked.extend(new.iter().map(|(path, _)| path.clone()));
        let any = !new.is_empty();
        if any {
            self.reader.read(ctx, new);
        }
        any
    }

    /// Puts the robots with an arm first, and of those the ones that are less
    /// deep down. Most xacro files are only a part of others.
    fn find_robots(&mut self) {
        let mut robots = Vec::new();
        let mut parts = BTreeSet::new();
        for path in self.handles.keys() {
            let is_xacro = ending(path) == "xacro";
            if is_srdf(path) || !is_xacro && ending(path) != "urdf" {
                continue;
            }
            let mut failed = false;
            let text = match is_xacro {
                true => {
                    let made = make(&self.files, path, &mut Vec::new());
                    failed = made.is_err();
                    made.map(|made| {
                        parts.extend(made.files.into_iter().skip(1));
                        made.urdf
                    })
                    .unwrap_or_default()
                }
                false => self.files.text(path).unwrap_or_default(),
            };
            let model = RobotModel::from_urdf_str(&text);
            let armed = model.is_ok_and(|model| !find_arms(&model).is_empty());
            // Named like that, it is the whole robot and no part of one.
            let part = is_xacro && !path.ends_with(".urdf.xacro");
            robots.push((!armed, !failed, is_xacro, part, path.clone()));
        }
        let armed = robots.iter().any(|r| !r.0);
        let named = robots.iter().any(|r| !r.3);
        robots.retain(|(unarmed, fine, is_xacro, part, path)| {
            let part_of = parts.contains(std::path::Path::new(path));
            // One that lacks something could be the robot that is meant.
            let hopeless = armed && (*fine || *part) || !armed && named && *part;
            !*is_xacro || !*unarmed && !part_of || *unarmed && !part_of && !hopeless
        });
        robots.sort_by_key(|(unarmed, fine, is_xacro, part, path)| {
            let depth = path.matches('/').count();
            (*unarmed, *fine, *is_xacro, *part, depth, path.clone())
        });
        self.robots = robots.into_iter().map(|r| r.4).collect();
        let first = self.robots.first().cloned().unwrap_or_default();
        self.choose_robot(first);
    }

    /// Looks for settings that were made for MoveIt: those for the robot, or for any
    /// if it is not known yet.
    fn find_moveit(&mut self) -> Option<MoveItError> {
        // Those of the packages, and else of the folders.
        let mut roots = BTreeSet::new();
        for path in self.handles.keys().filter(|path| is_srdf(path)) {
            let mut up = std::path::Path::new(path).ancestors().skip(1);
            let near = up.clone().next();
            let package = up.find(|dir| {
                let file = dir.join("package.xml");
                self.handles.contains_key(&*file.to_string_lossy())
            });
            roots.extend(package.or(near).map(std::path::Path::to_path_buf));
        }
        let known = !self.robot.is_empty();
        let robot = known.then_some(std::path::Path::new(&self.robot));
        let mut best: Option<MoveItFiles> = None;
        let mut failed: Option<MoveItError> = None;
        for root in roots {
            match moveit::find_in_files(&self.files, &root, robot, &self.given) {
                Ok(found) if best.as_ref().map_or(true, |b| b.fits < found.fits) => {
                    best = Some(found);
                }
                Ok(_) => {}
                Err(e) => {
                    failed.get_or_insert(e);
                }
            }
        }
        // They are for another robot.
        const ENOUGH: f64 = 0.6;
        self.moveit = best.filter(|b| b.fits >= ENOUGH);
        failed.filter(|_| self.moveit.is_none())
    }

    /// Makes the URDF if the robot is a xacro file; whether there is one.
    fn make_urdf(&mut self) -> bool {
        if ending(&self.robot) != "xacro" {
            return true;
        }
        let before = self.given.len();
        let made = make(&self.files, &self.robot, &mut self.given);
        let chosen = self.given.iter().skip(before).map(|(name, _)| name.clone());
        self.guessed.extend(chosen);
        match made {
            Ok(made) => {
                self.urdf = format!("{}.urdf", self.robot);
                self.files.add(&self.urdf, Some(made.urdf.into_bytes()));
                self.arguments = made.arguments;
                self.lacking = made.missing_packages;
                true
            }
            Err(e) => {
                self.error = Some(match e.missing_packages.is_empty() {
                    true => e.to_string(),
                    false => format!(
                        "{e}. Drop the folder of the package {} as well: it is added.",
                        e.missing_packages.join(", ")
                    ),
                });
                self.arguments = e.arguments;
                self.lacking = e.missing_packages;
                false
            }
        }
    }

    fn advance(&mut self, ctx: &egui::Context) {
        match self.step {
            Step::Idle => {
                if let (Some(sample), true) = (self.sample, self.handles.is_empty()) {
                    for (path, handle) in sample.folder() {
                        self.files.add(&path, None);
                        self.handles.insert(path, handle);
                    }
                    self.step = Step::Reading;
                    ctx.request_repaint();
                }
            }
            Step::Unpacking => {
                for (path, bytes) in self.reader.take() {
                    let files = bytes.and_then(|bytes| crate::zip::list(&bytes.into()));
                    match files {
                        Ok(files) => {
                            let files = files.into_iter();
                            // One in another one is left alone.
                            let files = files
                                .filter(|(path, _)| files::of_robot(path) && ending(path) != "zip");
                            self.came
                                .extend(files.map(|(path, file)| (path, Handle::Packed(file))));
                        }
                        Err(e) => {
                            self.error = Some(format!("{path}: {e}"));
                            self.step = Step::Idle;
                            self.came.clear();
                            return;
                        }
                    }
                }
                let is_zip = |f: &(String, Handle)| ending(&f.0) == "zip";
                let zips: Folder = self.came.iter().filter(|f| is_zip(f)).cloned().collect();
                self.came.retain(|f| !is_zip(f));
                if !zips.is_empty() {
                    self.reader.read(ctx, zips);
                } else if self.reader.left() == 0 {
                    self.sort_in();
                }
                ctx.request_repaint();
            }
            Step::Reading => {
                for (path, read) in self.reader.take() {
                    match read {
                        Ok(bytes) => self.files.add(path, Some(bytes)),
                        // It is a mesh that is missing, or no robot.
                        Err(e) => self.error = Some(format!("{path}: {e}")),
                    }
                }
                self.replay.wait("Reading…");
                if self.reader.left() > 0 {
                    return;
                }
                ctx.request_repaint();
                let name = |path: &str| path.rsplit('/').next().unwrap_or(path).to_owned();
                let texts = ["urdf", "xacro", "srdf", "yaml", "yml", "setup_assistant"];
                let is_text = |p: &str| texts.contains(&&ending(p)[..]) || files::is_launch(p);
                if self.ask(ctx, |p| is_text(p) || name(p) == "package.xml") {
                    return;
                }
                if self.robot.is_empty() {
                    // What the settings are for goes before what is found.
                    let failed = self.find_moveit();
                    let found = self.moveit.take();
                    self.find_robots();
                    if let Some(found) = found {
                        let robot = found.urdf.to_string_lossy().into_owned();
                        self.robots.retain(|r| *r != robot);
                        self.robots.insert(0, robot.clone());
                        self.choose_robot(robot);
                    } else if let (Some(e), true) = (failed, self.robot.is_empty()) {
                        self.lacking.clone_from(&e.missing_packages);
                        self.error = Some(match e.missing_packages.is_empty() {
                            true => e.to_string(),
                            false => format!("{e}. Drop its folder as well: it is added."),
                        });
                        self.replay.clear(String::new(), "");
                        self.step = Step::Idle;
                        return;
                    }
                }
                self.find_moveit();
                if let Some(moveit) = &self.moveit {
                    for (name, value) in &moveit.xacro_arguments {
                        if self.given.iter().all(|(n, _)| n != name) {
                            self.given.push((name.clone(), value.clone()));
                        }
                    }
                }
                if !self.make_urdf() {
                    self.replay.clear(String::new(), "");
                    self.step = Step::Idle;
                    return;
                }
                let meshes = self.files.meshes_of(&self.urdf);
                let meshes: BTreeSet<_> = meshes.unwrap_or_default().into_iter().collect();
                if !self.ask(ctx, |p| meshes.contains(std::path::Path::new(p))) {
                    self.replay.wait("Working out which links can touch…");
                    self.step = Step::SetUp { waited: false };
                }
            }
            Step::SetUp { waited: false } => {
                self.step = Step::SetUp { waited: true };
                ctx.request_repaint();
            }
            Step::SetUp { waited: true } => {
                self.step = Step::Idle;
                self.set_up();
                ctx.request_repaint();
            }
        }
    }

    fn set_up(&mut self) {
        let (base, tip) = self.links.clone().unzip();
        let config = SetupConfig {
            base,
            tip,
            group: self.group.clone(),
            ..Default::default()
        };
        let config = match &self.moveit {
            Some(moveit) => SetupConfig {
                xacro_arguments: self.given.clone(),
                ..moveit.config(&config)
            },
            None => config,
        };
        let checked = self.moveit.as_ref().and_then(|moveit| {
            let config = Config::read_in_files(moveit, &self.files).ok()?;
            Some((config, Check::default())).filter(|(config, _)| !config.files.files.is_empty())
        });
        self.config = checked;
        self.check_files();
        let begin = web_time::Instant::now();
        let setup = ArmSetup::from_files(&self.files, &self.urdf, &config);
        self.took = begin.elapsed();
        match setup {
            Ok(setup) => {
                self.setup = Some(setup);
                self.replay.view.reset();
                // It moves at once, so that there is something to see.
                self.random_goal();
                if std::mem::take(&mut self.box_next) {
                    self.put_box();
                    self.look();
                }
                self.plan();
            }
            Err(e) => {
                let text = self.files.text(&self.urdf).unwrap_or_default();
                let model = RobotModel::from_urdf_str(&text);
                self.error = Some(match (model, e) {
                    (Ok(model), _) if find_arms(&model).is_empty() => format!(
                        "There is no arm in {}: no row of at least three joints that is not a leg, a neck or a finger.",
                        self.robot
                    ),
                    (_, RoboticsError::InvalidParameter(why)) => why,
                    (_, e) => e.to_string(),
                });
            }
        }
    }

    /// The arm with what is around it.
    fn scene(&self) -> Option<PlanningScene> {
        let mut scene = self.setup.as_ref()?.scene.clone();
        if let Some(obstacle) = &self.obstacle {
            scene.add_object(obstacle.clone());
        }
        Some(scene)
    }

    fn ik(&self) -> IkConfig {
        let dof = self.setup.as_ref().map_or(6, |s| s.home.len());
        IkConfig {
            position_only: dof < 6,
            ..Default::default()
        }
    }

    /// Where the arm starts.
    fn begin(&self) -> Option<&[f64]> {
        let home = self.setup.as_ref().map(|s| &s.home);
        self.start.as_ref().or(home).map(|q| &q[..])
    }

    /// What the tool has to keep to.
    fn keep(&self) -> Vec<ToolConstraint> {
        let (Some(setup), Some(start), Some(tilt)) = (&self.setup, self.begin(), self.upright)
        else {
            return Vec::new();
        };
        let from = setup.scene.chain().forward_kinematics(start);
        vec![ToolConstraint::keep_upright(&from, tilt.to_radians())]
    }

    /// Turns the tool at the goal so that it is as upright as at the start.
    fn level(&mut self) {
        let (keep, ik) = (self.keep(), self.ik());
        let (Some(setup), Some(aim)) = (&self.setup, &self.aim) else {
            return;
        };
        let Some(ToolConstraint::Axis {
            axis, direction, ..
        }) = keep.first()
        else {
            return;
        };
        let scene = &setup.scene;
        let fits = |q: &[f64]| {
            let tool = scene.chain().forward_kinematics(q);
            let tilt = (tool.rotation * axis).angle(direction).to_degrees();
            self.upright.is_some_and(|most| tilt <= most) && scene.is_state_valid(q)
        };
        if fits(&aim.q) {
            return;
        }
        // Where it is, if that can be.
        let mut there = None;
        if !ik.position_only {
            let now = aim.pose.rotation * axis;
            let turn = UnitQuaternion::rotation_between(&now, direction)
                .unwrap_or_else(|| UnitQuaternion::new(Vector3::x() * std::f64::consts::PI));
            let pose = Isometry3::from_parts(aim.pose.translation, turn * aim.pose.rotation);
            there = solve_ik(scene.chain(), &pose, &aim.q, &ik).ok();
        }
        let planner = ConstrainedRrtConnect::new(scene, keep.clone(), Default::default());
        let near = || planner.ok()?.project(&aim.q);
        let q = there.map(|found| found.q).filter(|q| fits(q));
        match q.or_else(|| near().filter(|q| fits(q))) {
            Some(q) => {
                self.aim = Some(Aim {
                    by_joints: false,
                    ..Aim::at(scene, q)
                });
            }
            None => self.random_goal(),
        }
    }

    /// Whether a way is found without much ado.
    fn finds(&self, scene: &PlanningScene, from: &[f64], to: &[f64]) -> bool {
        let keep = self.keep();
        if keep.is_empty() {
            let config = RrtConnectConfig {
                max_iterations: 2_000,
                shortcut_iterations: 0,
                ..Default::default()
            };
            return RrtConnect::new(scene, config).is_ok_and(|p| p.plan(from, to).is_ok());
        }
        let config = ConstrainedRrtConnectConfig {
            max_iterations: 500,
            shortcut_iterations: 0,
            ..Default::default()
        };
        let planner = ConstrainedRrtConnect::new(scene, keep, config);
        // Asked for as the plan will be, by the place of the tool.
        let goal = scene.chain().forward_kinematics(to);
        let postures = ExplainConfig::default().postures;
        planner.is_ok_and(|p| p.plan_to_pose(from, &goal, &self.ik(), postures).is_ok())
    }

    /// A state in which nothing touches and that is not close to the start.
    fn random_goal(&mut self) {
        self.seed += 1;
        let (Some(start), Some(scene)) = (self.begin(), self.scene()) else {
            return;
        };
        let keep = self.keep();
        let upright = (!keep.is_empty())
            .then(|| ConstrainedRrtConnect::new(&scene, keep, Default::default()).ok())
            .flatten();
        let chain = scene.chain();
        let mut rng = StdRng::seed_from_u64(self.seed);
        let any = (0..2_000).map(|_| chain.random_state(&mut rng));
        let any = any.filter_map(|q| match &upright {
            Some(planner) => planner.project(&q),
            None => Some(q),
        });
        let free = any.filter(|q| scene.is_state_valid(q)).take(5);
        let at = |q: &[f64]| chain.forward_kinematics(q).translation.vector;
        let from = at(start);
        let far = |q: &Vec<f64>| (at(q) - from).norm();
        let mut free: Vec<_> = free.collect();
        free.sort_by(|a, b| far(b).total_cmp(&far(a)));
        // A tool that has to stay upright does not get everywhere.
        let gets_there = |q: &&Vec<f64>| upright.is_none() || self.finds(&scene, start, q);
        let first = free.iter().find(gets_there).or(free.first());
        let q = first.cloned().unwrap_or_else(|| start.to_vec());
        // As asked for by its place, as that is what can be dragged.
        self.aim = Some(Aim {
            by_joints: false,
            ..Aim::at(&scene, q)
        });
        self.look();
    }

    /// Takes the tool to a pose, if it can get there.
    fn aim_at(&mut self, pose: Isometry3<f64>, angles: [f64; 3]) {
        let ik = IkConfig {
            max_restarts: 2,
            ..self.ik()
        };
        let (Some(setup), Some(aim)) = (&self.setup, &mut self.aim) else {
            return;
        };
        let found = solve_ik(setup.scene.chain(), &pose, &aim.q, &ik);
        (aim.pose, aim.angles, aim.by_joints) = (pose, angles, false);
        aim.reached = found.is_ok();
        if let Ok(found) = found {
            aim.q = found.q;
        }
        self.look();
    }

    fn record(&self) -> Option<PlanRecord> {
        let (start, aim) = (self.begin()?, self.aim.as_ref()?);
        let goal = match aim.by_joints {
            true => Goal::Joints(&aim.q),
            false => Goal::Tool(&aim.pose),
        };
        let config = ExplainConfig {
            ik: self.ik(),
            constraints: self.keep(),
            ..Default::default()
        };
        Some(PlanRecord::new(&self.scene()?, start, goal, config))
    }

    /// Shows where the arm is to go.
    fn look(&mut self) {
        let Some(record) = self.record() else { return };
        let Some(aim) = &self.aim else { return };
        let text = match (aim.reached, aim.by_joints) {
            (false, _) => "out of reach, or turned so that it is",
            (true, true) => "goal, as set by its joints",
            (true, false) => "goal",
        };
        let fits = |case: &&mut Case| {
            let same = |r: &PlanRecord| {
                r.scene.objects() == record.scene.objects()
                    && r.start == record.start
                    && r.config.constraints == record.config.constraints
            };
            case.is_preview() && matches!(&case.record, Record::Plan(r) if same(r))
        };
        let (q, pose) = (aim.q.clone(), aim.pose);
        if let Some(case) = self.replay.case.as_mut().filter(fits) {
            case.show_goal(q, pose, text.to_owned());
            self.replay.show = Show::Goal(0);
            return;
        }
        let mut case = Case::preview(record, self.replay.case.as_ref());
        case.show_goal(q, pose, text.to_owned());
        self.replay.preview(case);
    }

    fn plan(&mut self) {
        let Some(record) = self.record() else { return };
        let name = self.setup.as_ref().map(|s| s.model.name.clone());
        self.replay.start(name.unwrap_or_default(), record);
    }

    /// A box where the tool would come along on the direct way to the goal, if
    /// there is another way.
    fn put_box(&mut self) {
        let (Some(setup), Some(start), Some(aim)) = (&self.setup, self.begin(), &self.aim) else {
            return;
        };
        let size = f64::from(self.replay.case.as_ref().map_or(1.0, view::reach));
        let mut first = None;
        for part in [0.12, 0.08, 0.05] {
            for share in [0.5, 0.35, 0.65] {
                let each = start.iter().zip(&aim.q);
                let q: Vec<f64> = each.map(|(a, b)| a + share * (b - a)).collect();
                let tool = setup.scene.chain().forward_kinematics(&q);
                let half_extents = Vector3::repeat(part * size);
                let shape = Shape::Box { half_extents };
                let middle = Isometry3::from(tool.translation.vector);
                let obstacle = WorldObject::new("box", shape, middle);
                let mut scene = setup.scene.clone();
                scene.add_object(obstacle.clone());
                first.get_or_insert(obstacle.clone());
                if !scene.is_state_valid(start) || !scene.is_state_valid(&aim.q) {
                    continue;
                }
                if self.finds(&scene, start, &aim.q) {
                    self.obstacle = Some(obstacle);
                    return;
                }
            }
        }
        self.obstacle = first;
    }

    /// A few more random goals, so that the page goes on.
    fn try_out(&mut self, ctx: &egui::Context) {
        let (Some(setup), true) = (&self.setup, self.trying) else {
            return;
        };
        let sum = self.trial.get_or_insert_with(Trial::default);
        // One by one, so that the goals do not depend on how fast the machine is.
        let begin = web_time::Instant::now();
        for _ in 0..2 {
            match setup.try_out(1, Duration::MAX, 100 + sum.plans as u64) {
                Ok(one) if one.plans > 0 => {
                    sum.poses += one.poses;
                    sum.reached += one.reached;
                    sum.plans += one.plans;
                    sum.planned += one.planned;
                    sum.longest_plan = sum.longest_plan.max(one.longest_plan);
                    self.trying = sum.plans < TRIES;
                }
                _ => self.trying = false,
            }
            if !self.trying || begin.elapsed() > Duration::from_millis(50) {
                break;
            }
        }
        ctx.request_repaint();
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.source(ctx, ui);
        self.arguments_ui(ui);
        if self.setup.is_some() {
            self.robot_ui(ui);
        }
        self.config_ui(ui);
        if self.setup.is_some() {
            self.goal_ui(ui);
            self.trial_ui(ui);
            self.save_ui(ui);
        }
        crate::ui_kit::how_it_works(
            ui,
            "urdf_how",
            "Which joints make up the arm, where its tool is, which links can touch each other and a posture to start from are worked out from the URDF alone: what the MoveIt Setup Assistant asks for. Links are brought to touch in 5000 random states, and by a search for those that never do in them; pairs that cannot are not checked in plans. Shapes are the ones for collisions, each as its convex hull when it plans. The same Rust code runs in this page, on one core and with nothing sent anywhere; the command rr-arm does the same on your computer. The YAML files of a *_moveit_config are compared with the robot, with each other and with the names that MoveIt and ros2_control read, of the version of ROS 2 that you choose. A xacro file is made into a URDF here as well, without ROS or Python.",
        );
    }

    fn source(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        section(ui, "YOUR ROBOT");
        #[cfg(target_arch = "wasm32")]
        ui.horizontal_wrapped(|ui| {
            let folder = ui.button("Open its folder");
            self.replay.place("folder", &folder);
            if folder.clicked() {
                files::choose(ctx, true);
            }
            let some = ui.button("Open files or a .zip");
            self.replay.place("files", &some);
            if some.clicked() {
                files::choose(ctx, false);
            }
        });
        let _ = ctx;
        hint(
            ui,
            "Or drop them anywhere here: a .urdf or .xacro with the folder that it is in, or a .zip of it. With a *_moveit_config next to it, its groups, poses and limits are used and its YAML files checked. They stay on your computer.",
        );
        ui.horizontal_wrapped(|ui| {
            hint(ui, "Or try");
            for sample in Sample::ALL {
                let chip = ui.selectable_label(self.sample == Some(sample), sample.label());
                self.replay.place(sample.slug(), &chip);
                if chip.clicked() {
                    self.choose(sample);
                }
            }
        });
        if let Some(error) = &self.error {
            ui.colored_label(view::WRONG, error);
        }
        if self.robots.len() > 1 {
            let mut chosen = None;
            let name = |path: &str| path.rsplit('/').next().unwrap_or(path).to_owned();
            if self.robots.len() <= CHIPS {
                ui.horizontal_wrapped(|ui| {
                    for (k, robot) in self.robots.iter().enumerate() {
                        let chip = ui.selectable_label(*robot == self.robot, name(robot));
                        self.replay.place(format!("robot{k}"), &chip);
                        if chip.clicked() {
                            chosen = Some(robot.clone());
                        }
                    }
                });
            } else {
                egui::ComboBox::from_id_salt("urdf_robot")
                    .selected_text(name(&self.robot))
                    .width(ui.available_width() - 16.0)
                    .show_ui(ui, |ui| {
                        for robot in &self.robots {
                            if ui.selectable_label(*robot == self.robot, robot).clicked() {
                                chosen = Some(robot.clone());
                            }
                        }
                    });
                hint(ui, &format!("{} robots are in it.", self.robots.len()));
            }
            if let Some(robot) = chosen {
                self.drop_setup();
                self.choose_robot(robot);
                self.step = Step::Reading;
            }
        }
    }

    /// What the xacro file can be asked for.
    fn arguments_ui(&mut self, ui: &mut egui::Ui) {
        if self.arguments.is_empty() {
            return;
        }
        section(ui, "WHAT ITS XACRO FILE CAN BE GIVEN");
        for name in &self.guessed {
            let argument = self.arguments.iter().find(|a| a.name == *name);
            if let Some(argument) = argument.filter(|a| !a.choices.is_empty()) {
                hint(
                    ui,
                    &format!(
                        "The file does not say which {name}: here is {}, choose yours.",
                        argument.value
                    ),
                );
            }
        }
        let mut changed = None;
        let (some, more): (Vec<_>, Vec<_>) = self
            .arguments
            .iter_mut()
            // One that has to be set is no use further down.
            .partition(|a| a.choices.len() > 1 || a.default.is_none());
        for argument in some {
            changed = argument_ui(ui, &mut self.replay, argument).or(changed);
        }
        if !more.is_empty() {
            let title = format!("More of it ({})", more.len());
            egui::CollapsingHeader::new(title)
                .id_salt("urdf_arguments")
                .show(ui, |ui| {
                    for argument in more {
                        changed = argument_ui(ui, &mut self.replay, argument).or(changed.take());
                    }
                });
        }
        if let Some((name, value)) = changed {
            self.guessed.retain(|n| *n != name);
            self.given.retain(|(n, _)| *n != name);
            self.given.push((name, value));
            self.drop_setup();
            self.step = Step::Reading;
        }
    }

    fn robot_ui(&mut self, ui: &mut egui::Ui) {
        let Some(setup) = &self.setup else { return };
        section(ui, "WHAT WAS FOUND");
        let arm = &setup.arm;
        ui.label(format!(
            "An arm of {} joints from {} to {}",
            setup.home.len(),
            arm.base,
            arm.tip
        ));
        let mut chosen = None;
        let mut group = None;
        if let Some(moveit) = setup.moveit.as_ref().filter(|_| self.moveit.is_some()) {
            let srdf = self.moveit.as_ref().map(|m| m.srdf.display().to_string());
            let limits = self.moveit.as_ref().and_then(|m| m.joint_limits.as_ref());
            let name = srdf.unwrap_or_default();
            let name = name.rsplit('/').next().unwrap_or_default();
            hint(
                ui,
                &format!(
                    "With the settings made for MoveIt: {name}{}",
                    if limits.is_some() {
                        " and joint_limits.yaml"
                    } else {
                        ""
                    }
                ),
            );
            if moveit.arms.len() > 1 {
                ui.horizontal_wrapped(|ui| {
                    hint(ui, "Groups:");
                    for (name, _) in &moveit.arms {
                        let is_it = moveit.group.as_ref() == Some(name);
                        let chip = ui.selectable_label(is_it, name);
                        self.replay.place(format!("group_{name}"), &chip);
                        if chip.clicked() {
                            group = Some(name.clone());
                        }
                    }
                });
            }
        }
        let grouped = setup.moveit.as_ref().is_some_and(|m| !m.arms.is_empty());
        if setup.arms.len() > 1 && !grouped {
            ui.horizontal_wrapped(|ui| {
                hint(ui, "Arms:");
                for (k, other) in setup.arms.iter().enumerate() {
                    let is_it = (&other.base, &other.tip) == (&arm.base, &arm.tip);
                    let chip = ui.selectable_label(is_it, &other.tip);
                    self.replay.place(format!("arm{k}"), &chip);
                    if chip.clicked() {
                        chosen = Some((other.base.clone(), other.tip.clone()));
                    }
                }
            });
        }
        let (notes, bad): (Vec<_>, Vec<_>) =
            (setup.findings.iter()).partition(|f| f.severity() == Severity::Note);
        for finding in &bad {
            let color = match finding.severity() {
                Severity::Error => view::WRONG,
                _ => WARNING,
            };
            ui.colored_label(color, finding.to_string());
        }
        if self.lacks_meshes() {
            hint(
                ui,
                "Drop the folder with the meshes that are missing: it is added.",
            );
        }
        if bad.is_empty() {
            hint(ui, "Nothing looks wrong.");
        }
        if !notes.is_empty() {
            egui::CollapsingHeader::new(format!("Good to know ({})", notes.len()))
                .id_salt("urdf_notes")
                .show(ui, |ui| {
                    for note in notes {
                        hint(ui, &note.to_string());
                    }
                });
        }
        if group.is_some() {
            self.drop_setup();
            self.group = group;
            self.step = Step::SetUp { waited: false };
        }
        if let Some(links) = chosen {
            self.drop_setup();
            self.links = Some(links);
            self.step = Step::SetUp { waited: false };
        }
    }

    fn goal_ui(&mut self, ui: &mut egui::Ui) {
        section(ui, "WHERE TO");
        let mut wants_plan = false;
        ui.horizontal_wrapped(|ui| {
            let plan = ui.button("▶ Plan and move");
            self.replay.place("plan", &plan);
            wants_plan = plan.clicked();
            let random = ui.button("Random goal");
            self.replay.place("random", &random);
            if random.clicked() {
                self.random_goal();
                wants_plan = true;
            }
        });
        let known = self.setup.as_ref().and_then(|s| s.moveit.as_ref());
        let poses = known.map_or(Vec::new(), |m| m.states.clone());
        if !poses.is_empty() {
            ui.horizontal_wrapped(|ui| {
                hint(ui, "To the pose:");
                for (name, q) in poses {
                    let button = ui.button(&name);
                    self.replay.place(format!("pose_{name}"), &button);
                    if button.clicked() {
                        self.aim = self.setup.as_ref().map(|s| Aim::at(&s.scene, q));
                        self.look();
                        wants_plan = true;
                    }
                }
            });
        }
        wants_plan |= self.start_ui(ui);
        wants_plan |= self.upright_ui(ui);
        let mut boxed = self.obstacle.is_some();
        let toggle = ui.checkbox(&mut boxed, "A box in the way");
        self.replay.place("box", &toggle);
        if toggle.changed() {
            match boxed {
                true => self.put_box(),
                false => self.obstacle = None,
            }
            self.look();
            wants_plan = true;
        }
        if wants_plan {
            self.plan();
        }
        if self.replay.has_reasons() && !self.replay.is_busy() {
            self.replay.why(ui);
        }

        hint(ui, "Drag the tool, or set its place [m] and angles [°]:");
        let (Some(setup), Some(aim)) = (&self.setup, &self.aim) else {
            return;
        };
        let reach = 1.1 * f64::from(self.replay.case.as_ref().map_or(1.0, view::reach));
        let mut at = aim.pose.translation.vector;
        let mut turned = aim.angles;
        ui.spacing_mut().slider_width = (ui.available_width() - 110.0).clamp(80.0, 260.0);
        let mut changed = false;
        for (name, value) in ["x", "y", "z"].into_iter().zip(at.iter_mut()) {
            let slider = egui::Slider::new(value, -reach..=reach)
                .clamping(egui::SliderClamping::Never)
                .fixed_decimals(3)
                .text(name);
            let slider = ui.add(slider);
            self.replay.place(format!("at_{name}"), &slider);
            changed |= slider.changed();
        }
        for (name, value) in ["roll", "pitch", "yaw"].into_iter().zip(&mut turned) {
            // Otherwise it would be rounded, which is a change.
            let slider = egui::Slider::new(value, -180.0..=180.0)
                .clamping(egui::SliderClamping::Edits)
                .fixed_decimals(0)
                .text(name);
            changed |= ui.add(slider).changed();
        }
        // The joints as they are shown, also while it moves.
        section(ui, "JOINTS");
        let still = self.replay.still();
        let mut q = still.map_or_else(|| aim.q.clone(), |still| still.q);
        let mut turned_by_hand = false;
        for (k, (joint, v)) in setup.scene.chain().joints().iter().zip(&mut q).enumerate() {
            let (lower, upper) = match joint.continuous {
                true => (-std::f64::consts::PI, std::f64::consts::PI),
                false => (joint.lower, joint.upper),
            };
            let unit = if joint.prismatic { "m" } else { "rad" };
            ui.label(egui::RichText::new(&joint.name).small());
            let slider = egui::Slider::new(v, lower..=upper)
                .clamping(egui::SliderClamping::Edits)
                .fixed_decimals(2)
                .suffix(format!(" {unit}"));
            let slider = ui.add(slider);
            self.replay.place(format!("joint{k}"), &slider);
            turned_by_hand |= slider.changed();
        }
        if turned_by_hand {
            self.aim = Some(Aim::at(&setup.scene, q));
            self.look();
        } else if changed {
            let [roll, pitch, yaw] = turned.map(f64::to_radians);
            let rotation = UnitQuaternion::from_euler_angles(roll, pitch, yaw);
            self.aim_at(
                Isometry3::from_parts(Translation3::from(at), rotation),
                turned,
            );
        }
    }

    /// Whether it starts somewhere else now.
    fn start_ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut start = None;
        ui.horizontal_wrapped(|ui| {
            let there = ui
                .add_enabled(self.can_start(), egui::Button::new("Start from there"))
                .on_hover_text("Makes the goal the start, and looks for another goal");
            self.replay.place("start_there", &there);
            if there.clicked() {
                start = Some(self.aim.as_ref().map(|a| a.q.clone()));
            }
            if self.start.is_some() {
                let home = ui.button("Start at home");
                self.replay.place("start_home", &home);
                if home.clicked() {
                    start = Some(None);
                }
            }
        });
        let Some(start) = start else { return false };
        self.start = start;
        self.random_goal();
        true
    }

    /// Whether the arm can be where it is to go.
    fn can_start(&self) -> bool {
        let there = self.aim.as_ref().filter(|a| a.reached);
        there.is_some_and(|a| self.scene().is_some_and(|s| s.is_state_valid(&a.q)))
    }

    /// Whether the tool has to keep to something else now.
    fn upright_ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut on = self.upright.is_some();
        let toggle = ui
            .checkbox(&mut on, "Keep the tool upright")
            .on_hover_text("As it is at the start, as with a cup in the hand. The robot is taken to stand on level ground.");
        self.replay.place("upright", &toggle);
        if toggle.changed() {
            self.upright = on.then_some(TILT[0]);
            self.level();
            self.look();
            return true;
        }
        let Some(mut tilt) = self.upright else {
            return false;
        };
        ui.spacing_mut().slider_width = (ui.available_width() - 130.0).clamp(80.0, 260.0);
        let slider = egui::Slider::new(&mut tilt, 1.0..=TILT[1])
            .fixed_decimals(0)
            .suffix("°")
            .text("tilt");
        let slider = ui.add(slider);
        self.replay.place("tilt", &slider);
        hint(
            ui,
            "What points up at the start stays up, but for this much.",
        );
        if slider.changed() {
            self.upright = Some(tilt);
            self.look();
        }
        // Not at every step of the way.
        slider.drag_stopped() || (slider.changed() && !slider.dragged())
    }

    fn trial_ui(&mut self, ui: &mut egui::Ui) {
        section(ui, "HOW WELL IT PLANS");
        let button = ui.add_enabled(
            !self.trying,
            egui::Button::new(format!("Try {TRIES} random goals")),
        );
        self.replay.place("trial", &button);
        if button.clicked() {
            (self.trial, self.trying) = (None, true);
        }
        if let Some(trial) = &self.trial {
            ui.label(format!(
                "{}/{} motions planned, the longest in {:.0} ms",
                trial.planned,
                trial.plans,
                trial.longest_plan.as_secs_f64() * 1e3
            ));
        }
    }

    /// What the chosen version of MoveIt makes of the YAML files.
    fn check_files(&mut self) {
        let (now, before) = self.distros;
        if let Some((config, check)) = &mut self.config {
            config.distro = now;
            *check = match before {
                Some(before) => config.upgrade(before),
                None => config.check(),
            };
        }
    }

    /// Which version of ROS 2 the files are for, and which it was before.
    fn versions(&mut self, ui: &mut egui::Ui) {
        let was = self.distros;
        let (now, before) = was;
        ui.horizontal_wrapped(|ui| {
            for distro in Distro::ALL {
                let chip = ui.selectable_label(now == distro, distro.to_string());
                if chip.clicked() && now != distro {
                    self.distros = (distro, None);
                }
                self.replay.place(format!("for-{}", distro.name()), &chip);
            }
        });
        if now > Distro::ALL[0] {
            hint(ui, "Only what is different from:");
            ui.horizontal_wrapped(|ui| {
                for distro in Distro::ALL.into_iter().filter(|d| *d < now) {
                    let on = before == Some(distro);
                    let chip = ui.selectable_label(on, distro.to_string());
                    if chip.clicked() {
                        self.distros.1 = (!on).then_some(distro);
                    }
                    self.replay.place(format!("from-{}", distro.name()), &chip);
                }
            });
        }
        if self.distros != was {
            self.saved = None;
            self.check_files();
        }
    }

    /// What is wrong with the YAML files for MoveIt.
    fn config_ui(&mut self, ui: &mut egui::Ui) {
        if self.config.is_none() {
            return;
        }
        section(ui, "YOUR MOVEIT FILES");
        self.versions(ui);
        let Some((config, check)) = &self.config else {
            return;
        };
        let name = |part| {
            let file = config.files.get(part);
            let name = file.and_then(|file| file.path.file_name());
            name.unwrap_or_default().to_string_lossy().into_owned()
        };
        let names: Vec<_> = config.files.files.iter().map(|f| name(f.part)).collect();
        hint(ui, &format!("Looked at {}.", names.join(", ")));
        let mut shown = check.findings.clone();
        shown.sort_by_key(|f| std::cmp::Reverse(f.severity));
        for (k, finding) in shown.iter().enumerate() {
            let color = match finding.severity {
                Severity::Error => view::WRONG,
                Severity::Warning => WARNING,
                Severity::Note => ui.visuals().weak_text_color(),
            };
            let text = format!("{}:{} {finding}", name(finding.part), finding.line);
            let line = ui.colored_label(color, text);
            self.replay.place(format!("config-{k}"), &line);
        }
        if !check.advice.is_empty() {
            let title = format!("Trouble once it moves: {}", check.advice.len());
            let title = egui::RichText::new(title).color(WARNING);
            let shown = egui::CollapsingHeader::new(title).id_salt("advice");
            let shown = shown.show(ui, |ui| {
                for one in &check.advice {
                    hint(ui, &format!("{}:{} {one}", name(one.part), one.line));
                }
            });
            self.replay.place("advice", &shown.header_response);
        }
        // What to save: put right without a doubt, or set otherwise as well.
        let mut save = None;
        if check.findings.is_empty() {
            hint(
                ui,
                match self.distros.1 {
                    Some(_) => "Nothing in them has to change.",
                    None => "MoveIt can do with them as they are.",
                },
            );
        } else if check.findings.iter().any(|f| f.fix.is_some()) {
            let fix = ui.button("Save the files put right").on_hover_text(
                "Only what leaves no doubt is changed. All else stays as it is, comments too",
            );
            self.replay.place("fix_config", &fix);
            if fix.clicked() {
                save = Some(match self.distros.1 {
                    Some(before) => config.correct_from(before),
                    None => config.correct(),
                });
            }
        }
        if check.advice.iter().any(|a| !a.changes.is_empty()) {
            let tune = ui
                .button("Save with better settings")
                .on_hover_text("With all that is put right. Comments stay");
            self.replay.place("tune_config", &tune);
            hint(ui, "The arm moves in another way then, so try it out.");
            if tune.clicked() {
                save = Some(config.take_advice());
            }
        }
        if let Some(now) = save {
            let mut said = Vec::new();
            for file in config.changed(&now) {
                let name = file.path.file_name().unwrap_or_default().to_string_lossy();
                let saved = files::save(&name, file.text.as_bytes());
                said.push(format!("{saved}, to replace {}", file.in_package.display()));
            }
            let changes: Vec<_> = now.changes.iter().map(|c| c.to_string()).collect();
            said.push(changes.join(", "));
            let left = now.check.findings.len();
            if left > 0 {
                said.push(format!("{left} left for you"));
            }
            self.saved = Some(said.join(". "));
        }
        let offered = check.findings.iter().any(|f| f.fix.is_some())
            || check.advice.iter().any(|a| !a.changes.is_empty());
        if let Some(saved) = self.saved.as_ref().filter(|_| offered) {
            hint(ui, saved);
        }
    }

    fn save_ui(&mut self, ui: &mut egui::Ui) {
        section(ui, "TAKE IT WITH YOU");
        let Some(setup) = &self.setup else { return };
        ui.horizontal_wrapped(|ui| {
            let srdf = ui.button("Save the SRDF");
            self.replay.place("srdf", &srdf);
            if srdf.clicked() {
                self.saved = Some(files::save("robot.srdf", setup.to_srdf().as_bytes()));
            }
            if let (Some(moveit), Some(_)) = (&self.moveit, &setup.moveit) {
                let fixed = ui.button("Correct the SRDF for MoveIt").on_hover_text(
                    "Looks for links that it calls Never and that do touch, and saves its files without those lines",
                );
                self.replay.place("fix_srdf", &fixed);
                if fixed.clicked() {
                    self.saved = Some(corrected(setup, moveit, &self.files));
                }
            }
            let plan = ui.button("Save this plan");
            self.replay.place("save_plan", &plan);
            if plan.clicked() {
                let case = self.replay.case.as_ref();
                let record = case.map(Case::explained);
                if let Some(Record::Plan(record)) = record {
                    let mut bytes = Vec::new();
                    self.saved = Some(match record.write(&mut bytes) {
                        Ok(()) => files::save("plan.rrarm", &bytes),
                        Err(e) => e.to_string(),
                    });
                }
            }
            if self.urdf != self.robot {
                let urdf = ui.button("Save the URDF");
                self.replay.place("urdf", &urdf);
                if urdf.clicked() {
                    let text = self.files.text(&self.urdf).unwrap_or_default();
                    self.saved = Some(files::save("robot.urdf", text.as_bytes()));
                }
            }
        });
        if let Some(saved) = &self.saved {
            hint(ui, saved);
        }
        hint(
            ui,
            "The SRDF is for MoveIt, the plan for Plan Replay and PlanRecord. With Rust: `rr-arm robot.urdf --save my_arm` writes a program to start from.",
        );
    }

    pub fn scene_ui(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.advance(ctx);
        self.try_out(ctx);
        self.publish();
        self.replay.scene(ctx, ui);
        // A suggestion that was followed can have another goal.
        let case = self.replay.case.as_ref().filter(|c| !c.is_preview());
        if let (Some(case), true) = (case, self.setup.is_some()) {
            if self.seen != Some(case.id) {
                if self.seen.is_none() {
                    self.replay.view.reset();
                }
                self.seen = Some(case.id);
                if let (Record::Plan(record), Some(aim)) = (&case.record, &mut self.aim) {
                    if let RecordedGoal::Tool(pose) = record.goal {
                        (aim.pose, aim.angles) = (pose, angles(&pose));
                    }
                    aim.q = case.goals[0].q.clone();
                    let tilt = record.config.constraints.first().map(|c| match c {
                        ToolConstraint::Axis { tolerance, .. } => tolerance.to_degrees(),
                        _ => f64::INFINITY,
                    });
                    self.upright = tilt.filter(|&tilt| tilt < 180.0);
                    let home = self.setup.as_ref().map(|s| &s.home);
                    self.start = Some(record.start.clone()).filter(|q| home != Some(q));
                }
            }
        }
        if let Some(by) = self.replay.view.moved.take() {
            if let Some(aim) = &self.aim {
                let pose = Translation3::from(by) * aim.pose;
                self.aim_at(pose, aim.angles);
                ctx.request_repaint();
            }
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn publish(&self) {
        let _ = self.took;
    }

    /// The state, for tests in the browser. What the plan is like is said by
    /// [`PlanReplayDemo`].
    #[cfg(target_arch = "wasm32")]
    fn publish(&self) {
        let Some(canvas) = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.get_element_by_id("rust_robotics_playground"))
        else {
            return;
        };
        let set = |name: &str, value: String| {
            let _ = canvas.set_attribute(&format!("data-urdf-{name}"), &value);
        };
        let ready = self.setup.is_some() && self.step == Step::Idle;
        set("ready", u8::from(ready).to_string());
        set("error", self.error.clone().unwrap_or_default());
        set("robot", self.robot.clone());
        let given = self.arguments.iter();
        let given: Vec<_> = given.map(|a| format!("{}:={}", a.name, a.value)).collect();
        set("arguments", given.join(" "));
        let moveit = self.moveit.as_ref();
        let srdf = moveit.map(|m| m.srdf.display().to_string());
        set("srdf", srdf.unwrap_or_default());
        let config = self.config.iter().flat_map(|(_, check)| &check.findings);
        let config = config.map(|f| format!("{}:{} {f}", f.part.name(), f.line));
        set("config", config.collect::<Vec<_>>().join("\n"));
        let advice = self.config.iter().flat_map(|(_, check)| &check.advice);
        let advice = advice.map(|a| format!("{}:{} {a}", a.part.name(), a.line));
        set("advice", advice.collect::<Vec<_>>().join("\n"));
        let known = self.setup.as_ref().and_then(|s| s.moveit.as_ref());
        let group = known.and_then(|m| m.group.clone());
        set("group", group.unwrap_or_default());
        let poses = known.iter().flat_map(|m| &m.states);
        let poses: Vec<_> = poses.map(|(name, _)| &name[..]).collect();
        set("poses", poses.join(" "));
        set("robots", self.robots.len().to_string());
        set("took", self.took.as_millis().to_string());
        let upright = self.upright.map(|tilt| format!("{tilt:.0}"));
        set("upright", upright.unwrap_or_default());
        set(
            "start",
            if self.start.is_some() {
                "there"
            } else {
                "home"
            }
            .into(),
        );
        let trial = self.trial.as_ref();
        let trial = trial.map(|t| format!("{}/{}", t.planned, t.plans));
        set("trial", trial.unwrap_or_default());
        let at = self.aim.as_ref().map(|a| a.pose.translation.vector);
        let at = at.map(|p| format!("{:.3},{:.3},{:.3}", p.x, p.y, p.z));
        set("goal", at.unwrap_or_default());
        // Where on the page it can be dragged.
        let tool = self.replay.view.shown;
        let tool = tool.map(|p| format!("[{},{}]", p.x, p.y));
        set("tool", tool.unwrap_or_default());
        let Some(setup) = &self.setup else { return };
        let (base, tip) = (&setup.arm.base, &setup.arm.tip);
        set(
            "arm",
            format!("{base} -> {tip}, {} joints", setup.home.len()),
        );
        let bad = setup.findings.iter();
        let bad = bad.filter(|f| f.severity() > Severity::Note);
        let bad: Vec<String> = bad.map(Finding::to_string).collect();
        set("findings", bad.join("\n"));
    }
}

/// Saves the files of the SRDF without the lines that are wrong, and says so.
fn corrected(setup: &ArmSetup, moveit: &MoveItFiles, all: &Files) -> String {
    let mut overlooked = setup.overlooked(&SetupConfig::default());
    overlooked.retain(|pair| !pair.mostly());
    if overlooked.is_empty() {
        return "Nothing to correct: no links that it calls Never were found to touch".into();
    }
    let fixed = match moveit.without_in_files(&overlooked, all) {
        Ok(fixed) => fixed,
        Err(e) => return e.to_string(),
    };
    let mut said = Vec::new();
    for file in &fixed.files {
        let name = file.path.file_name().unwrap_or_default().to_string_lossy();
        let saved = files::save(&name, file.text.as_bytes());
        said.push(match fixed.expanded {
            true => format!("{saved}, to use instead of the xacro file"),
            false => format!("{saved}, to replace {}", file.path.display()),
        });
    }
    let pairs = overlooked
        .iter()
        .map(|o| format!("{} and {}", o.first, o.second));
    let pairs: Vec<_> = pairs.collect();
    said.push(format!("MoveIt then checks {}", pairs.join(", ")));
    said.join(". ")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One frame after the other until all is done.
    fn screen(demo: &mut YourArmDemo, size: [f32; 2]) {
        let ctx = egui::Context::default();
        crate::ui_kit::install_fonts(&ctx);
        for _ in 0..200 {
            let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, size.into());
            let input = egui::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            };
            let _ = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    demo.scene_ui(ctx, ui);
                    demo.controls(ctx, ui);
                });
            });
            let waits = demo.setup.is_none() && demo.error.is_none();
            if demo.step == Step::Idle && !waits && !demo.replay.is_busy() && !demo.trying {
                return;
            }
        }
        panic!("still at it");
    }

    fn bytes(text: &str) -> Handle {
        Handle::Bytes(text.as_bytes().into())
    }

    fn path(demo: &YourArmDemo) -> bool {
        demo.replay.case.as_ref().unwrap().path.is_some()
    }

    const SIZE: [f32; 2] = [900.0, 700.0];

    #[test]
    fn moves_at_once_and_wherever_it_is_sent() {
        let mut demo = YourArmDemo::default();
        screen(&mut demo, SIZE);
        assert_eq!(demo.error, None);
        assert!(path(&demo) && demo.replay.playing);

        // The tool a little aside: still there, now with nothing planned.
        let aim = demo.aim.as_ref().unwrap();
        let (pose, before) = (Translation3::new(0.0, 0.05, 0.0) * aim.pose, aim.angles);
        demo.aim_at(pose, before);
        screen(&mut demo, [320.0, 740.0]);
        let case = demo.replay.case.as_ref().unwrap();
        assert!(case.is_preview() && demo.aim.as_ref().unwrap().reached);
        let tool = demo.setup.as_ref().unwrap().scene.chain();
        let tool = tool.forward_kinematics(&case.goals[0].q);
        assert!((tool.translation.vector - pose.translation.vector).norm() < 1e-4);
        demo.plan();
        screen(&mut demo, SIZE);
        assert!(path(&demo));

        // Much too far: it says so, and what would help.
        demo.aim_at(Translation3::new(9.0, 0.0, 0.0) * pose, before);
        assert!(!demo.aim.as_ref().unwrap().reached);
        demo.plan();
        screen(&mut demo, SIZE);
        assert!(!path(&demo) && demo.replay.has_reasons());

        demo.random_goal();
        demo.trying = true;
        screen(&mut demo, SIZE);
        let trial = demo.trial.as_ref().unwrap();
        let (plans, planned) = (trial.plans, trial.planned);
        assert!(
            plans == TRIES && planned >= TRIES - 1,
            "{planned} of {plans}"
        );
    }

    #[test]
    fn gets_past_the_box() {
        let mut demo = YourArmDemo::default();
        screen(&mut demo, SIZE);
        let (mut found, mut blocked) = (0, 0);
        for _ in 0..10 {
            demo.obstacle = None;
            demo.random_goal();
            demo.put_box();
            let scene = demo.scene().unwrap();
            assert_eq!(scene.objects().len(), 1);
            let (home, aim) = (&demo.setup.as_ref().unwrap().home, &demo.aim);
            let direct = scene.is_motion_valid(home, &aim.as_ref().unwrap().q);
            blocked += usize::from(!direct);
            demo.plan();
            screen(&mut demo, SIZE);
            found += usize::from(path(&demo));
        }
        assert!(found >= 9 && blocked >= 8, "{found}, {blocked} blocked");
    }

    fn tilts(demo: &YourArmDemo) -> bool {
        let case = demo.replay.case.as_ref().unwrap();
        let Record::Plan(record) = &case.record else {
            return true;
        };
        assert_eq!(record.config.constraints.len(), 1);
        let path = case.path.as_ref().unwrap();
        let mut each = (0..=100).map(|k| path.at(path.end() * f64::from(k) / 100.0));
        // Between two states it may be off by 2 % more.
        let most = 1.03 * 5f64.to_radians();
        each.any(|(_, q)| record.broken_at(&q).iter().any(|b| b.off > most))
    }

    #[test]
    fn keeps_the_tool_upright() {
        let mut demo = YourArmDemo::default();
        screen(&mut demo, SIZE);
        demo.upright = Some(5.0);
        demo.level();
        demo.look();
        demo.plan();
        screen(&mut demo, SIZE);
        assert!(path(&demo) && !tilts(&demo));
        let mut past = 0;
        for k in 0..10 {
            if k % 3 == 1 && demo.can_start() {
                demo.start = demo.aim.as_ref().map(|a| a.q.clone());
            }
            demo.obstacle = None;
            demo.random_goal();
            let boxed = k % 2 == 1;
            if boxed {
                demo.put_box();
            }
            demo.plan();
            screen(&mut demo, SIZE);
            let found = path(&demo);
            assert!(!found || !tilts(&demo), "{k}");
            assert!(found || boxed && demo.replay.has_reasons(), "{k}");
            past += usize::from(boxed && found);
        }
        assert!(past >= 3, "{past}");
        assert!(demo.share_query().ends_with("&urdf_upright=5"));

        // Tilted on purpose: it says so, and what helps is taken over.
        let aim = demo.aim.as_ref().unwrap();
        let turn = UnitQuaternion::new(Vector3::x() * 0.5);
        let pose = aim.pose * turn;
        demo.obstacle = None;
        demo.aim_at(pose, angles(&pose));
        demo.plan();
        screen(&mut demo, SIZE);
        assert!(!path(&demo) && demo.replay.has_reasons());
    }

    /// One arm of six joints, the third link of which is a mesh.
    fn with_mesh() -> String {
        let link = r#"<cylinder radius="0.05" length="0.4"/>"#;
        let mesh = r#"<mesh filename="package://my_arm/meshes/arm.obj"/>"#;
        ARM6_URDF.replace(link, mesh)
    }

    const MESH: &str =
        "v 0 0 0\nv 0.05 0 0\nv 0 0.05 0\nv 0 0 0.3\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";

    #[test]
    fn puts_together_what_is_dropped_one_after_the_other() {
        let mut demo = YourArmDemo::default();
        screen(&mut demo, SIZE);
        demo.open(vec![("robot.urdf".into(), bytes(&with_mesh()))]);
        screen(&mut demo, SIZE);
        assert!(demo.lacks_meshes() && demo.error.is_none());
        // Of no use.
        demo.open(vec![("other/a.obj".into(), bytes(MESH))]);
        screen(&mut demo, SIZE);
        assert!(demo.lacks_meshes() && demo.error.is_some());
        // The folder with the meshes, in which there is no URDF.
        demo.open(vec![("my_arm/meshes/arm.obj".into(), bytes(MESH))]);
        screen(&mut demo, SIZE);
        assert!(!demo.lacks_meshes(), "{:?}", demo.error);
        assert!(demo.robot == "robot.urdf" && path(&demo));
        assert_eq!(demo.share_query(), "tab=urdf&urdf_sample=arm&urdf_box=0");

        demo.open(vec![]);
        assert!(demo.error.is_some());
        demo.apply_share_query("tab=urdf&urdf_sample=mistakes&urdf_box=1");
        screen(&mut demo, SIZE);
        assert!(demo.lacks_meshes() && demo.robot == "mistakes.urdf");
        assert!(demo
            .share_query()
            .ends_with("urdf_sample=mistakes&urdf_box=1"));
    }

    /// Some xacro files of which one is a robot, in two sizes.
    fn with_sizes() -> Folder {
        let head = r#"<robot name="$(arg name)" xmlns:xacro="http://www.ros.org/wiki/xacro">"#;
        let body = with_mesh().replace("\"2.1\"", "\"${sizes['turn']}\"");
        let (_, body) = body[body.find("<robot").unwrap()..]
            .split_once('>')
            .unwrap();
        let arm = format!(
            r#"{head}<xacro:arg name="name" default="mine"/>
            <xacro:arg name="kind" default="choose"/><xacro:arg name="hand" default="false"/>
            <xacro:include filename="$(find parts)/hand.xacro"/>
            <xacro:property name="sizes" value="${{xacro.load_yaml('../config/$(arg kind)/sizes.yaml')}}"/>
            <xacro:if value="$(arg hand)"><xacro:hand/></xacro:if>{body}"#
        );
        let file = |path: &str, text: &str| (path.to_owned(), bytes(text));
        vec![
            file("my_arm/urdf/arm.urdf.xacro", &arm),
            file(
                "my_arm/urdf/a_part.xacro",
                &head.replace("$(arg name)", "p").replace('>', "/>"),
            ),
            file("my_arm/config/long/sizes.yaml", "turn: 2.1"),
            file("my_arm/config/short/sizes.yaml", "turn: !degrees 90"),
            file(
                "my_arm/package.xml",
                "<package><name>my_arm</name></package>",
            ),
            file("my_arm/meshes/arm.obj", MESH),
        ]
    }

    #[test]
    fn makes_a_robot_from_xacro() {
        let mut demo = YourArmDemo::default();
        demo.open(with_sizes());
        screen(&mut demo, SIZE);
        // It says what it lacks, and takes it as well.
        let error = demo.error.clone().unwrap();
        assert!(
            error.contains("Drop the folder of the package parts"),
            "{error}"
        );
        assert_eq!(demo.robots, ["my_arm/urdf/arm.urdf.xacro"]);
        let hand = r#"<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><xacro:macro name="hand"><link name="hand"/><joint name="wrist" type="fixed"><parent link="tool0"/><child link="hand"/></joint></xacro:macro></robot>"#;
        demo.open(vec![("parts/hand.xacro".into(), bytes(hand))]);
        screen(&mut demo, SIZE);
        assert_eq!(demo.error, None);
        assert!(path(&demo) && !demo.lacks_meshes());
        // There is nothing called "choose".
        assert_eq!(
            (&demo.guessed[..], demo.arguments.len()),
            (&["kind".into()][..], 3)
        );
        let turn = |demo: &YourArmDemo| {
            let setup = demo.setup.as_ref().unwrap();
            let uppers = setup.scene.chain().joints().iter().map(|j| j.upper);
            uppers.fold(f64::INFINITY, f64::min)
        };
        assert_eq!(turn(&demo), 2.1);
        demo.given = vec![
            ("kind".into(), "short".into()),
            ("hand".into(), "true".into()),
        ];
        demo.drop_setup();
        demo.step = Step::Reading;
        screen(&mut demo, [320.0, 740.0]);
        assert_eq!(turn(&demo), 90f64.to_radians());
        let model = &demo.setup.as_ref().unwrap().model;
        assert!(model.links.iter().any(|l| l.name == "hand") && model.name == "mine");
    }

    #[test]
    fn takes_the_settings_made_for_moveit() {
        let file = |path: &str, text: &str| (path.to_owned(), bytes(text));
        let settings = || {
            vec![
                file("arm_moveit_config/package.xml", "<package><name>arm_moveit_config</name><exec_depend>arm_description</exec_depend></package>"),
                file("arm_moveit_config/config/arm.srdf", r#"<robot name="arm6"><group name="all"><chain base_link="base_link" tip_link="tool0"/></group>
                    <group name="some"><chain base_link="base_link" tip_link="link4"/></group>
                    <group_state name="up" group="all"><joint name="shoulder_pan" value="0"/><joint name="shoulder_lift" value="0.1"/><joint name="elbow" value="0.2"/><joint name="wrist_1" value="0"/><joint name="wrist_2" value="0.1"/><joint name="wrist_3" value="0"/></group_state></robot>"#),
                file("arm_moveit_config/config/joint_limits.yaml", "joint_limits:\n  shoulder_pan: {has_acceleration_limits: true, max_acceleration: 1}"),
            ]
        };
        let robot = || {
            vec![
                file(
                    "arm_description/package.xml",
                    "<package><name>arm_description</name></package>",
                ),
                file("arm_description/urdf/arm.urdf", ARM6_URDF),
            ]
        };
        let check = |demo: &YourArmDemo| {
            assert_eq!(demo.error, None);
            let setup = demo.setup.as_ref().unwrap();
            let known = setup.moveit.as_ref().unwrap();
            assert_eq!(known.group.as_deref(), Some("all"));
            assert_eq!(known.states[0].0, "up");
            assert_eq!(setup.scene.chain().joints()[0].max_acceleration, 1.0);
            assert!(path(demo));
        };
        // The settings first, the robot first, and both at once.
        let mut demo = YourArmDemo::default();
        demo.open(settings());
        screen(&mut demo, SIZE);
        let error = demo.error.clone().unwrap();
        assert!(error.contains("arm_description"), "{error}");
        demo.open(robot());
        screen(&mut demo, SIZE);
        check(&demo);
        let mut demo = YourArmDemo::default();
        demo.open(robot());
        screen(&mut demo, SIZE);
        assert!(demo.setup.as_ref().unwrap().moveit.is_none());
        demo.open(settings());
        screen(&mut demo, [320.0, 740.0]);
        check(&demo);
        demo.open(robot().into_iter().chain(settings()).collect());
        screen(&mut demo, SIZE);
        check(&demo);
        // Corrected and dropped again.
        let mut changed = settings();
        changed[2].1 = bytes(
            "joint_limits:\n  shoulder_pan: {has_acceleration_limits: true, max_acceleration: 2.0}",
        );
        demo.open(changed);
        screen(&mut demo, SIZE);
        let setup = demo.setup.as_ref().unwrap();
        assert_eq!(setup.scene.chain().joints()[0].max_acceleration, 2.0);
        demo.group = Some("some".into());
        demo.drop_setup();
        demo.step = Step::SetUp { waited: false };
        screen(&mut demo, SIZE);
        assert!(demo.setup.as_ref().unwrap().home.len() < 6);
    }

    #[test]
    fn opens_an_archive_with_several_robots() {
        let (robot, table) = (
            with_mesh(),
            r#"<robot name="t"><link name="table"/></robot>"#,
        );
        let files = [
            ("clone-main/a_table.urdf", table.as_bytes()),
            (
                "clone-main/package.xml",
                b"<package><name>my_arm</name></package>",
            ),
            ("clone-main/.git/config.xml", b"?"),
            ("clone-main/meshes/arm.obj", MESH.as_bytes()),
            ("clone-main/urdf/robots/arm.urdf", robot.as_bytes()),
        ];
        let archive = crate::zip::tests::archive(&files);
        let mut demo = YourArmDemo::default();
        demo.open(vec![(
            "clone.zip".into(),
            Handle::Bytes(archive[..].into()),
        )]);
        screen(&mut demo, SIZE);
        // The one with an arm, though the other one comes first.
        assert_eq!((demo.robots.len(), demo.error.clone()), (2, None));
        assert_eq!(demo.robot, "clone-main/urdf/robots/arm.urdf");
        assert!(!demo.lacks_meshes() && path(&demo));

        demo.open(vec![("no.zip".into(), bytes("PK, but no more"))]);
        screen(&mut demo, SIZE);
        assert!(demo.error.unwrap().contains("no.zip"));
    }

    /// How a robot from the disk is drawn: `ROBOT=file cargo test --release ...`.
    #[test]
    #[ignore = "needs a file"]
    fn draws_a_robot() {
        let mut demo = YourArmDemo::default();
        let file = std::env::var("ROBOT").unwrap();
        demo.open(files::around(file.as_ref()).unwrap());
        let clock = web_time::Instant::now();
        screen(&mut demo, SIZE);
        println!("{:?}, of which {:?} to set up", clock.elapsed(), demo.took);
        println!(
            "{:#?}\n{:?}, given {:?}",
            demo.robots, demo.error, demo.given
        );
        demo.upright = Some(5.0);
        let (mut found, mut longest) = (0, Duration::ZERO);
        for _ in 0..10 {
            demo.random_goal();
            let clock = web_time::Instant::now();
            demo.plan();
            screen(&mut demo, SIZE);
            longest = longest.max(clock.elapsed());
            found += usize::from(path(&demo));
        }
        println!("upright {found} of 10, {longest:?} at most");
        let case = demo.replay.case.as_ref().unwrap();
        for _ in 0..5 {
            println!("{:?}", view::time_to_draw(case, [700, 500]));
        }
    }
}
