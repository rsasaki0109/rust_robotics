//! An arm from the files of its description, dropped on the page: what was found
//! out about it, what is wrong with it, and plans to wherever its tool is
//! dragged. All of that is `rust_robotics::manipulation::setup`, without a disk.

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics::manipulation::explain::{ExplainConfig, Goal};
use rust_robotics::manipulation::ik::{solve_ik, IkConfig};
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::sample_robots::{arm6_with_fingers, ARM6_URDF};
use rust_robotics::manipulation::setup::{
    find_arms, ArmSetup, Files, Finding, SetupConfig, Severity, Trial,
};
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
    /// First and last link that were chosen.
    links: Option<(String, String)>,
    setup: Option<ArmSetup>,
    /// How long that took.
    took: Duration,
    aim: Option<Aim>,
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
            links: None,
            setup: None,
            took: Duration::ZERO,
            aim: None,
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
        format!("tab=urdf&urdf_sample={sample}&urdf_box={boxed}")
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let slug = crate::share::value(query, "urdf_sample");
        let sample = Sample::ALL.into_iter().find(|s| Some(s.slug()) == slug);
        if let Some(sample) = sample {
            self.choose(sample);
            self.box_next = crate::share::boolean(query, "urdf_box") == Some(true);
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
        self.robot.clear();
        self.links = None;
        self.drop_setup();
    }

    /// The robot stays, what was made of it does not.
    fn drop_setup(&mut self) {
        self.step = Step::Idle;
        (self.setup, self.aim, self.obstacle) = (None, None, None);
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
                "There is nothing of a robot in this: no .urdf, .zip, .stl, .obj or .dae".into(),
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
        if self.lacks_meshes() {
            let mut files = self.files.clone();
            for (path, _) in &came {
                if !self.handles.contains_key(path) {
                    files.add(path, None);
                }
            }
            let count = |files: &Files| files.meshes_of(&self.robot).map_or(0, |m| m.len());
            if count(&files) > count(&self.files) {
                self.files = files;
                for (path, handle) in came {
                    self.handles.entry(path).or_insert(handle);
                }
                self.drop_setup();
                self.step = Step::Reading;
                return;
            }
        }
        let any = |end: &str| came.iter().map(|f| &f.0).find(|path| path.ends_with(end));
        if any(".urdf").is_none() {
            self.step = Step::Idle;
            // Named like that, it is the whole robot and no part of one.
            let xacro = any(".urdf.xacro").or_else(|| any(".xacro"));
            self.error = Some(match (xacro, self.lacks_meshes()) {
                (Some(path), _) => {
                    let name = path.rsplit('/').next().unwrap_or(path);
                    format!(
                        "There is no .urdf in this, but a xacro file, which makes one. Run `xacro {name} > robot.urdf`, then drop robot.urdf together with this folder, or one after the other."
                    )
                }
                (None, true) => "The meshes that are missing are not in this.".to_owned(),
                (None, false) => "There is no .urdf in this.".to_owned(),
            });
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
    /// deep down.
    fn find_robots(&mut self) {
        let mut robots: Vec<(bool, usize, String)> = Vec::new();
        for path in self.handles.keys().filter(|p| ending(p) == "urdf") {
            let text = self.files.text(path).unwrap_or_default();
            let model = RobotModel::from_urdf_str(&text);
            let armed = model.is_ok_and(|model| !find_arms(&model).is_empty());
            robots.push((!armed, path.matches('/').count(), path.clone()));
        }
        robots.sort();
        self.robots = robots.into_iter().map(|r| r.2).collect();
        self.robot = self.robots.first().cloned().unwrap_or_default();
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
                if self.ask(ctx, |p| ending(p) == "urdf" || name(p) == "package.xml") {
                    return;
                }
                if self.robot.is_empty() {
                    self.find_robots();
                }
                let meshes = self.files.meshes_of(&self.robot);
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
            ..Default::default()
        };
        let begin = web_time::Instant::now();
        let setup = ArmSetup::from_files(&self.files, &self.robot, &config);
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
                let text = self.files.text(&self.robot).unwrap_or_default();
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

    /// A state in which nothing touches and that is not close to home.
    fn random_goal(&mut self) {
        self.seed += 1;
        let (Some(setup), Some(scene)) = (&self.setup, self.scene()) else {
            return;
        };
        let chain = scene.chain();
        let mut rng = StdRng::seed_from_u64(self.seed);
        let any = (0..2_000).map(|_| chain.random_state(&mut rng));
        let free = any.filter(|q| scene.is_state_valid(q)).take(5);
        let at = |q: &[f64]| chain.forward_kinematics(q).translation.vector;
        let home = at(&setup.home);
        let far = |q: &Vec<f64>| (at(q) - home).norm();
        let furthest = free.max_by(|a, b| far(a).total_cmp(&far(b)));
        let q = furthest.unwrap_or_else(|| setup.home.clone());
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
        let (setup, aim) = (self.setup.as_ref()?, self.aim.as_ref()?);
        let goal = match aim.by_joints {
            true => Goal::Joints(&aim.q),
            false => Goal::Tool(&aim.pose),
        };
        let config = ExplainConfig {
            ik: self.ik(),
            ..Default::default()
        };
        Some(PlanRecord::new(&self.scene()?, &setup.home, goal, config))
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
            let same = |r: &PlanRecord| r.scene.objects() == record.scene.objects();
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
        let (Some(setup), Some(aim)) = (&self.setup, &self.aim) else {
            return;
        };
        let size = f64::from(self.replay.case.as_ref().map_or(1.0, view::reach));
        let config = RrtConnectConfig {
            max_iterations: 2_000,
            shortcut_iterations: 0,
            ..Default::default()
        };
        let mut first = None;
        for part in [0.12, 0.08, 0.05] {
            for share in [0.5, 0.35, 0.65] {
                let each = setup.home.iter().zip(&aim.q);
                let q: Vec<f64> = each.map(|(a, b)| a + share * (b - a)).collect();
                let tool = setup.scene.chain().forward_kinematics(&q);
                let half_extents = Vector3::repeat(part * size);
                let shape = Shape::Box { half_extents };
                let middle = Isometry3::from(tool.translation.vector);
                let obstacle = WorldObject::new("box", shape, middle);
                let mut scene = setup.scene.clone();
                scene.add_object(obstacle.clone());
                first.get_or_insert(obstacle.clone());
                if !scene.is_state_valid(&setup.home) || !scene.is_state_valid(&aim.q) {
                    continue;
                }
                let planner = RrtConnect::new(&scene, config.clone());
                if planner.is_ok_and(|p| p.plan(&setup.home, &aim.q).is_ok()) {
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
        let some = setup.try_out(2, Duration::from_millis(50), 100 + sum.plans as u64);
        self.trying = match some {
            Ok(some) if some.plans > 0 => {
                sum.poses += some.poses;
                sum.reached += some.reached;
                sum.plans += some.plans;
                sum.planned += some.planned;
                sum.longest_plan = sum.longest_plan.max(some.longest_plan);
                sum.plans < TRIES
            }
            _ => false,
        };
        ctx.request_repaint();
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.source(ctx, ui);
        if self.setup.is_some() {
            self.robot_ui(ui);
            self.goal_ui(ui);
            self.trial_ui(ui);
            self.save_ui(ui);
        }
        crate::ui_kit::how_it_works(
            ui,
            "urdf_how",
            "Which joints make up the arm, where its tool is, which links can touch each other and a posture to start from are worked out from the URDF alone: what the MoveIt Setup Assistant asks for. Links are brought to touch in 5000 random states, and by a search for those that never do in them; pairs that cannot are not checked in plans. Shapes are the ones for collisions, each as its convex hull when it plans. The same Rust code runs in this page, on one core and with nothing sent anywhere; the command rr-arm does the same on your computer, there with xacro.",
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
            "Or drop them anywhere here: a .urdf with the folder of its meshes, or a .zip of both. They stay on your computer.",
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
                (self.robot, self.links) = (robot, None);
                self.step = Step::Reading;
            }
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
        if setup.arms.len() > 1 {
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

    fn save_ui(&mut self, ui: &mut egui::Ui) {
        section(ui, "TAKE IT WITH YOU");
        let Some(setup) = &self.setup else { return };
        ui.horizontal_wrapped(|ui| {
            let srdf = ui.button("Save the SRDF");
            self.replay.place("srdf", &srdf);
            if srdf.clicked() {
                self.saved = Some(files::save("robot.srdf", setup.to_srdf().as_bytes()));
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
        set("robots", self.robots.len().to_string());
        set("took", self.took.as_millis().to_string());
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
        assert!(trial.plans == TRIES && trial.planned >= TRIES - 1);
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
        // Something that has to be made into a URDF first.
        let xacro = ("my_arm/urdf/arm.urdf.xacro".to_owned(), bytes("<robot/>"));
        demo.open(vec![xacro.clone()]);
        screen(&mut demo, SIZE);
        let error = demo.error.clone().unwrap();
        assert!(
            error.contains("xacro arm.urdf.xacro > robot.urdf"),
            "{error}"
        );
        assert!(demo.setup.is_some(), "the one before stays");

        demo.open(vec![("robot.urdf".into(), bytes(&with_mesh()))]);
        screen(&mut demo, SIZE);
        assert!(demo.lacks_meshes() && demo.error.is_none());
        // Of no use.
        demo.open(vec![("other/a.obj".into(), bytes(MESH))]);
        screen(&mut demo, SIZE);
        assert!(demo.lacks_meshes() && demo.error.is_some());
        // The folder with the meshes, in which there is no URDF.
        demo.open(vec![xacro, ("my_arm/meshes/arm.obj".into(), bytes(MESH))]);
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
        let path = std::env::var("ROBOT").unwrap();
        demo.open(files::around(path.as_ref()).unwrap());
        let clock = web_time::Instant::now();
        screen(&mut demo, SIZE);
        println!("{:?}, of which {:?} to set up", clock.elapsed(), demo.took);
        let case = demo.replay.case.as_ref().unwrap();
        for _ in 0..5 {
            println!("{:?}", view::time_to_draw(case, [700, 500]));
        }
    }
}
