//! A robot from the `nav2_params.yaml` that it drives with: what is taken
//! over, what looks wrong, and a drive with it. Its behavior trees are only checked.

use egui::Color32;
use rust_robotics::navigation::nav2::check::{Check, Corrected, Known, Moved, Outcome};
use rust_robotics::navigation::nav2::Nav2Params;
use rust_robotics_core::Point2D;

use crate::drive_replay::view::{BETTER, WRONG};
use crate::drive_replay::{Case, DriveReplayDemo};
use crate::files::{self, Folder, Reader};
use crate::ui_kit;

const MIND: Color32 = Color32::from_rgb(255, 190, 90);
/// Larger files are no parameters \[bytes\].
const LARGEST: usize = 4 << 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sample {
    Round,
    Long,
    Mistakes,
    Tree,
}

impl Sample {
    const ALL: [Self; 4] = [Self::Round, Self::Long, Self::Mistakes, Self::Tree];

    fn label(self) -> &'static str {
        match self {
            Self::Round => "Small and round",
            Self::Long => "Long, forwards only",
            Self::Mistakes => "With mistakes",
            Self::Tree => "A behavior tree",
        }
    }

    fn slug(self) -> &'static str {
        match self {
            Self::Round => "round",
            Self::Long => "long",
            Self::Mistakes => "mistakes",
            Self::Tree => "tree",
        }
    }

    fn text(self) -> &'static str {
        match self {
            Self::Round => include_str!("your_robot/round.yaml"),
            Self::Long => include_str!("your_robot/long.yaml"),
            Self::Mistakes => include_str!("your_robot/mistakes.yaml"),
            Self::Tree => include_str!("your_robot/tree.xml"),
        }
    }
}

pub struct YourRobotDemo {
    sample: Option<Sample>,
    /// Parameter files among those that came, with their texts.
    found: Vec<(String, String)>,
    /// The one that is shown.
    shown: usize,
    params: Option<Nav2Params>,
    known: Known,
    /// The version before, to see only what is different.
    before: Option<Known>,
    /// Defaults that are different then.
    moved: Vec<Moved>,
    /// What Nav2 itself makes of the file.
    check: Option<Check>,
    /// The file with what is beyond doubt corrected, if there is any.
    corrected: Option<Corrected>,
    /// The same, and with what makes trouble on the way set otherwise.
    tuned: Option<Corrected>,
    /// What was corrected and saved.
    saved: Vec<String>,
    error: Option<String>,
    goal: Option<Point2D>,
    with_box: bool,
    /// The drive has to be made anew.
    changed: bool,
    drive: DriveReplayDemo,
    reader: Reader,
    /// Read so far, until all are.
    came: Vec<(String, Result<Vec<u8>, String>)>,
    waiting: Option<Folder>,
    /// Centres of widgets, for tests in the browser.
    places: Vec<(String, egui::Pos2)>,
}

impl Default for YourRobotDemo {
    fn default() -> Self {
        let mut demo = Self {
            sample: None,
            found: vec![],
            shown: 0,
            params: None,
            known: Known::default(),
            before: None,
            moved: vec![],
            check: None,
            corrected: None,
            tuned: None,
            saved: vec![],
            error: None,
            goal: None,
            with_box: true,
            changed: false,
            drive: DriveReplayDemo::default(),
            reader: Reader::default(),
            came: vec![],
            waiting: None,
            places: vec![],
        };
        demo.choose(Sample::Round);
        demo
    }
}

/// `Jazzy` for `jazzy`.
fn capital(word: &str) -> String {
    let (first, rest) = word.split_at(word.len().min(1));
    first.to_uppercase() + rest
}

fn is_tree(text: &str) -> bool {
    let text = text.trim_start_matches('\u{feff}').trim_start();
    text.starts_with('<')
}

/// Whether this is a parameter file with something of Nav2 in it, or a behavior tree.
pub fn is_nav2(file: &[u8]) -> bool {
    let text = String::from_utf8_lossy(&file[..file.len().min(LARGEST)]);
    if is_tree(&text) {
        return text.contains("<BehaviorTree") || text.contains("BTCPP_format");
    }
    let nodes = ["controller_server:", "local_costmap:", "global_costmap:"];
    text.contains("ros__parameters:") && nodes.iter().any(|n| text.contains(n))
}

impl YourRobotDemo {
    pub fn share_query(&self) -> String {
        // A file is not shared: only its owner has it.
        let sample = self.sample.unwrap_or(Sample::Round).slug();
        format!("tab=nav2&nav2_sample={sample}")
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let slug = crate::share::value(query, "nav2_sample");
        if let Some(sample) = Sample::ALL.into_iter().find(|s| Some(s.slug()) == slug) {
            self.choose(sample);
        }
    }

    fn choose(&mut self, sample: Sample) {
        self.found = vec![(sample.label().to_owned(), sample.text().to_owned())];
        self.show(0);
        self.sample = Some(sample);
    }

    /// Files that were dropped or chosen; they are read in the next frame.
    pub fn open(&mut self, folder: Folder) {
        let yaml = |name: &str| ["yaml", "yml", "xml"].contains(&&files::ending(name)[..]);
        let folder: Folder = folder.into_iter().filter(|(n, _)| yaml(n)).collect();
        match folder.is_empty() {
            true => self.error = Some("There is no .yaml or .xml file in it.".to_owned()),
            false => self.waiting = Some(folder),
        }
    }

    fn read(&mut self, ctx: &egui::Context) {
        if let Some(folder) = self.waiting.take() {
            self.reader.read(ctx, folder);
        }
        self.came.append(&mut self.reader.take());
        if self.reader.left() == 0 && !self.came.is_empty() {
            let came = std::mem::take(&mut self.came);
            self.take(came);
        }
    }

    fn take(&mut self, came: Vec<(String, Result<Vec<u8>, String>)>) {
        let one = came.len() == 1;
        let mut found = Vec::new();
        let mut error = None;
        for (name, read) in came {
            match read {
                Ok(bytes) if one || is_nav2(&bytes) => {
                    found.push((name, String::from_utf8_lossy(&bytes).into_owned()));
                }
                Ok(_) => {}
                Err(e) => error = Some(format!("{name}: {e}")),
            }
        }
        found.sort();
        if found.is_empty() {
            let none =
                "None of these files has parameters of Nav2's controller_server or costmaps, or a behavior tree.";
            self.error = Some(error.unwrap_or(none.to_owned()));
            return;
        }
        self.found = found;
        self.show(0);
    }

    fn show(&mut self, shown: usize) {
        self.shown = shown;
        self.sample = None;
        self.goal = None;
        self.look();
        if self.is_tree() {
            // There is nothing in it to drive with.
            self.params = None;
            self.error = None;
            return;
        }
        let (name, text) = &self.found[shown];
        match Nav2Params::parse(text) {
            Ok(params) => {
                self.params = Some(params);
                self.error = None;
                self.changed = true;
            }
            Err(e) => {
                // What was there before would look as if it were this file's.
                self.params = None;
                self.error = Some(format!("{name}: {e}"));
            }
        }
    }

    fn is_tree(&self) -> bool {
        self.check.as_ref().is_some_and(Check::is_tree)
    }

    /// What the chosen version of Nav2 makes of the file.
    fn look(&mut self) {
        self.saved.clear();
        self.moved.clear();
        // Trees can only ask for what the parameter files next to them list.
        let with = |mut known: Known| {
            for (name, text) in self.found.iter().filter(|(_, text)| !is_tree(text)) {
                known = known.with_parameters(name, text);
            }
            known
        };
        let known = with(self.known.clone());
        let before = self.before.clone().map(with);
        let text = &self.found[self.shown].1;
        self.check = match &before {
            None => Check::parse(text, &known).ok(),
            Some(before) => Check::upgrade(text, before, &known).ok().map(|u| {
                self.moved = u.moved;
                u.check
            }),
        };
        let corrected = Check::correct_from(text, before.as_ref(), &known).ok();
        let count = corrected.as_ref().map_or(0, |c| c.changes.len());
        self.corrected = corrected.filter(|c| !c.changes.is_empty());
        let tuned = Check::take_advice(text, &known).ok();
        let tuned = tuned.filter(|t| before.is_none() && t.changes.len() > count);
        self.tuned = tuned;
    }

    /// Which Nav2 it is for, and which it was before.
    fn versions(&mut self, ui: &mut egui::Ui) {
        let mut places = Vec::new();
        let mut looks = false;
        ui.horizontal_wrapped(|ui| {
            for distro in Known::distros() {
                let on = self.known.distro() == distro;
                let chip = ui.selectable_label(on, capital(distro));
                if chip.clicked() && !on {
                    self.known = Known::of(distro).unwrap_or_default();
                    self.before = None;
                    looks = true;
                }
                places.push((format!("for-{distro}"), chip));
            }
        });
        let older: Vec<_> = Known::distros()
            .take_while(|d| *d != self.known.distro())
            .collect();
        if !older.is_empty() {
            ui_kit::hint(ui, "Only what is different from:");
            ui.horizontal_wrapped(|ui| {
                for distro in older {
                    let on = self.before.as_ref().is_some_and(|b| b.distro() == distro);
                    let chip = ui.selectable_label(on, capital(distro));
                    if chip.clicked() {
                        self.before = Known::of(distro).filter(|_| !on);
                        looks = true;
                    }
                    places.push((format!("from-{distro}"), chip));
                }
            });
        }
        for (name, response) in places {
            self.place(name, &response);
        }
        if looks {
            self.look();
        }
    }

    /// Saves the file with the corrections, and goes on with that.
    fn correct(&mut self, corrected: Option<Corrected>) {
        let Some(corrected) = corrected else { return };
        let name = &self.found[self.shown].0;
        let file = match self.sample {
            Some(Sample::Tree) => "navigate.xml",
            Some(_) => "nav2_params.yaml",
            None => name.rsplit('/').next().unwrap_or(name),
        };
        let mut saved = vec![files::save(file, corrected.text.as_bytes())];
        saved.extend(corrected.changes.iter().map(ToString::to_string));
        self.found[self.shown] = (format!("{name} (corrected)"), corrected.text);
        self.show(self.shown);
        self.saved = saved;
    }

    fn start(&mut self) {
        self.changed = false;
        let Some(params) = &self.params else { return };
        let case = Case::of(params.config.clone(), self.goal, self.with_box);
        let name = &self.found[self.shown].0;
        let title = name.rsplit('/').next().unwrap_or(name).to_owned();
        self.error = self.drive.drive(title, case).err();
        if self.error.is_some() && self.goal.take().is_none() {
            // Not only the goal is wrong.
            self.params = None;
        }
    }

    fn place(&mut self, name: impl Into<String>, response: &egui::Response) {
        self.places.push((name.into(), response.rect.center()));
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        ui_kit::section(ui, "YOUR SETTINGS");
        #[cfg(target_arch = "wasm32")]
        {
            let open = ui.button("Open nav2_params.yaml or a tree");
            self.place("open", &open);
            if open.clicked() {
                files::choose(ctx, false);
            }
            ui_kit::hint(
                ui,
                "Or drop the file, or a folder with it, anywhere here. It stays on your computer.",
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            ui_kit::hint(
                ui,
                "Drop a nav2_params.yaml here, or name it when starting.",
            );
        }
        if let Some(error) = &self.error {
            ui.colored_label(WRONG, error);
        }
        if self.found.len() > 1 {
            let mut chosen = None;
            let mut places = Vec::new();
            for (k, (name, _)) in self.found.iter().enumerate() {
                let label = ui.selectable_label(k == self.shown, name);
                if label.clicked() {
                    chosen = Some(k);
                }
                places.push((format!("file-{k}"), label));
            }
            for (name, response) in places {
                self.place(name, &response);
            }
            if let Some(k) = chosen {
                self.show(k);
            }
        }

        ui_kit::section(ui, "OR ONE OF THESE");
        ui.horizontal_wrapped(|ui| {
            for sample in Sample::ALL {
                let chip = ui.selectable_label(self.sample == Some(sample), sample.label());
                self.place(sample.slug(), &chip);
                if chip.clicked() {
                    self.choose(sample);
                }
            }
        });
        self.for_nav2(ui);
        if self.is_tree() {
            let robots = self.found.iter().filter(|(_, text)| !is_tree(text));
            let robots: Vec<&str> = robots.map(|(name, _)| &name[..]).collect();
            let hint = match robots.is_empty() {
                true => "Drop it together with its nav2_params.yaml, or the folder with both, to see whether the planners, controllers and behaviors that it asks for are in there.".to_owned(),
                false => format!("The planners, controllers and behaviors that it asks for were looked up in {}.", robots.join(", ")),
            };
            ui_kit::hint(ui, &hint);
            ui_kit::how_it_works(
                ui,
                "nav2_tree_how",
                "Which nodes and ports there are was asked of each version of Nav2, and what the check says was compared with what its bt_navigator does with the same trees. Nodes of your own are named and left alone. A tree is only checked here: the drives on this page are planned without one.",
            );
        }
        if self.params.is_none() {
            return;
        }
        self.report(ui);
        self.drive.why(ui);

        ui_kit::section(ui, "DRIVE");
        let with_box = ui.checkbox(&mut self.with_box, "A box that is not on the map");
        self.place("box", &with_box);
        self.changed |= with_box.changed();
        let again = ui.button("▶ Drive again");
        self.place("again", &again);
        self.changed |= again.clicked();
        self.drive.show(ui);
        ui_kit::hint(
            ui,
            "Click on the map to choose another goal. Scroll to zoom, drag to move the map.",
        );
        ui_kit::how_it_works(
            ui,
            "nav2_how",
            "The Rust navigator of this project takes the place of Nav2's planner, controller, behaviors and collision monitor. It reads the parameters made for those: what describes the robot and how close it may come is taken over, and the tuning of Nav2's own algorithms is not. The robot here is simulated: it does exactly what it is told, and its rooms are larger if it needs a wider door. On a computer, rr-nav does the same with your own map, and navigator_node drives a real robot in ROS 2.",
        );
    }

    /// For those who stay with Nav2.
    fn for_nav2(&mut self, ui: &mut egui::Ui) {
        if self.check.is_none() {
            return;
        }
        ui_kit::section(ui, "DOES NAV2 TAKE IT?");
        self.versions(ui);
        let Some(check) = &self.check else { return };
        let count = |o| check.findings.iter().filter(|f| f.outcome == o).count();
        if count(Outcome::Fails) + count(Outcome::Ignored) == 0 {
            let version = &check.version;
            let tree = check.is_tree();
            let yes = match &self.before {
                Some(_) if tree => format!("As before, the whole tree: Nav2 {version}."),
                None if tree => format!("Yes, the whole tree: Nav2 {version}."),
                Some(_) => format!("As before, every setting: Nav2 {version}."),
                None => format!("Yes, every setting: Nav2 {version}."),
            };
            ui.colored_label(BETTER, yes);
        }
        let mut places = Vec::new();
        let (fails, unused) = match check.is_tree() {
            true => ("Nav2 does not take it", "Worth a look"),
            false => ("Nav2 does not start", "Less effect than it looks"),
        };
        for (outcome, title, color) in [
            (Outcome::Fails, fails, WRONG),
            (Outcome::Ignored, "Ignored without a word", MIND),
            (Outcome::Unused, unused, MIND),
        ] {
            let all = count(outcome);
            if all == 0 {
                continue;
            }
            let title = egui::RichText::new(format!("{title}: {all}")).color(color);
            let header = egui::CollapsingHeader::new(title)
                .id_salt(("nav2_check", outcome))
                .default_open(outcome != Outcome::Unused)
                .show(ui, |ui| {
                    for f in check.findings.iter().filter(|f| f.outcome == outcome) {
                        ui.label(format!("Line {}: {}", f.line, f.setting));
                        ui_kit::hint(ui, &f.what);
                    }
                });
            places.push((
                format!("{outcome:?}").to_lowercase(),
                header.header_response,
            ));
        }
        if !self.moved.is_empty() {
            let title = format!("Not in the file, other default: {}", self.moved.len());
            let header = egui::CollapsingHeader::new(egui::RichText::new(title).color(MIND))
                .id_salt("nav2_moved")
                .show(ui, |ui| {
                    for m in &self.moved {
                        ui.label(&m.setting);
                        ui_kit::hint(ui, &format!("{} instead of {}", m.now, m.before));
                    }
                });
            places.push(("moved".to_owned(), header.header_response));
        }
        if !check.advice.is_empty() {
            let title = format!("Trouble on the way: {}", check.advice.len());
            let header = egui::CollapsingHeader::new(egui::RichText::new(title).color(MIND))
                .id_salt("nav2_advice")
                .show(ui, |ui| {
                    for a in &check.advice {
                        ui.label(format!("Line {}: {}", a.line, a.setting));
                        ui_kit::hint(ui, &a.what);
                        if let Some(better) = a.better() {
                            ui.colored_label(BETTER, better);
                        }
                        ui_kit::hint(ui, &format!("Measured: {}", a.seen));
                    }
                });
            places.push(("advice".to_owned(), header.header_response));
        }
        if !check.unchecked.is_empty() {
            let hint = format!("Not checked: {}", check.unchecked.join(", "));
            ui_kit::hint(ui, &hint);
        }
        let mut correct = false;
        if let Some(corrected) = &self.corrected {
            let title = match corrected.changes.len() {
                1 => "Correct one and save the file".to_owned(),
                n => format!("Correct {n} and save the file"),
            };
            let changes = corrected.changes.iter().map(ToString::to_string);
            let changes: Vec<String> = changes.collect();
            let button = ui.button(title).on_hover_text(changes.join("\n"));
            correct = button.clicked();
            places.push(("correct".to_owned(), button));
            ui_kit::hint(
                ui,
                "Only what is beyond doubt. What was ignored so far takes effect then.",
            );
        }
        let mut tune = false;
        if let Some(tuned) = &self.tuned {
            let changes = tuned.changes.iter().map(ToString::to_string);
            let changes: Vec<String> = changes.collect();
            let button = ui.button("Set what makes trouble otherwise, and save");
            let button = button.on_hover_text(changes.join("\n"));
            tune = button.clicked();
            places.push(("tune".to_owned(), button));
            ui_kit::hint(
                ui,
                "With the corrections. The robot drives in another way then, so try it out.",
            );
        }
        for (k, said) in self.saved.iter().enumerate() {
            match k {
                0 => _ = ui.colored_label(BETTER, said),
                _ => ui_kit::hint(ui, said),
            }
        }
        for (name, response) in places {
            self.place(name, &response);
        }
        if correct {
            let corrected = self.corrected.take();
            self.correct(corrected);
        } else if tune {
            let tuned = self.tuned.take();
            self.correct(tuned);
        }
    }

    fn report(&mut self, ui: &mut egui::Ui) {
        let Some(params) = &self.params else { return };
        let c = &params.config;
        let size = match &c.footprint {
            Some(_) => "with an outline".to_owned(),
            None => format!("round, {:.2} m across", 2.0 * c.robot_radius),
        };
        ui_kit::section(ui, "THE ROBOT");
        ui.label(format!(
            "{size} · up to {:.2} m/s, {:.0} deg/s · stops within {:.2} m",
            c.controller.vx_max,
            c.controller.wz_max.to_degrees(),
            c.goal_tolerance
        ));

        ui_kit::section(ui, "WHAT TO MIND");
        if params.cautions.is_empty() {
            ui.colored_label(BETTER, "Nothing: no setting works differently here.");
        }
        for caution in &params.cautions {
            ui.colored_label(MIND, &caution.setting);
            ui.label(&caution.why);
        }

        ui.add_space(4.0);
        let mut places = Vec::new();
        let title = format!("Taken over: {} settings", params.taken.len());
        let header = egui::CollapsingHeader::new(title)
            .id_salt("nav2_taken")
            .show(ui, |ui| {
                for t in &params.taken {
                    ui.label(format!("{}: {}", t.setting, t.value));
                    ui_kit::hint(ui, &format!("sets {}", t.becomes));
                }
            });
        places.push(("taken", header.header_response));
        let count: usize = params.left.iter().map(|l| l.settings.len()).sum();
        let header = egui::CollapsingHeader::new(format!("Not used: {count} settings"))
            .id_salt("nav2_left")
            .show(ui, |ui| {
                for l in &params.left {
                    ui.label(format!("{}: {}", l.node, l.settings.len()))
                        .on_hover_text(l.settings.join("\n"));
                    ui_kit::hint(ui, &l.why);
                }
            });
        places.push(("left", header.header_response));
        for (name, response) in places {
            self.place(name, &response);
        }
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.read(ctx);
        // In the frame before; unless something else was chosen since.
        if let Some(goal) = self.drive.clicked().filter(|_| !self.changed) {
            self.goal = Some(goal);
            self.changed = true;
        }
        if self.changed {
            self.start();
        }
        if self.is_tree() {
            self.lines(ui);
        } else if self.params.is_some() {
            self.drive.scene(ctx, ui);
            if self.drive.clicked().is_some() {
                ctx.request_repaint();
            }
        } else {
            ui_kit::hint(
                ui,
                "Open a nav2_params.yaml or a behavior tree, or choose one of the examples.",
            );
        }
        self.publish();
        self.places.clear();
    }

    /// The file, with what is wrong under the lines.
    fn lines(&self, ui: &mut egui::Ui) {
        let Some(check) = &self.check else { return };
        let (name, text) = &self.found[self.shown];
        ui.label(egui::RichText::new(name).strong());
        let lines: Vec<&str> = text.lines().collect();
        egui::ScrollArea::both()
            .id_salt("nav2_lines")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                ui.spacing_mut().item_spacing.y = 2.0;
                for (n, line) in lines.iter().enumerate() {
                    let here = || check.findings.iter().filter(|f| f.line == n + 1);
                    let color = |o| if o == Outcome::Fails { WRONG } else { MIND };
                    // The font of this page is not one with letters of the same width.
                    let deep = line.len() - line.trim_start().len();
                    ui.horizontal(|ui| {
                        let number = egui::vec2(24.0, ui.text_style_height(&egui::TextStyle::Body));
                        let right = egui::Layout::right_to_left(egui::Align::Center);
                        ui.allocate_ui_with_layout(number, right, |ui| {
                            ui.weak((n + 1).to_string());
                        });
                        ui.add_space(7.0 * deep as f32);
                        let line = line.trim_start();
                        match here().map(|f| f.outcome).min() {
                            Some(worst) => ui.colored_label(color(worst), line),
                            None => ui.label(line),
                        };
                    });
                    for f in here() {
                        let what = format!("^ {}: {}", f.setting, f.what);
                        ui.horizontal(|ui| {
                            ui.add_space(38.0 + 7.0 * deep as f32);
                            ui.colored_label(color(f.outcome), what);
                        });
                    }
                }
            });
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn publish(&self) {
        let _ = &self.places;
    }

    #[cfg(target_arch = "wasm32")]
    fn publish(&self) {
        let Some(canvas) = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.get_element_by_id("rust_robotics_playground"))
        else {
            return;
        };
        let set = |name: &str, value: String| {
            let _ = canvas.set_attribute(&format!("data-nav2-{name}"), &value);
        };
        set("file", self.found[self.shown].0.clone());
        set("error", self.error.clone().unwrap_or_default());
        let places = self.places.iter();
        let places: Vec<String> = places
            .map(|(name, p)| format!("\"{name}\":[{},{}]", p.x, p.y))
            .collect();
        set("actions", format!("{{{}}}", places.join(",")));
        let check = self.check.as_ref().map(ToString::to_string);
        set("check", check.unwrap_or_default());
        let moved: Vec<String> = self.moved.iter().map(ToString::to_string).collect();
        set("moved", moved.join("\n"));
        set("saved", self.saved.join("\n"));
        let Some(params) = &self.params else {
            set("taken", String::new());
            return set("cautions", String::new());
        };
        set("taken", params.taken.len().to_string());
        let cautions = params.cautions.iter();
        let cautions: Vec<String> = cautions
            .map(|c| format!("{}: {}", c.setting, c.why))
            .collect();
        set("cautions", cautions.join("\n"));
        let goal = self.goal.map(|g| format!("[{:.2},{:.2}]", g.x, g.y));
        set("goal", goal.unwrap_or_default());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use files::Handle;

    fn file(name: &str, text: &str) -> (String, Handle) {
        (name.to_owned(), Handle::Bytes(text.as_bytes().into()))
    }

    fn opened(folder: Folder) -> YourRobotDemo {
        let mut demo = YourRobotDemo::default();
        demo.open(folder);
        demo.read(&egui::Context::default());
        demo
    }

    #[test]
    fn samples_arrive_in_their_rooms() {
        for sample in [Sample::Round, Sample::Long, Sample::Mistakes] {
            let mut demo = YourRobotDemo::default();
            demo.choose(sample);
            demo.start();
            assert_eq!(demo.error, None, "{sample:?}");
            assert_eq!(demo.drive.run(), "reached", "{sample:?}");
            let cautions = &demo.params.as_ref().unwrap().cautions;
            assert_eq!(cautions.is_empty(), sample == Sample::Round, "{cautions:?}");
        }
        let misspelt = Nav2Params::parse(Sample::Mistakes.text()).unwrap().cautions;
        let misspelt = misspelt.iter().filter(|c| c.why.contains("misspelt"));
        assert_eq!(misspelt.count(), 2);
    }

    #[test]
    fn says_what_nav2_makes_of_it_and_corrects_it() {
        let count = |demo: &YourRobotDemo| {
            let findings = &demo.check.as_ref().unwrap().findings;
            let of = |o| findings.iter().filter(|f| f.outcome == o).count();
            (of(Outcome::Fails), of(Outcome::Ignored))
        };
        for sample in Sample::ALL {
            let mut demo = YourRobotDemo::default();
            demo.choose(sample);
            let expected = match sample {
                Sample::Mistakes => (1, 2),
                Sample::Tree => (1, 2),
                _ => (0, 0),
            };
            assert_eq!(count(&demo), expected, "{:?}", demo.check);
            assert_eq!(demo.corrected.is_some(), expected.0 > 0);
        }
        let demo = opened(vec![file("nav2.yaml", Sample::Mistakes.text())]);
        let fixed = demo.corrected.unwrap();
        assert_eq!(fixed.changes.len(), 3);
        let fixed = opened(vec![file("nav2.yaml", &fixed.text)]);
        assert_eq!(count(&fixed), (0, 0));
        assert_eq!(fixed.params.unwrap().config.controller.vx_max, 0.3);
        // For another version, and only what is different there.
        let mut demo = YourRobotDemo::default();
        demo.choose(Sample::Mistakes);
        demo.known = Known::of("lyrical").unwrap();
        demo.look();
        assert_eq!(demo.check.as_ref().unwrap().version, demo.known.version());
        let all = count(&demo);
        demo.before = Some(Known::default());
        demo.look();
        assert!(count(&demo).0 < all.0 && !demo.moved.is_empty());
        // Also where the drive cannot begin.
        let bad = "controller_server:\n  ros__parameters:\n    controller_frequency: often\n";
        let bad = opened(vec![file("bad.yaml", bad)]);
        assert!(bad.params.is_none() && count(&bad).0 > 0);
    }

    #[test]
    fn behavior_trees_are_checked_and_not_driven() {
        assert!(is_nav2(Sample::Tree.text().as_bytes()));
        assert!(!is_nav2(b"<robot name=\"a\"/>"));
        let mut demo = opened(vec![
            file("bot/package.xml", "<package/>"),
            file("bot/trees/go.xml", Sample::Tree.text()),
        ]);
        assert!(demo.is_tree() && demo.params.is_none());
        assert_eq!(demo.error, None);
        let fixed = demo.corrected.clone().unwrap();
        assert!(fixed.text.contains("goal=\"{goal}\""));
        assert!(fixed.text.contains("wait_duration=\"2.5\""));
        // Before changing over: what does something else then, and its correction.
        demo.known = Known::of("lyrical").unwrap();
        demo.before = Some(Known::default());
        demo.look();
        let found = &demo.check.as_ref().unwrap().findings;
        assert_eq!(found.len(), 1, "{found:?}");
        let fixed = demo.corrected.clone().unwrap();
        assert!(fixed.text.contains("wrap_around=\"true\""));
        // On to a file that drives.
        demo.choose(Sample::Round);
        assert!(!demo.is_tree() && demo.params.is_some());
    }

    #[test]
    fn a_tree_asks_for_what_the_parameters_next_to_it_have() {
        let tree = Sample::Tree.text().replace("{gaol}", "{goal}");
        let (from, to) = ("planner_id=\"GridBased\"", "planner_id=\"GridBase\"");
        let wrong = tree.replace(from, to);
        assert_ne!(wrong, tree);
        let params = "planner_server:\n  ros__parameters:\n    planner_plugins: [GridBased]\nlocal_costmap:\n  local_costmap:\n    ros__parameters:\n      robot_radius: 0.2\n";
        let mut demo = opened(vec![file("r/a.yaml", params), file("r/tree.xml", &wrong)]);
        demo.show(1);
        assert!(demo.is_tree());
        let said = demo.check.as_ref().unwrap().to_string();
        assert!(said.contains("no planner GridBase, only GridBased (r/a.yaml line 3)"));
        let corrected = demo.corrected.as_ref().unwrap();
        assert!(corrected.text.contains(from));
        // Alone, there is nothing to compare with.
        let alone = opened(vec![file("tree.xml", &wrong)]);
        assert!(!alone.check.unwrap().to_string().contains("GridBase"));
    }

    #[test]
    fn finds_the_parameters_in_a_folder() {
        let text = Sample::Long.text();
        let demo = opened(vec![
            file(
                "bot/config/slam.yaml",
                "slam:\n  ros__parameters:\n    a: 1\n",
            ),
            file("bot/config/nav2_b.yaml", Sample::Round.text()),
            file("bot/config/nav2_a.yaml", text),
            file("bot/meshes/base.stl", "solid"),
        ]);
        let names: Vec<&str> = demo.found.iter().map(|f| &f.0[..]).collect();
        assert_eq!(names, ["bot/config/nav2_a.yaml", "bot/config/nav2_b.yaml"]);
        assert!(demo.params.unwrap().config.footprint.is_some());
    }

    #[test]
    fn says_what_is_wrong_with_a_file() {
        let before = YourRobotDemo::default();
        assert!(before.params.is_some());
        let other = opened(vec![file("arm.yaml", "joints: 6\n")]);
        assert!(other.error.unwrap().starts_with("arm.yaml: "));
        assert!(other.params.is_none());
        let none = opened(vec![file("a.yaml", "x: 1"), file("b.yaml", "x: 1")]);
        assert!(none.error.unwrap().contains("None of these files"));
        let mut huge = opened(vec![file(
            "huge.yaml",
            "local_costmap:\n  ros__parameters:\n    robot_radius: -3\n",
        )]);
        huge.start();
        assert!(huge.error.is_some() && huge.params.is_none());
    }

    #[test]
    fn a_goal_in_a_wall_is_no_end() {
        let mut demo = YourRobotDemo {
            goal: Some(Point2D::new(-5.0, 1.0)),
            ..YourRobotDemo::default()
        };
        demo.start();
        assert!(demo.error.is_some() && demo.params.is_some());
        assert_eq!(demo.goal, None);
    }

    /// `NAV2_FILES="a.yaml b.yaml" cargo test -p rust_robotics_playground --release -- --ignored nav2_files --nocapture`
    #[test]
    #[ignore = "needs files"]
    fn nav2_files() {
        let mut arrived = 0;
        let files = std::env::var("NAV2_FILES").unwrap();
        let files: Vec<&str> = files.split_whitespace().collect();
        for path in &files {
            let text = std::fs::read_to_string(path).unwrap();
            assert!(is_nav2(text.as_bytes()), "{path}");
            let mut demo = opened(vec![file(path, &text)]);
            demo.start();
            assert_eq!(demo.error, None);
            let end = demo.drive.run();
            println!("{end} {path}");
            arrived += usize::from(end == "reached");
        }
        println!("{arrived} of {} arrived", files.len());
    }
}
