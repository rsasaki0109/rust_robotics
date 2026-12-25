//! Looks at a recorded plan of an arm again: how it stands at the start and at
//! the goal, what touches there, and why no path was found. Records come from
//! `rust_robotics::manipulation::record`; some failures are made here.

mod raster;
mod sample;
mod solid;
mod view;

use rust_robotics::manipulation::explain::{Explanation, Reason};
use rust_robotics::manipulation::{PlanRecord, RecordedGoal};

#[cfg(target_arch = "wasm32")]
use crate::files;
use crate::files::Opened;
use sample::Sample;

/// Pace of the arm along a path, for the joint that moves most \[rad/s\].
const PACE: f64 = 0.8;

/// Whether this is a recorded plan, of whatever version.
pub fn is_plan(file: &[u8]) -> bool {
    file.starts_with(b"RRARM")
}

/// What is known about a plan once it was looked into.
struct Case {
    record: PlanRecord,
    /// None if there is a path.
    why: Option<Explanation>,
    /// Postures at the goal.
    goals: Vec<Vec<f64>>,
    path: Option<Path>,
    /// Counts up with each case, for what is drawn from it.
    bodies: view::Bodies,
}

/// States with the time at each.
struct Path {
    states: Vec<(f64, Vec<f64>)>,
}

impl Path {
    fn new(states: Vec<Vec<f64>>) -> Self {
        let mut timed: Vec<(f64, Vec<f64>)> = Vec::with_capacity(states.len());
        for q in states {
            let time = timed.last().map_or(0.0, |(t, before)| {
                let each = before.iter().zip(&q).map(|(a, b)| (a - b).abs());
                t + each.fold(0.0, f64::max) / PACE
            });
            timed.push((time, q));
        }
        Self { states: timed }
    }

    fn end(&self) -> f64 {
        self.states.last().map_or(0.0, |s| s.0)
    }

    fn at(&self, time: f64) -> Vec<f64> {
        let next = self.states.partition_point(|s| s.0 <= time);
        let last = self.states.len() - 1;
        if next == 0 || next > last {
            return self.states[next.min(last)].1.clone();
        }
        let ((t0, a), (t1, b)) = (&self.states[next - 1], &self.states[next]);
        let share = (time - t0) / (t1 - t0);
        let each = a.iter().zip(b);
        each.map(|(a, b)| a + share * (b - a)).collect()
    }
}

impl Case {
    fn new(record: PlanRecord) -> Result<Self, String> {
        let goals = record.goal_states();
        let known = record.why.clone().filter(|why| !why.problems.is_empty());
        let (why, path) = match known {
            Some(why) => (Some(why), None),
            None => match record.plan() {
                Ok((path, _)) => (None, Some(Path::new(path))),
                Err(_) => {
                    let asked = record.clone().explained().map_err(|e| e.to_string())?;
                    (asked.why, None)
                }
            },
        };
        Ok(Self {
            bodies: view::Bodies::new(&record.scene),
            goals,
            why,
            path,
            record,
        })
    }

    /// Which state shows best what is wrong.
    fn first_view(&self) -> Show {
        let problem = self.why.as_ref().and_then(|w| w.problems.first());
        match problem.map(|p| &p.reason) {
            Some(
                Reason::StartBeyondLimits(_) | Reason::StartTouches(_) | Reason::AlwaysTouch(_),
            ) => Show::Start,
            None if self.path.is_some() => Show::Path,
            _ => Show::Goal(0),
        }
    }

    fn state(&self, show: Show, clock: f64) -> Vec<f64> {
        match (show, &self.path) {
            (Show::Goal(k), _) => self.goals[k].clone(),
            (Show::Path, Some(path)) => path.at(clock),
            _ => self.record.start.clone(),
        }
    }
}

/// Which state of the arm is shown.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Show {
    Start,
    Goal(usize),
    Path,
}

/// What to look into next, after the page has said so.
struct Next {
    record: Result<PlanRecord, String>,
    waited: bool,
}

pub struct PlanReplayDemo {
    sample: Option<Sample>,
    /// What this plan is.
    title: String,
    case: Option<Case>,
    next: Option<Next>,
    /// The plan that failed, while one with a suggestion is shown.
    failed: Option<(String, PlanRecord)>,
    error: Option<String>,
    show: Show,
    playing: bool,
    /// Time on the path \[s\].
    clock: f64,
    view: view::View,
    #[cfg(target_arch = "wasm32")]
    picker: files::Picker,
    /// Centres of widgets, for tests in the browser.
    places: Vec<(String, egui::Pos2)>,
}

impl Default for PlanReplayDemo {
    fn default() -> Self {
        Self {
            sample: Some(Sample::Table),
            title: Sample::Table.label().to_owned(),
            case: None,
            next: None,
            failed: None,
            error: None,
            show: Show::Start,
            playing: false,
            clock: 0.0,
            view: view::View::default(),
            #[cfg(target_arch = "wasm32")]
            picker: files::Picker::default(),
            places: vec![],
        }
    }
}

impl PlanReplayDemo {
    pub fn share_query(&self) -> String {
        // A file is not shared: only its owner has it.
        let sample = self.sample.unwrap_or(Sample::Table).slug();
        format!("tab=plan&plan_sample={sample}")
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let sample = crate::share::value(query, "plan_sample").and_then(Sample::from_slug);
        if let Some(sample) = sample {
            self.choose(sample);
        }
    }

    /// It is made when it is first looked at.
    fn choose(&mut self, sample: Sample) {
        self.sample = Some(sample);
        self.title = sample.label().to_owned();
        (self.case, self.next, self.failed, self.error) = (None, None, None, None);
        self.view = view::View::default();
    }

    /// Look into this plan as soon as the page has said so.
    fn begin(&mut self, title: String, record: PlanRecord) {
        self.title = title;
        self.error = None;
        self.next = Some(Next {
            record: Ok(record),
            waited: false,
        });
    }

    /// Show a file, or say what is wrong with it.
    pub fn open(&mut self, file: Opened) {
        let opened = file.and_then(|(name, bytes)| match PlanRecord::read(&bytes[..]) {
            Ok(record) => Ok((name, record)),
            Err(e) => Err(format!("{name}: {e}")),
        });
        match opened {
            Ok((name, record)) => {
                (self.sample, self.failed) = (None, None);
                self.view = view::View::default();
                self.begin(name, record);
            }
            Err(e) => self.error = Some(e),
        }
    }

    /// The file that was chosen, if one was.
    #[cfg(target_arch = "wasm32")]
    pub fn picked(&mut self) -> Option<Opened> {
        self.picker.take()
    }

    /// Plan with a suggestion followed.
    fn attempt(&mut self, problem: usize, fix: usize) {
        let Some(case) = &self.case else { return };
        let Some(why) = &case.why else { return };
        match case.record.fixed(why, problem, fix) {
            Ok(fixed) => {
                let mut record = case.record.clone();
                record.why = Some(why.clone());
                self.failed = Some((self.title.clone(), record));
                self.begin(format!("{} (fixed)", self.title), fixed);
            }
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    fn work(&mut self, ctx: &egui::Context) {
        if let (None, None, None, Some(sample)) = (&self.case, &self.next, &self.error, self.sample)
        {
            let record = sample.record().map_err(|e| e.to_string());
            let waited = false;
            self.next = Some(Next { record, waited });
        }
        match &mut self.next {
            Some(next) if !next.waited => {
                next.waited = true;
                ctx.request_repaint();
            }
            Some(_) => {
                let next = self.next.take();
                match next.and_then(|n| n.record.and_then(Case::new).into()) {
                    Some(Ok(case)) => {
                        self.show = case.first_view();
                        (self.clock, self.playing) = (0.0, self.show == Show::Path);
                        self.case = Some(case);
                    }
                    Some(Err(e)) => self.error = Some(e),
                    None => {}
                }
            }
            None => {}
        }
        let end = self.case.as_ref().and_then(|c| c.path.as_ref());
        if let (true, Some(end)) = (self.playing, end.map(Path::end)) {
            let dt = f64::from(ctx.input(|i| i.stable_dt).min(0.1));
            self.clock = (self.clock + dt).min(end);
            self.playing = self.clock < end;
            ctx.request_repaint();
        }
    }

    fn place(&mut self, name: impl Into<String>, response: &egui::Response) {
        self.places.push((name.into(), response.rect.center()));
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        crate::ui_kit::section(ui, "YOUR PLAN");
        #[cfg(target_arch = "wasm32")]
        {
            let open = ui.button("Open a recorded plan");
            self.place("open", &open);
            if open.clicked() {
                self.picker.show(ctx);
            }
            crate::ui_kit::hint(
                ui,
                "Or drop a .rrarm file anywhere here. It stays on your computer.",
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            crate::ui_kit::hint(ui, "Drop a .rrarm file here, or name it when starting.");
        }
        if let Some(error) = &self.error {
            ui.colored_label(view::WRONG, error);
        }

        crate::ui_kit::section(ui, "PLANS THAT FAIL");
        ui.horizontal_wrapped(|ui| {
            for sample in Sample::ALL {
                let chosen = self.sample == Some(sample);
                let chip = ui.selectable_label(chosen, sample.label());
                self.place(sample.slug(), &chip);
                if chip.clicked() {
                    self.choose(sample);
                }
            }
        });
        self.why(ui);
        self.joints(ui);
        crate::ui_kit::hint(
            ui,
            "Drag to turn, right-drag to move, scroll to zoom, double-click to see all.",
        );
        crate::ui_kit::how_it_works(
            ui,
            "plan_how",
            "A PlanRecord writes down the robot with its shapes, the scene, the start, the goal and the planner's settings, so neither the robot description nor its meshes are needed here. The same Rust planner runs in this page. Every suggestion was tried when the reasons were looked for: with it there is a path. Try it plans again with that one, and the first one for anything else that is wrong.",
        );
    }

    fn why(&mut self, ui: &mut egui::Ui) {
        crate::ui_kit::section(ui, "WHY THERE IS NO PATH");
        if self.next.is_some() {
            crate::ui_kit::hint(ui, "Looking into it…");
            return;
        }
        let Some(case) = &self.case else { return };
        let Some(why) = case.why.clone() else {
            crate::ui_kit::hint(ui, "There is one: see it move.");
            if let Some((title, record)) = self.failed.clone() {
                let back = ui.button("↺ Back to the failure");
                self.place("back", &back);
                if back.clicked() {
                    self.failed = None;
                    self.begin(title, record);
                }
            }
            return;
        };
        let mut chosen = None;
        let mut n = 0;
        for (k, problem) in why.problems.iter().enumerate() {
            ui.label(egui::RichText::new(problem.reason.to_string()).color(view::WRONG));
            for (m, fix) in problem.fixes.iter().enumerate() {
                ui.label(format!("• {fix}"));
                let button = ui.button("▶ Try it");
                self.place(format!("try{n}"), &button);
                n += 1;
                if button.clicked() {
                    chosen = Some((k, m));
                }
            }
            if problem.fixes.is_empty() {
                crate::ui_kit::hint(ui, "Nothing that was tried helped.");
            }
        }
        if let Some((problem, fix)) = chosen {
            self.attempt(problem, fix);
        }
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.work(ctx);
        self.draw(ui);
        self.publish();
        self.places.clear();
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
            let _ = canvas.set_attribute(&format!("data-plan-{name}"), &value);
        };
        set("title", self.title.clone());
        set("error", self.error.clone().unwrap_or_default());
        set("working", u8::from(self.next.is_some()).to_string());
        set("playing", u8::from(self.playing).to_string());
        let show = match self.show {
            Show::Start => "start",
            Show::Goal(_) => "goal",
            Show::Path => "path",
        };
        set("show", show.into());
        set("yaw", self.view.yaw().to_string());
        let places = self.places.iter();
        let places: Vec<String> = places
            .map(|(name, p)| format!("\"{name}\":[{},{}]", p.x, p.y))
            .collect();
        set("actions", format!("{{{}}}", places.join(",")));
        let Some(case) = &self.case else { return };
        let why = case.why.as_ref().map(ToString::to_string);
        set("why", why.unwrap_or_default());
        let states = case.path.as_ref().map_or(0, |p| p.states.len());
        set("waypoints", states.to_string());
        let q = case.state(self.show, self.clock);
        set("touching", view::touching(case, &q).join("; "));
    }
}

/// Where the goal is, if it is one of the tool.
fn goal_pose(record: &PlanRecord) -> Option<&nalgebra::Isometry3<f64>> {
    match &record.goal {
        RecordedGoal::Tool(pose) => Some(pose),
        RecordedGoal::Joints(_) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_fail_and_every_suggestion_helps() {
        for sample in Sample::ALL {
            let case = Case::new(sample.record().unwrap()).unwrap();
            let why = case.why.as_ref().expect("no path");
            let mut tried = 0;
            for (k, problem) in why.problems.iter().enumerate() {
                for n in 0..problem.fixes.len() {
                    let fixed = Case::new(case.record.fixed(why, k, n).unwrap()).unwrap();
                    let path = fixed.path.expect("a path");
                    assert!(path.end() > 0.0);
                    assert_eq!(path.at(0.0), path.states[0].1);
                    assert_eq!(path.at(1e9), path.states.last().unwrap().1);
                    tried += 1;
                }
            }
            assert!(tried > 0, "{sample:?}");
        }
    }

    #[test]
    fn shows_what_is_wrong() {
        let case = |s: Sample| Case::new(s.record().unwrap()).unwrap();
        let touches = |case: &Case| {
            let q = case.state(case.first_view(), 0.0);
            view::touching(case, &q).join(", ")
        };
        let table = case(Sample::Table);
        assert_eq!(table.first_view(), Show::Goal(0));
        assert!(touches(&table).contains("table"));
        assert_eq!(case(Sample::Limit).first_view(), Show::Start);
        assert!(!touches(&case(Sample::Floor)).is_empty());
        assert!(touches(&case(Sample::Far)).is_empty());
    }

    fn screen(demo: &mut PlanReplayDemo, frames: usize, size: [f32; 2]) {
        let ctx = egui::Context::default();
        crate::ui_kit::install_fonts(&ctx);
        for _ in 0..frames {
            let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, size.into());
            let input = egui::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            };
            let _ = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    demo.scene(ctx, ui);
                    demo.controls(ctx, ui);
                });
            });
        }
    }

    #[test]
    fn opens_plans_and_nothing_else() {
        let mut demo = PlanReplayDemo::default();
        let file = include_bytes!("../../../scripts/web_smoke/fixtures/goal_in_table.rrarm");
        assert!(is_plan(file));
        demo.open(Ok(("table.rrarm".into(), file.to_vec())));
        screen(&mut demo, 3, [900.0, 700.0]);
        assert_eq!((demo.error.as_ref(), demo.sample), (None, None));
        let case = demo.case.as_ref().unwrap();
        assert!(case.why.is_some() && case.path.is_none());
        demo.attempt(0, 0);
        screen(&mut demo, 3, [320.0, 740.0]);
        assert!(demo.case.as_ref().unwrap().path.is_some() && demo.playing);

        for bytes in [&b"hello, I am not a plan"[..], &file[..200], b""] {
            demo.open(Ok(("other".into(), bytes.to_vec())));
            assert!(demo.error.take().is_some());
            assert!(demo.case.is_some(), "the plan before stays");
        }
    }

    /// The file for the tests here and in the browser, after a change of the
    /// format: `cargo test -p rust_robotics_playground -- --ignored fixture`.
    #[test]
    #[ignore = "writes a file"]
    fn writes_the_plan_fixture() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scripts/web_smoke/fixtures/goal_in_table.rrarm"
        );
        let record = Sample::Table.record().unwrap().explained().unwrap();
        record.write(std::fs::File::create(path).unwrap()).unwrap();
    }

    /// Saves pictures to look at: `PICTURES=folder cargo test ... --ignored`.
    #[test]
    #[ignore = "writes files"]
    fn writes_pictures() {
        let folder = std::env::var("PICTURES").unwrap();
        for sample in Sample::ALL {
            let case = Case::new(sample.record().unwrap()).unwrap();
            let clock = web_time::Instant::now();
            let picture = view::picture_of(&case, case.first_view(), [900, 650]);
            println!("{sample:?} {:?}", clock.elapsed());
            let mut file = format!("P6 {} {} 255\n", picture.size[0], picture.size[1]).into_bytes();
            file.extend(picture.pixels.iter().flat_map(|p| [p.r(), p.g(), p.b()]));
            std::fs::write(format!("{folder}/{}.ppm", sample.slug()), file).unwrap();
        }
    }
}
