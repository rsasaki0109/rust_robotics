//! Looks at a recorded plan of an arm again: how it stands at the start and at
//! the goal, what touches there, and why no path was found. The same for tasks
//! of many steps, at the step that fails. Records come from
//! `rust_robotics::manipulation::record`; some failures are made here.

pub mod case;
pub mod raster;
mod sample;
pub mod solid;
pub mod view;

#[cfg(target_arch = "wasm32")]
use crate::files;
use crate::files::Opened;
use case::{Attempt, Case, Path, Record};
use rust_robotics::manipulation::PlanRecord;
use sample::Sample;

/// Whether this is a recorded plan or task, of whatever version.
pub fn is_plan(file: &[u8]) -> bool {
    Record::is_one(file)
}

/// Which state of the arm is shown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Show {
    Start,
    Goal(usize),
    Path,
}

/// What to look into next, after the page has said so.
struct Next {
    record: Result<Record, String>,
    waited: bool,
}

pub struct PlanReplayDemo {
    sample: Option<Sample>,
    /// What this plan is.
    title: String,
    pub case: Option<Case>,
    /// Why there is no case, if it is not an error.
    waiting: &'static str,
    next: Option<Next>,
    /// The plan that failed, while one with a suggestion is shown.
    failed: Option<(String, Record)>,
    error: Option<String>,
    pub show: Show,
    pub playing: bool,
    /// Time on the path \[s\].
    clock: f64,
    pub view: view::View,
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
            waiting: "Looking for the reasons…",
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
    /// Without a plan, for another tab that has some to show.
    pub fn empty() -> Self {
        Self {
            sample: None,
            ..Default::default()
        }
    }

    /// Nothing to see for now.
    pub fn clear(&mut self, title: String, waiting: &'static str) {
        self.wait(waiting);
        self.title = title;
        self.view.reset();
    }

    pub fn wait(&mut self, waiting: &'static str) {
        self.waiting = waiting;
        (self.case, self.next, self.failed, self.error) = (None, None, None, None);
    }

    /// Whether a plan is being made.
    pub fn is_busy(&self) -> bool {
        self.next.is_some()
    }

    /// Whether the plan failed, or did before a suggestion was followed.
    pub fn has_reasons(&self) -> bool {
        self.failed.is_some() || self.case.as_ref().is_some_and(Case::fails)
    }

    /// The state that is shown.
    pub fn still(&self) -> Option<case::Still> {
        let case = self.case.as_ref()?;
        Some(case.state(self.show, self.clock))
    }

    /// Plans and shows how that goes.
    pub fn start(&mut self, title: String, record: PlanRecord) {
        self.failed = None;
        self.begin(title, Record::Plan(record));
    }

    /// Shows what comes before a plan.
    pub fn preview(&mut self, case: Case) {
        (self.next, self.failed, self.error) = (None, None, None);
        (self.show, self.playing) = (Show::Goal(0), false);
        self.case = Some(case);
    }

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
    fn begin(&mut self, title: String, record: Record) {
        self.title = title;
        self.error = None;
        self.next = Some(Next {
            record: Ok(record),
            waited: false,
        });
    }

    /// Show a file, or say what is wrong with it.
    pub fn open(&mut self, file: Opened) {
        let opened = file.and_then(|(name, bytes)| match Record::read(&bytes) {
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
    fn attempt(&mut self, attempt: Attempt) {
        let Some(case) = &self.case else { return };
        match case.followed(attempt) {
            Ok(fixed) => {
                self.failed = Some((self.title.clone(), case.explained()));
                self.begin(format!("{} (fixed)", self.title), fixed);
            }
            Err(e) => self.error = Some(e),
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
                match next.map(|n| {
                    let before = self.case.as_ref();
                    n.record.and_then(|record| Case::after(record, before))
                }) {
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

    pub fn place(&mut self, name: impl Into<String>, response: &egui::Response) {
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
                "Or drop a .rrarm or .rrtask file anywhere here. It stays on your computer.",
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            crate::ui_kit::hint(
                ui,
                "Drop a .rrarm or .rrtask file here, or name it when starting.",
            );
        }
        if let Some(error) = &self.error {
            ui.colored_label(view::WRONG, error);
        }

        self.why(ui);
        for (title, samples) in [
            ("PLANS THAT FAIL", &Sample::PLANS[..]),
            ("TASKS THAT FAIL", &Sample::TASKS[..]),
        ] {
            crate::ui_kit::section(ui, title);
            ui.horizontal_wrapped(|ui| {
                for &sample in samples {
                    let chosen = self.sample == Some(sample);
                    let chip = ui.selectable_label(chosen, sample.label());
                    self.place(sample.slug(), &chip);
                    if chip.clicked() {
                        self.choose(sample);
                    }
                }
            });
        }
        self.joints(ui);
        crate::ui_kit::hint(
            ui,
            "Drag to turn, right-drag to move, scroll to zoom, double-click to see all.",
        );
        crate::ui_kit::how_it_works(
            ui,
            "plan_how",
            "A PlanRecord writes down the robot with its shapes, the scene, the start, the goal and the planner's settings, so neither the robot description nor its meshes are needed here. A TaskRecord does the same for picking, carrying and placing, step by step. The same Rust planner runs in this page. Every suggestion was tried when the reasons were looked for: with it there is a path. Try it plans again with that one, and the first one for anything else that is wrong.",
        );
    }

    pub fn why(&mut self, ui: &mut egui::Ui) {
        crate::ui_kit::section(ui, "WHY IT FAILS");
        if self.next.is_some() {
            crate::ui_kit::hint(ui, "Looking into it…");
            return;
        }
        let Some(case) = &self.case else { return };
        if !case.fails() {
            crate::ui_kit::hint(ui, "It does not: see it move.");
            if let Some((title, record)) = self.failed.clone() {
                let back = ui.button("↺ Back to the failure");
                self.place("back", &back);
                if back.clicked() {
                    self.failed = None;
                    self.begin(title, record);
                }
            }
            return;
        }
        let mut chosen = None;
        let mut n = 0;
        for trouble in case.troubles() {
            ui.label(egui::RichText::new(&trouble.text).color(view::WRONG));
            for (fix, attempt) in &trouble.fixes {
                ui.label(format!("• {fix}"));
                let Some(attempt) = attempt else { continue };
                let button = ui.button("▶ Try it");
                self.place(format!("try{n}"), &button);
                n += 1;
                if button.clicked() {
                    chosen = Some(*attempt);
                }
            }
            if trouble.fixes.is_empty() {
                crate::ui_kit::hint(ui, "Nothing that was tried helped.");
            }
        }
        if let Some(attempt) = chosen {
            self.attempt(attempt);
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
        set("why", case.text());
        let states = case.path.as_ref().map_or(0, |p| p.states.len());
        set("waypoints", states.to_string());
        let still = case.state(self.show, self.clock);
        set("touching", view::touching(case, &still).join("; "));
        set("state", still.text);
        set("clock", self.clock.to_string());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_fail_and_every_suggestion_helps() {
        for sample in Sample::PLANS.iter().chain(&Sample::TASKS) {
            let case = Case::new(sample.record().unwrap()).unwrap();
            assert!(case.fails() && case.path.is_none());
            let mut tried = 0;
            for (fix, attempt) in case.troubles().iter().flat_map(|t| &t.fixes) {
                let Some(attempt) = attempt else { continue };
                let fixed = Case::new(case.followed(*attempt).unwrap()).unwrap();
                let path = fixed.path.unwrap_or_else(|| panic!("{sample:?}: {fix}"));
                assert!(path.end() > 0.0);
                assert_eq!(path.at(0.0).1, path.states[0].2);
                assert_eq!(path.at(1e9).1, path.states.last().unwrap().2);
                tried += 1;
            }
            assert!(tried > 0, "{sample:?}");
        }
    }

    #[test]
    fn a_task_is_shown_from_begin_to_end() {
        let case = Case::new(Sample::Closed.record().unwrap()).unwrap();
        let fixed = case.followed(Attempt::Fix(0, 0)).unwrap();
        let case = Case::new(fixed).unwrap();
        let end = case.path.as_ref().unwrap().end();
        let part = |time: f64| {
            let still = case.state(Show::Path, time);
            let scene = &case.stages[still.stage].scene;
            let held = scene.held_objects(&still.q);
            let is_held = held.iter().any(|o| o.name == "part");
            let all = held.iter().chain(scene.objects());
            let part = all.into_iter().find(|o| o.name == "part").unwrap();
            (is_held, part.pose.translation.vector)
        };
        let (first, last) = (part(0.0), part(end));
        assert!(!first.0 && !last.0);
        assert!((last.1 - first.1).norm() > 0.5, "it is somewhere else");
        // It never jumps, and is in the hand on the way.
        let steps = (end / 0.01) as usize;
        let way: Vec<_> = (0..=steps).map(|k| part(k as f64 * 0.01)).collect();
        assert!(way.iter().any(|p| p.0));
        for w in way.windows(2) {
            let by = (w[0].1 - w[1].1).norm();
            assert!(by < 0.05 && (w[0].0 || w[1].0 || by == 0.0), "{by}");
        }
        let text = case.state(Show::Path, end).text;
        assert!(text.starts_with("step 8 of 8, move to a state"), "{text}");
    }

    #[test]
    fn shows_what_is_wrong() {
        let case = |s: Sample| Case::new(s.record().unwrap()).unwrap();
        let touches = |case: &Case| {
            let still = case.state(case.first_view(), 0.0);
            view::touching(case, &still).join(", ")
        };
        let table = case(Sample::Table);
        assert_eq!(table.first_view(), Show::Goal(0));
        assert!(touches(&table).contains("table"));
        assert_eq!(case(Sample::Limit).first_view(), Show::Start);
        assert!(!touches(&case(Sample::Floor)).is_empty());
        assert!(touches(&case(Sample::Far)).is_empty());
        assert_eq!(touches(&case(Sample::Taken)), "part touches other");
        assert_eq!(touches(&case(Sample::Shelf)), "part touches shelf");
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
        assert!(case.fails() && case.path.is_none());
        demo.attempt(Attempt::Fix(0, 0));
        screen(&mut demo, 3, [320.0, 740.0]);
        assert!(demo.case.as_ref().unwrap().path.is_some() && demo.playing);

        let file = include_bytes!("../../../scripts/web_smoke/fixtures/place_taken.rrtask");
        assert!(is_plan(file));
        demo.open(Ok(("taken.rrtask".into(), file.to_vec())));
        screen(&mut demo, 3, [900.0, 700.0]);
        let case = demo.case.as_ref().unwrap();
        assert!(demo.error.is_none() && case.is_task() && case.fails());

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
    fn writes_the_plan_fixtures() {
        let folder = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scripts/web_smoke/fixtures"
        );
        for (sample, name) in [
            (Sample::Table, "goal_in_table.rrarm"),
            (Sample::Taken, "place_taken.rrtask"),
        ] {
            let case = Case::new(sample.record().unwrap()).unwrap();
            let file = std::fs::File::create(format!("{folder}/{name}")).unwrap();
            match case.explained() {
                Record::Plan(record) => record.write(file).unwrap(),
                Record::Task(record) => record.write(file).unwrap(),
            }
        }
    }

    /// Saves pictures to look at: `PICTURES=folder cargo test ... --ignored`.
    #[test]
    #[ignore = "writes files"]
    fn writes_pictures() {
        let folder = std::env::var("PICTURES").unwrap();
        for sample in Sample::PLANS.iter().chain(&Sample::TASKS) {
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
