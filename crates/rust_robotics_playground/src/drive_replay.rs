//! Looks at a recorded drive again: map, scans, path and what the robot did,
//! back and forth in time, with the reasons why it got nowhere. Recordings come
//! from `rust_robotics::navigation::record`; some failures are made here.

mod timeline;
pub mod view;
mod world;

use rust_robotics::navigation::explain::Fix;

#[cfg(target_arch = "wasm32")]
use crate::files;
use crate::files::Opened;
pub use timeline::kind;
use timeline::Timeline;
pub use world::Case;
use world::Sample;

/// Time for going through a recording in each frame of the screen \[s\].
const WORK: f64 = 0.03;
pub const SPEEDS: [f64; 4] = [1.0, 2.0, 5.0, 10.0];

pub struct DriveReplayDemo {
    /// Where the first cell of the map is on the screen, and points per metre.
    corner: egui::Pos2,
    scale: f32,
    sample: Option<Sample>,
    /// What this drive is.
    title: String,
    timeline: Option<Timeline>,
    error: Option<String>,
    cursor: usize,
    playing: bool,
    speed: f64,
    /// Time in the drive, between frames too \[s\].
    clock: f64,
    /// Go here once it is known \[s\].
    seek: Option<f64>,
    show_scan: bool,
    show_path: bool,
    show_trail: bool,
    view: view::View,
    #[cfg(target_arch = "wasm32")]
    picker: files::Picker,
    /// Centres of widgets, for tests in the browser.
    places: Vec<(String, egui::Pos2)>,
}

impl Default for DriveReplayDemo {
    fn default() -> Self {
        Self {
            corner: egui::Pos2::ZERO,
            scale: 1.0,
            sample: Some(Sample::Door),
            title: Sample::Door.label().to_owned(),
            timeline: None,
            error: None,
            cursor: 0,
            playing: true,
            speed: 5.0,
            clock: 0.0,
            seek: None,
            show_scan: true,
            show_path: true,
            show_trail: true,
            view: view::View::default(),
            #[cfg(target_arch = "wasm32")]
            picker: files::Picker::default(),
            places: vec![],
        }
    }
}

/// Whether this is a recorded drive, of whatever version.
pub fn is_drive(file: &[u8]) -> bool {
    file.starts_with(b"RRNAV")
}

impl DriveReplayDemo {
    pub fn share_query(&self) -> String {
        // A file is not shared: only its owner has it.
        let sample = self.sample.unwrap_or(Sample::Door).slug();
        match &self.timeline {
            Some(t) if self.sample.is_some() && !self.playing => {
                let at = t.time(self.cursor);
                format!("tab=replay&replay_sample={sample}&replay_at={at:.2}")
            }
            _ => format!("tab=replay&replay_sample={sample}"),
        }
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let sample = crate::share::value(query, "replay_sample").and_then(Sample::from_slug);
        if let Some(sample) = sample {
            self.choose(sample);
            if let Some(at) = crate::share::bounded_f32(query, "replay_at", 0.0, 3600.0) {
                self.seek = Some(f64::from(at));
                self.playing = false;
            }
        }
    }

    fn choose(&mut self, sample: Sample) {
        self.begin(Some(sample), sample.label().to_owned(), None);
    }

    /// Start with another drive; none is made when it is first looked at.
    fn begin(&mut self, sample: Option<Sample>, title: String, timeline: Option<Timeline>) {
        self.sample = sample;
        self.title = title;
        self.timeline = timeline;
        self.error = None;
        (self.cursor, self.clock, self.seek) = (0, 0.0, None);
        self.playing = true;
        self.view = view::View::default();
    }

    /// Show a file, or say what is wrong with it.
    pub fn open(&mut self, file: Opened) {
        let opened = file.and_then(|(name, bytes)| match Timeline::open(bytes) {
            Ok(timeline) => Ok((name, timeline)),
            Err(e) => Err(format!("{name}: {e}")),
        });
        match opened {
            Ok((name, timeline)) => self.begin(None, name, Some(timeline)),
            Err(e) => {
                self.error = Some(e);
                self.playing = false;
            }
        }
    }

    /// The file that was chosen, if one was.
    #[cfg(target_arch = "wasm32")]
    pub fn picked(&mut self) -> Option<Opened> {
        self.picker.take()
    }

    /// Drive here, for others that show drives.
    pub fn drive(&mut self, title: String, case: Case) -> Result<(), String> {
        let timeline = Timeline::made(case).map_err(|e| e.to_string())?;
        self.begin(None, title, Some(timeline));
        Ok(())
    }

    /// How the drive ends.
    #[cfg(test)]
    pub fn run(&mut self) -> &'static str {
        let timeline = self.timeline.as_mut().unwrap();
        while timeline.advance() {}
        kind(timeline.frames.last().unwrap().status)
    }

    /// Where on the map it was clicked in this frame.
    pub fn clicked(&self) -> Option<rust_robotics_core::Point2D> {
        self.view.clicked
    }

    fn attempt(&mut self, case: &Case, fix: &Fix) {
        let Some(changed) = case.with(fix) else {
            return;
        };
        let (sample, base) = (self.sample, self.title.clone());
        match Timeline::made(changed) {
            Ok(timeline) => {
                let title = match base.strip_suffix(" (fixed)") {
                    Some(_) => base,
                    None => format!("{base} (fixed)"),
                };
                self.begin(sample, title, Some(timeline));
            }
            Err(e) => self.error = Some(e.to_string()),
        }
    }

    fn place(&mut self, name: impl Into<String>, response: &egui::Response) {
        self.places.push((name.into(), response.rect.center()));
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        crate::ui_kit::section(ui, "YOUR RECORDING");
        #[cfg(target_arch = "wasm32")]
        {
            let open = ui.button("Open a recording");
            self.place("open", &open);
            if open.clicked() {
                self.picker.show(ctx);
            }
            crate::ui_kit::hint(
                ui,
                "Or drop a .rrnav file anywhere here. It stays on your computer.",
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            crate::ui_kit::hint(ui, "Drop a .rrnav file here, or name it when starting.");
        }
        if let Some(error) = &self.error {
            ui.colored_label(view::WRONG, error);
        }

        crate::ui_kit::section(ui, "DRIVES THAT FAIL");
        ui.horizontal_wrapped(|ui| {
            for sample in Sample::ALL {
                let chip = ui.selectable_label(self.sample == Some(sample), sample.label());
                self.place(sample.slug(), &chip);
                if chip.clicked() {
                    self.choose(sample);
                }
            }
        });
        self.why(ui);

        crate::ui_kit::section(ui, "SHOW");
        self.show(ui);
        crate::ui_kit::hint(
            ui,
            "Scroll to zoom, drag to move the map, double-click to see all.",
        );
        crate::ui_kit::how_it_works(
            ui,
            "replay_how",
            "A Recorder stands in for the Navigator and writes down the map, scans, states and commands. Here the same Rust navigator gets them again, step by step, so it is in the same state as on the robot at every moment, and can be asked why it does not arrive. Suggestions about the map have been tried: with them there is a way. The drives above are made here, so you can try the suggestion.",
        );
    }

    /// What to draw.
    pub fn show(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.show_scan, "Scan");
            ui.checkbox(&mut self.show_path, "Path");
            ui.checkbox(&mut self.show_trail, "Trail");
        });
    }

    pub fn why(&mut self, ui: &mut egui::Ui) {
        crate::ui_kit::section(ui, "WHY IT DOES NOT ARRIVE");
        let Some(timeline) = &self.timeline else {
            return;
        };
        let answer = timeline
            .answer(self.cursor)
            .map(|(at, a)| (timeline.time(at), a.clone()));
        let case = timeline.case.clone();
        let status = timeline.frames.get(self.cursor).map(|f| kind(f.status));
        let Some((at, answer)) = answer else {
            let text = match status {
                Some("reached") => "It has arrived.",
                _ => "Nothing is known to be wrong up to here.",
            };
            crate::ui_kit::hint(ui, text);
            return;
        };
        ui.label(egui::RichText::new(format!("Asked at {at:.1} s:")).weak());
        let mut chosen = None;
        let mut n = 0;
        for problem in &answer.problems {
            ui.label(egui::RichText::new(problem.reason.to_string()).color(view::WRONG));
            for fix in &problem.fixes {
                ui.label(format!("• {fix}"));
                if case.as_ref().is_some_and(|c| c.can_try(fix)) {
                    let button = ui.button("▶ Try it");
                    self.place(format!("try{n}"), &button);
                    n += 1;
                    if button.clicked() {
                        chosen = Some(fix.clone());
                    }
                }
            }
        }
        if let (Some(case), Some(fix)) = (case, chosen) {
            self.attempt(&case, &fix);
        }
    }

    /// Go through as much of the drive as there is time for, and on with the
    /// playback.
    fn work(&mut self, ctx: &egui::Context) {
        if self.timeline.is_none() {
            if let Some(sample) = self.sample {
                match Timeline::made(sample.case()) {
                    Ok(timeline) => self.timeline = Some(timeline),
                    Err(e) => self.error = Some(e.to_string()),
                }
            }
        }
        let Some(timeline) = &mut self.timeline else {
            return;
        };
        let start = web_time::Instant::now();
        while start.elapsed().as_secs_f64() < WORK && timeline.advance() {}
        if !timeline.complete() {
            ctx.request_repaint();
        }
        let last = timeline.frames.len().saturating_sub(1);
        if let Some(at) = self.seek {
            self.cursor = timeline.frame_at(at);
            self.clock = timeline.time(self.cursor);
            if timeline.complete() || self.cursor < last {
                self.seek = None;
            }
        }
        if self.playing {
            let dt = ctx.input(|i| i.stable_dt).min(0.1);
            let end = timeline.time(last);
            self.clock = (self.clock + f64::from(dt) * self.speed).min(end);
            self.cursor = timeline.frame_at(self.clock);
            self.playing = self.cursor < last || !timeline.complete();
            ctx.request_repaint();
        }
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.work(ctx);
        self.draw(ui);
        self.publish();
        self.places.clear();
    }

    /// The slider, and what goes with it.
    fn transport(&mut self, ui: &mut egui::Ui) {
        let Some(timeline) = &self.timeline else {
            return;
        };
        let last = timeline.frames.len().saturating_sub(1);
        let before = self.cursor;
        let was_playing = self.playing;
        crate::ui_kit::playback(ui, &mut self.playing, &mut self.cursor, last);
        if self.cursor != before || self.playing != was_playing {
            self.clock = timeline.time(self.cursor);
            self.seek = None;
        }
        let steps = [("|<", None), ("-1", Some(-1)), ("+1", Some(1))];
        let mut go = None;
        ui.horizontal_wrapped(|ui| {
            for (label, by) in steps {
                if ui.button(label).clicked() {
                    go = Some(match by {
                        None => 0,
                        Some(by) => self.cursor.saturating_add_signed(by).min(last),
                    });
                }
            }
            for speed in SPEEDS {
                ui.selectable_value(&mut self.speed, speed, format!("{speed}x"));
            }
        });
        if let Some(frame) = go {
            self.cursor = frame;
            self.clock = timeline.time(frame);
            self.playing = false;
        }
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
            let _ = canvas.set_attribute(&format!("data-replay-{name}"), &value);
        };
        set("title", self.title.clone());
        set("error", self.error.clone().unwrap_or_default());
        set("playing", u8::from(self.playing).to_string());
        set("cursor", self.cursor.to_string());
        let places = self.places.iter();
        let places: Vec<String> = places
            .map(|(name, p)| format!("\"{name}\":[{},{}]", p.x, p.y))
            .collect();
        set("actions", format!("{{{}}}", places.join(",")));
        let Some(t) = &self.timeline else { return };
        set("complete", u8::from(t.complete()).to_string());
        set("frames", t.frames.len().to_string());
        set("differ", t.differ.to_string());
        // To find places of the map on the screen.
        let (at, scale) = (self.corner, self.scale);
        set("map", format!("[{},{},{scale}]", at.x, at.y));
        set("off", format!("[{},{}]", t.off.0, t.off.1));
        let status = t.frames.get(self.cursor).map_or("", |f| kind(f.status));
        set("status", status.into());
        let end = t.frames.last().map_or("", |f| kind(f.status));
        set("end", end.into());
        let why = t.answer(self.cursor);
        set("why", why.map_or(String::new(), |(_, a)| a.to_string()));
        let why = t.answer(usize::MAX);
        set(
            "last-why",
            why.map_or(String::new(), |(_, a)| a.to_string()),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(case: Case) -> Timeline {
        let mut timeline = Timeline::made(case).unwrap();
        while timeline.advance() {}
        timeline
    }

    fn end(timeline: &Timeline) -> &'static str {
        kind(timeline.frames.last().unwrap().status)
    }

    #[test]
    fn samples_fail_and_a_suggestion_helps() {
        for sample in Sample::ALL {
            let failed = run(sample.case());
            assert_ne!(end(&failed), "reached", "{sample:?}");
            let (_, why) = failed.answer(usize::MAX).unwrap();
            let fixes = why.problems.iter().flat_map(|p| &p.fixes);
            let mut cases = fixes.filter_map(|f| sample.case().with(f));
            let fixed = run(cases.next().expect("something to try"));
            assert_eq!(end(&fixed), "reached", "{sample:?}");
            assert!(fixed.answer(usize::MAX).is_none());
        }
    }

    #[test]
    fn goes_back_to_any_moment() {
        let t = run(Sample::Door.case());
        assert!(t.frames.len() > 100 && t.differ == 0);
        for k in [0, 1, 57, t.frames.len() - 1] {
            assert_eq!(t.frame_at(t.time(k)), k);
        }
        assert_eq!(t.frame_at(1e9), t.frames.len() - 1);
        assert!(t.answer(0).is_none(), "nothing is wrong at the start");
        let frame = &t.frames[57];
        assert!(!t.paths[frame.path].is_empty() && !t.scans[frame.scan].is_empty());
    }

    #[test]
    fn opens_recordings_and_nothing_else() {
        let mut demo = DriveReplayDemo::default();
        let file = include_bytes!("../../../scripts/web_smoke/fixtures/box_in_door.rrnav");
        demo.open(Ok(("box.rrnav".into(), file.to_vec())));
        assert_eq!((demo.error.as_ref(), demo.sample), (None, None));
        let t = demo.timeline.as_mut().unwrap();
        while t.advance() {}
        assert_eq!(end(t), "gave up");
        assert!(t.answer(usize::MAX).is_some());

        demo.open(Ok((
            "notes.txt".into(),
            b"hello, I am not a drive".to_vec(),
        )));
        assert!(demo.error.is_some());
        assert!(demo.timeline.is_some(), "the drive before stays");
        demo.open(Ok(("empty".into(), vec![])));
        assert!(demo.error.is_some());
    }

    /// The file for the tests here and in the browser, after a change of the
    /// format: `cargo test -p rust_robotics_playground -- --ignored fixture`.
    #[test]
    #[ignore = "writes a file"]
    fn writes_the_fixture() {
        use rust_robotics::control::recovery::RecoverySequence;
        use rust_robotics::navigation::{record::Recorder, NavigatorConfig};
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scripts/web_smoke/fixtures/box_in_door.rrnav"
        );
        let mut config = NavigatorConfig {
            progress_time: 3.0,
            ..NavigatorConfig::default()
        };
        let first = config.recovery.actions()[0];
        config.recovery = RecoverySequence::new(vec![first], 1).unwrap();
        let mut world = world::World::with(Sample::Door.case(), 60, |map| {
            let file = std::fs::File::create(path)?;
            Recorder::new(config, map, Box::new(file) as Box<dyn std::io::Write>)
        })
        .unwrap();
        while world.step().is_some() {}
        assert_eq!(kind(world.navigator.status()), "gave up");
        assert!(world.navigator.error().is_none());
    }

    /// Whatever a file holds, the page must live on.
    #[test]
    fn broken_recordings_do_no_harm() {
        let file = include_bytes!("../../../scripts/web_smoke/fixtures/box_in_door.rrnav");
        for k in 0..400 {
            let mut bytes = file.to_vec();
            let at = 8 + (k * 7919) % if k % 2 == 0 { 1000 } else { bytes.len() - 8 };
            bytes[at] ^= 1 << (k % 8);
            if let Ok(mut t) = Timeline::open(bytes) {
                for _ in 0..20 {
                    t.advance();
                }
            }
        }
    }
}
