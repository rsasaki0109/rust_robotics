//! A 3D map from the visitor: where the robot can drive in it, the way between two
//! places, and what is in it where there is none.

mod map;
mod recorded;
mod view;

#[path = "../../rust_robotics/examples/support/building.rs"]
#[allow(dead_code)]
pub(crate) mod building;

use egui::Color32;
use rust_robotics::navigation::terrain::record::is_terrain;
use rust_robotics::navigation::terrain::{Limit, MapFault, NoWay, Shortfall, SurfaceConfig};
use rust_robotics::navigation::NavigationStatus;
use rust_robotics_core::Point3D;

use crate::drive_replay::view::{BETTER, WRONG};
use crate::drive_replay::{kind, SPEEDS};
use crate::files::{self, Opened};
use crate::share;
use crate::ui_kit;
use map::{Cloud, Map};
use recorded::Recorded;
use view::View;

/// The limits are tried while a slider moves if that takes less than this \[s\].
const QUICK: f64 = 0.12;
/// Time for going through a recording in each frame of the screen \[s\].
const GOING: f64 = 0.03;
/// Sides of a cell \[m\].
const CELLS: [f64; 5] = [0.05, 0.1, 0.2, 0.3, 0.5];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sample {
    Storeys,
    Sign,
    /// A recorded drive.
    Drive,
}

impl Sample {
    const ALL: [Self; 3] = [Self::Storeys, Self::Sign, Self::Drive];

    fn label(self) -> &'static str {
        match self {
            Self::Storeys => "Two storeys",
            Self::Sign => "With low signs",
            Self::Drive => "A drive that failed",
        }
    }

    fn slug(self) -> &'static str {
        match self {
            Self::Storeys => "storeys",
            Self::Sign => "signs",
            Self::Drive => "drive",
        }
    }

    fn points(self) -> Vec<Point3D> {
        let mut solids = building::building();
        if self == Self::Sign {
            // Over both ramps, 0.6 m up.
            let x = building::EDGE + 7.0;
            let z = building::ground(x, 2.0, 9.0) + 0.6;
            solids.push(building::Solid::block(
                [x, 0.0, z],
                [x + 0.1, 12.0, z + 0.4],
            ));
        }
        building::survey(&solids, 120)
    }
}

/// A robot to begin with.
struct Robot(&'static str, &'static str, [f64; 4]);

/// Radius and height \[m\], slope \[degrees\] and step \[m\].
const ROBOTS: [Robot; 3] = [
    Robot("Small", "small", [0.22, 0.5, 15.0, 0.04]),
    Robot("Tall", "tall", [0.3, 1.4, 8.0, 0.03]),
    Robot("Off-road", "offroad", [0.4, 0.8, 25.0, 0.12]),
];

/// What takes so long that the page says so before.
#[derive(Debug, Clone, PartialEq)]
enum Work {
    Sample(Sample),
    /// From the points: another file or size of the cells.
    Cells(Option<f64>),
    Limits,
    Why,
    /// From the bytes of a file.
    Recording,
    /// Why the recorded robot gave up.
    Ask,
}

impl Work {
    fn says(&self) -> &'static str {
        match self {
            Self::Sample(Sample::Drive) => "Driving through the building…",
            Self::Recording => "Reading the ground in the recording…",
            Self::Ask => "Finding out why it gave up…",
            Self::Sample(_) => "Walking through the building with a scanner…",
            Self::Cells(_) => "Looking for the ground…",
            Self::Limits => "Trying these limits…",
            Self::Why => "Finding out what is in the way…",
        }
    }
}

pub struct YourMapDemo {
    title: String,
    sample: Option<Sample>,
    cloud: Option<Cloud>,
    /// The file has y upwards, as many scans with phones.
    y_up: bool,
    file: Option<Vec<Point3D>>,
    recording: Vec<u8>,
    drive: Option<Recorded>,
    /// The picture stays with the robot.
    along_with: bool,
    map: Option<Map>,
    limits: SurfaceConfig,
    start: Option<Point3D>,
    goal: Option<Point3D>,
    /// The next click is for the start.
    for_start: bool,
    why: Vec<NoWay>,
    /// What the map may have to do with it.
    faults: Vec<MapFault>,
    /// It is looked for once all is still.
    asks_why: bool,
    work: Option<Work>,
    /// The page has said so.
    said: bool,
    error: Option<String>,
    /// How far along the way \[m\].
    along: f64,
    playing: bool,
    view: View,
    #[cfg(target_arch = "wasm32")]
    picker: files::Picker,
    /// Centres of widgets, for tests in the browser.
    places: Vec<(String, egui::Pos2)>,
}

impl Default for YourMapDemo {
    fn default() -> Self {
        Self {
            title: String::new(),
            sample: None,
            cloud: None,
            y_up: false,
            file: None,
            recording: vec![],
            drive: None,
            along_with: false,
            map: None,
            limits: SurfaceConfig::default(),
            start: None,
            goal: None,
            for_start: false,
            why: vec![],
            faults: vec![],
            asks_why: false,
            // Only once somebody looks.
            work: Some(Work::Sample(Sample::Storeys)),
            said: false,
            error: None,
            along: 0.0,
            playing: false,
            view: View::default(),
            #[cfg(target_arch = "wasm32")]
            picker: files::Picker::default(),
            places: vec![],
        }
    }
}

/// Whether a file is shown here: points, or a drive in 3D.
pub fn is_for_it(name: &str, bytes: &[u8]) -> bool {
    let end = files::ending(name);
    ["pcd", "ply", "las", "laz", "xyz", "pts"].contains(&&end[..]) || is_terrain(bytes)
}

impl YourMapDemo {
    pub fn share_query(&self) -> String {
        // A file is not shared: only its owner has it.
        let sample = self.sample.unwrap_or(Sample::Storeys).slug();
        let l = &self.limits;
        let mut query = format!(
            "tab=map3d&map3d_sample={sample}&map3d_radius={:.3}&map3d_height={:.2}&map3d_slope={:.1}&map3d_step={:.3}",
            l.robot_radius,
            l.robot_height,
            l.max_slope.to_degrees(),
            l.max_step
        );
        if self.sample.is_some() {
            for (name, p) in [("start", self.start), ("goal", self.goal)] {
                if let Some(p) = p {
                    query += &format!("&map3d_{name}={:.2},{:.2},{:.2}", p.x, p.y, p.z);
                }
            }
        }
        query
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let slug = share::value(query, "map3d_sample");
        let Some(sample) = Sample::ALL.into_iter().find(|s| Some(s.slug()) == slug) else {
            return;
        };
        self.work = Some(Work::Sample(sample));
        self.said = false;
        let l = &mut self.limits;
        for (name, value, low, high) in [
            ("map3d_radius", &mut l.robot_radius, 0.05, 1.0),
            ("map3d_height", &mut l.robot_height, 0.2, 3.0),
            ("map3d_step", &mut l.max_step, 0.0, 0.3),
        ] {
            if let Some(v) = share::bounded_f32(query, name, low, high) {
                *value = f64::from(v);
            }
        }
        if let Some(v) = share::bounded_f32(query, "map3d_slope", 1.0, 45.0) {
            l.max_slope = f64::from(v).to_radians();
        }
        l.max_step = l.max_step.min(0.8 * l.robot_height);
        let place = |name| {
            let numbers = share::value(query, name)?.split(',');
            let v: Vec<f64> = numbers.filter_map(|n| n.parse().ok()).collect();
            let v: [f64; 3] = v.try_into().ok()?;
            let fine = v.iter().all(|v| v.is_finite());
            fine.then(|| Point3D::new(v[0], v[1], v[2]))
        };
        self.start = place("map3d_start");
        self.goal = place("map3d_goal");
    }

    /// Shows the ground in a file with points.
    pub fn open(&mut self, file: Opened) {
        self.playing = false;
        if let Ok((name, bytes)) = &file {
            if is_terrain(bytes) {
                self.title.clone_from(name);
                self.recording.clone_from(bytes);
                return self.begin(Work::Recording);
            }
        }
        let read = file.and_then(|(name, bytes)| {
            let points = rust_robotics_core::point_cloud_file::read(&bytes);
            let points = points.map_err(|e| format!("{name}: {e}"))?;
            Ok((name, points))
        });
        match read {
            Ok((name, points)) => {
                self.title = name;
                self.sample = None;
                self.drive = None;
                self.y_up = false;
                self.file = Some(points);
                (self.start, self.goal) = (None, None);
                self.begin(Work::Cells(None));
            }
            Err(e) => self.error = Some(e),
        }
    }

    #[cfg(target_arch = "wasm32")]
    pub fn picked(&mut self) -> Option<Opened> {
        self.picker.take()
    }

    fn begin(&mut self, work: Work) {
        self.why.clear();
        self.faults.clear();
        self.work = Some(work);
        self.said = false;
    }

    /// Does what is to do, one frame after the page said so.
    fn go_on(&mut self, ctx: &egui::Context) {
        let Some(work) = self.work.clone() else {
            return;
        };
        ctx.request_repaint();
        if !self.said {
            self.said = true;
            return;
        }
        self.work = None;
        match work {
            Work::Sample(Sample::Drive) => {
                self.sample = Some(Sample::Drive);
                self.title = Sample::Drive.label().to_owned();
                let made = Recorded::made(Sample::Storeys.points());
                self.watch(made);
            }
            Work::Recording => {
                self.sample = None;
                let bytes = std::mem::take(&mut self.recording);
                self.watch(Recorded::open(bytes));
            }
            Work::Ask => {
                if let Some(drive) = &mut self.drive {
                    drive.ask();
                }
            }
            Work::Sample(sample) => {
                self.drive = None;
                self.sample = Some(sample);
                self.title = sample.label().to_owned();
                self.y_up = false;
                self.file = Some(sample.points());
                // From the hall to the storey above it.
                self.start.get_or_insert(Point3D::new(2.0, 4.0, 0.0));
                let above = Point3D::new(2.0, 6.0, building::STOREY);
                self.goal.get_or_insert(above);
                self.look(Some(0.1));
            }
            Work::Cells(cell) => self.look(cell),
            Work::Limits => {
                let limits = self.limits;
                if let Some(map) = &mut self.map {
                    self.error = map.limit(limits).err();
                }
                self.plan();
            }
            Work::Why => {
                if let (Some(map), Some(a), Some(b)) = (&self.map, self.start, self.goal) {
                    self.why = map.why(a, b);
                    self.faults = map.faults(a, b);
                }
            }
        }
    }

    /// Shows a drive.
    fn watch(&mut self, drive: Result<Recorded, String>) {
        self.y_up = false;
        self.file = None;
        (self.start, self.goal) = (None, None);
        match drive {
            Ok(drive) => {
                let (map, cloud) = Map::recorded(drive.map().clone());
                self.limits = *map.config();
                (self.map, self.cloud) = (Some(map), Some(cloud));
                (self.drive, self.error) = (Some(drive), None);
                self.view.reset();
                self.playing = true;
            }
            Err(e) => {
                (self.map, self.drive, self.playing) = (None, None, false);
                self.error = Some(format!("{}: {e}", self.title));
            }
        }
        self.why.clear();
        self.faults.clear();
        self.asks_why = false;
    }

    /// Looks at the map as it is for the robot where it is now.
    fn leave_drive(&mut self) {
        let Some(drive) = self.drive.take() else {
            return;
        };
        self.playing = false;
        if let Some(frame) = drive.frame() {
            self.start = Some(frame.state.position);
            self.goal = drive.goals[frame.goal];
        }
        self.plan();
    }

    /// Goes through as much of the drive as there is time for, and on with the
    /// playback.
    fn go_through(&mut self, ctx: &egui::Context) {
        let Some(drive) = &mut self.drive else { return };
        let begin = web_time::Instant::now();
        while begin.elapsed().as_secs_f64() < GOING && drive.advance() {}
        // What it could get to from where it began.
        if let (Some(map), Some(frame), None) = (&mut self.map, drive.frames.first(), self.start) {
            self.start = Some(frame.state.position);
            map.plan(frame.state.position, None);
            self.view.reset();
        }
        if drive.asks_why() && self.work.is_none() {
            self.work = Some(Work::Ask);
            self.said = false;
        }
        if !drive.complete() {
            ctx.request_repaint();
        }
        if self.playing {
            let dt = f64::from(ctx.input(|i| i.stable_dt)).min(0.1);
            self.playing = drive.play(dt);
            ctx.request_repaint();
        }
    }

    /// The drive: what the robot did, and why it gave up.
    fn driven(&mut self, ui: &mut egui::Ui) {
        let Some(mut drive) = self.drive.take() else {
            return;
        };
        ui_kit::section(ui, "THE DRIVE");
        let (before, was_playing) = (drive.cursor, self.playing);
        let last = drive.last();
        ui_kit::playback(ui, &mut self.playing, &mut drive.cursor, last);
        if drive.cursor != before || self.playing != was_playing {
            drive.clock = drive.time(drive.cursor);
        }
        ui.horizontal_wrapped(|ui| {
            for speed in SPEEDS {
                ui.selectable_value(&mut drive.speed, speed, format!("{speed}x"));
            }
            let with = ui.checkbox(&mut self.along_with, "Stay with it");
            self.places.push(("stay".into(), with.rect.center()));
        });
        if let Some(frame) = drive.frame() {
            let p = frame.state.position;
            let color = match frame.status {
                NavigationStatus::Reached => BETTER,
                NavigationStatus::Failed => WRONG,
                _ => ui.visuals().text_color(),
            };
            let status = sentence(kind(frame.status));
            ui.label(egui::RichText::new(status).color(color).strong());
            ui.label(format!(
                "{:.1} s, at ({:.2}, {:.2}, {:.2}). Speed {:.2} m/s, told {:.2} m/s and {:.2} rad/s",
                drive.time(drive.cursor),
                p.x,
                p.y,
                p.z,
                frame.state.linear,
                frame.sent.0,
                frame.sent.1
            ));
            if frame.detours > 0 {
                ui.label(format!(
                    "It took another way {} time(s), as the one before was shut.",
                    frame.detours
                ));
            }
        }
        let text = drive.answer().map(ToString::to_string);
        for line in text.iter().flat_map(|t| t.lines()) {
            match line.trim_start().strip_prefix("- ") {
                Some(fix) => ui.label(format!("• {fix}")),
                None => ui.label(egui::RichText::new(sentence(line)).color(WRONG)),
            };
        }
        if let Some(error) = &drive.error {
            ui.colored_label(WRONG, format!("The recording ends early: {error}"));
        }
        if self.sample.is_none() && drive.complete() {
            let text = match drive.differ {
                0 => "Done again here, all commands are those of the recording.".to_owned(),
                n => format!(
                    "Worked out again here, {n} of {} commands differ from the recorded ones, by up to {:.5} m/s and {:.5} rad/s, since this computer rounds differently. Poses, scans and what was sent are as recorded.",
                    drive.frames.len(),
                    drive.off.0,
                    drive.off.1
                ),
            };
            ui_kit::hint(ui, &text);
        }
        let leave = ui.button("Plan from here");
        self.places.push(("from-here".into(), leave.rect.center()));
        ui_kit::hint(
            ui,
            "Shows the ground for the robot where it is now, to try other limits, goals and cells. What stands in the way but is not on the map does not count there.",
        );
        self.drive = Some(drive);
        if leave.clicked() {
            self.leave_drive();
        }
    }

    /// Makes the map anew, with cells of this size or one that suits the points.
    fn look(&mut self, cell: Option<f64>) {
        if let Some(points) = &self.file {
            self.cloud = Some(Cloud::new(points, self.y_up));
        }
        let Some(cloud) = &self.cloud else { return };
        let cell = cell.unwrap_or_else(|| cloud.cell(&CELLS));
        match Map::new(cloud, self.limits, cell) {
            Ok(map) => {
                self.error = None;
                self.limits = *map.config();
                if self.start.is_none() {
                    let ends = map.somewhere();
                    (self.start, self.goal) = (ends.map(|e| e[0]), ends.map(|e| e[1]));
                }
                self.map = Some(map);
                self.view.reset();
                self.plan();
            }
            Err(e) => {
                self.map = None;
                self.error = Some(format!("{}: {e}", self.title));
            }
        }
    }

    fn plan(&mut self) {
        self.why.clear();
        self.faults.clear();
        (self.along, self.playing) = (0.0, false);
        let (Some(map), Some(start)) = (&mut self.map, self.start) else {
            return;
        };
        map.plan(start, self.goal);
        self.asks_why = self.goal.is_some() && map.way().is_none();
    }

    fn changed(&mut self, held: bool) {
        self.limits.max_step = self.limits.max_step.min(0.8 * self.limits.robot_height);
        let limits = self.limits;
        let Some(map) = &mut self.map else { return };
        if map.took() < QUICK {
            self.error = map.limit(limits).err();
            self.plan();
        } else if !held {
            self.begin(Work::Limits);
        }
    }

    fn place(&mut self, name: impl Into<String>, response: &egui::Response) {
        self.places.push((name.into(), response.rect.center()));
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        ui_kit::section(ui, "YOUR 3D MAP");
        #[cfg(target_arch = "wasm32")]
        {
            let open = ui.button("Open a PCD, PLY or LAS file, or a drive");
            self.place("open", &open);
            if open.clicked() {
                self.picker.show(ctx);
            }
            ui_kit::hint(
                ui,
                "Or drop it anywhere here. It stays on your computer: nothing is sent.",
            );
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = ctx;
            ui_kit::hint(
                ui,
                "Drop a PCD, PLY or LAS file or a recorded drive here, or name it when starting.",
            );
        }
        if let Some(error) = &self.error {
            ui.colored_label(WRONG, error);
        }
        ui.horizontal_wrapped(|ui| {
            for sample in Sample::ALL {
                let chip = ui.selectable_label(self.sample == Some(sample), sample.label());
                self.place(sample.slug(), &chip);
                if chip.clicked() {
                    (self.start, self.goal) = (None, None);
                    self.begin(Work::Sample(sample));
                }
            }
        });
        if self.map.is_none() {
            return;
        }
        if self.drive.is_some() {
            self.driven(ui);
        } else {
            self.ends(ui);
            self.answer(ui);
            self.robot(ui);
        }
        self.points(ui);
        ui_kit::how_it_works(
            ui,
            "map3d_how",
            "Each cell seen from above can have several grounds: the floor, a bridge over it, the next storey. Those that the wheels get to from one another are joined, and the way goes over them. Limits that would do were tried on the whole map. The robot is round here, and nothing is known about what the points do not show, such as glass, or a hole narrower than the gaps that are filled.",
        );
    }

    /// Which end the next click is for.
    fn ends(&mut self, ui: &mut egui::Ui) {
        ui_kit::section(ui, "FROM AND TO");
        ui_kit::hint(ui, "Click on the ground in the picture:");
        ui.horizontal(|ui| {
            let goal = ui.selectable_label(!self.for_start, "sets the goal");
            let start = ui.selectable_label(self.for_start, "sets the start");
            self.place("sets-goal", &goal);
            self.place("sets-start", &start);
            if goal.clicked() || start.clicked() {
                self.for_start = start.clicked();
            }
        });
    }

    /// The way, or what is in it.
    fn answer(&mut self, ui: &mut egui::Ui) {
        let Some(map) = &self.map else { return };
        if let Some(way) = map.way() {
            ui.colored_label(BETTER, way.says());
            let label = if self.playing {
                "⏸ Pause"
            } else {
                "▶ Go along"
            };
            let go = ui.button(label);
            if go.clicked() {
                self.playing = !self.playing;
                if self.along >= way.length() {
                    self.along = 0.0;
                }
            }
            self.place("go", &go);
            return;
        }
        if self.goal.is_none() {
            return;
        }
        ui.colored_label(WRONG, "There is no way.");
        let (mut take, mut there) = (None, None);
        for (k, no_way) in self.why.iter().enumerate() {
            ui.label(sentence(&no_way.to_string()));
            let better = match no_way {
                NoWay::Limits { config, .. } => {
                    let button = ui.button("Try these limits");
                    take = button.clicked().then_some(*config).or(take);
                    Some(("limits", button))
                }
                NoWay::NoPlaceAtGoal {
                    nearest: Some(p), ..
                } => {
                    let button = ui.button("Go to that place");
                    there = button.clicked().then_some((false, *p)).or(there);
                    Some(("nearest", button))
                }
                NoWay::NoGroundAtStart {
                    nearest: Some(p), ..
                } => {
                    let button = ui.button("Start from that place");
                    there = button.clicked().then_some((true, *p)).or(there);
                    Some(("nearest", button))
                }
                _ => None,
            };
            if let Some((name, button)) = better {
                let name = if k == 0 {
                    name.to_owned()
                } else {
                    format!("{name}-{k}")
                };
                self.places.push((name, button.rect.center()));
            }
        }
        for fault in &self.faults {
            ui.label(sentence(&fault.to_string()));
            let (name, label) = match fault {
                MapFault::Rough { .. } => {
                    ("try-smooth", "No kerbs there: smooth the ground".into())
                }
                MapFault::Patchy { config, .. } => {
                    let cell = 100.0 * config.resolution;
                    ("try-cells", format!("Try cells of {cell:.0} cm"))
                }
            };
            let button = ui.button(label);
            take = button.clicked().then_some(*fault.config()).or(take);
            self.places.push((name.to_owned(), button.rect.center()));
        }
        if let Some(limits) = take {
            self.limits = limits;
            self.changed(false);
        }
        if let Some((start, p)) = there {
            *(if start {
                &mut self.start
            } else {
                &mut self.goal
            }) = Some(p);
            self.plan();
        }
    }

    fn robot(&mut self, ui: &mut egui::Ui) {
        ui_kit::section(ui, "YOUR ROBOT");
        let mut places = Vec::new();
        let (mut chosen, mut moved, mut held) = (false, false, false);
        ui.horizontal_wrapped(|ui| {
            for Robot(label, slug, [radius, height, slope, step]) in &ROBOTS {
                let of_it = SurfaceConfig {
                    robot_radius: *radius,
                    robot_height: *height,
                    max_slope: slope.to_radians(),
                    max_step: *step,
                    ..self.limits
                };
                let chip = ui.selectable_label(self.limits == of_it, *label);
                if chip.clicked() {
                    self.limits = of_it;
                    chosen = true;
                }
                places.push((*slug, chip));
            }
        });
        let degree = 1f64.to_radians();
        let l = &mut self.limits;
        // Name, value, how much of it is one in the slider, range and decimals.
        for (name, text, value, one, range, unit, decimals) in [
            (
                "width",
                "Width",
                &mut l.robot_radius,
                0.005,
                10.0..=200.0,
                " cm",
                0,
            ),
            (
                "height",
                "Height",
                &mut l.robot_height,
                0.01,
                20.0..=300.0,
                " cm",
                0,
            ),
            (
                "slope",
                "Slope it climbs",
                &mut l.max_slope,
                degree,
                1.0..=45.0,
                "°",
                1,
            ),
            (
                "step",
                "Step it takes",
                &mut l.max_step,
                0.01,
                0.0..=30.0,
                " cm",
                1,
            ),
        ] {
            // The slider rounds on its own, which is no change.
            let fine = 10f64.powi(decimals);
            let before = (*value / one * fine).round() / fine;
            let mut now = before;
            let slider = egui::Slider::new(&mut now, range)
                .text(text)
                .suffix(unit)
                .fixed_decimals(decimals as usize);
            let slider = ui.add(slider);
            if (now - before).abs() > 0.5 / fine {
                *value = now * one;
                moved = true;
            }
            moved |= slider.drag_stopped();
            held |= slider.dragged();
            places.push((name, slider));
        }
        for (name, response) in places {
            self.place(name, &response);
        }
        if chosen || moved {
            self.changed(held);
        }
        if let Some(map) = &self.map {
            ui_kit::hint(ui, &map.area());
        }
    }

    fn points(&mut self, ui: &mut egui::Ui) {
        ui_kit::section(ui, "PICTURE AND POINTS");
        let Some(map) = &self.map else { return };
        let [low, high] = map.heights();
        let mut cut = self.view.cut.unwrap_or(high);
        let slider = egui::Slider::new(&mut cut, low..=high)
            .text("Shown up to")
            .suffix(" m")
            .fixed_decimals(1);
        let slider = ui.add(slider);
        if slider.changed() {
            self.view.cut = (cut < high - 0.05).then_some(cut);
        }
        let dots = ui.checkbox(&mut self.view.dots, "Points that are no ground");
        let (now, scatter) = (map.config().resolution, map.scatter());
        if self.drive.is_some() {
            self.place("cut", &slider);
            self.place("dots", &dots);
            return;
        }
        let mut cell = None;
        let mut chips = Vec::new();
        ui.horizontal_wrapped(|ui| {
            ui.label("Cells of");
            // From a recording no finer ones can be made.
            let coarse = |size: &f64| self.file.is_some() || *size >= now - 1e-9;
            for size in CELLS.into_iter().filter(coarse) {
                let chip = ui.selectable_label(now == size, format!("{:.0} cm", 100.0 * size));
                if chip.clicked() && now != size {
                    cell = Some(size);
                }
                chips.push((format!("cell-{:.0}", 100.0 * size), chip));
            }
        });
        let mut smooth = map.config().scatter.is_some();
        let mut all = None;
        if scatter > 0.0 {
            all = Some(ui.checkbox(&mut smooth, "No kerbs here: smooth all the ground"));
            let done = match smooth {
                true => "All of it is smoothed, so kerbs of some centimetres more than the limit can be taken for ramps",
                false => "It is smoothed there. If it still falls into parts and there are no kerbs, tick this",
            };
            ui_kit::hint(
                ui,
                &format!(
                    "The points of the ground scatter by about {:.0} cm in places. {done}.",
                    100.0 * scatter
                ),
            );
        }
        let mut y_up = self.y_up;
        let turns = egui::Checkbox::new(&mut y_up, "Up is y in the file, not z");
        let up = ui.add_enabled(self.file.is_some(), turns);
        self.place("cut", &slider);
        self.place("dots", &dots);
        self.place("y-up", &up);
        for (name, chip) in chips {
            self.place(name, &chip);
        }
        if let Some(all) = all {
            self.place("smooth", &all);
            if all.changed() {
                self.limits.scatter = smooth.then_some(scatter);
                self.changed(false);
            }
        }
        if y_up != self.y_up {
            self.y_up = y_up;
            (self.start, self.goal) = (None, None);
            self.begin(Work::Cells(None));
        } else if cell.is_some() {
            self.begin(Work::Cells(cell));
        }
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.go_on(ctx);
        if self.work.is_none() {
            self.go_through(ctx);
        }
        // Not while a slider is held: that would be slow.
        if self.asks_why && self.work.is_none() && !ctx.input(|i| i.pointer.any_down()) {
            self.asks_why = false;
            self.work = Some(Work::Why);
            self.said = false;
            ctx.request_repaint();
        }
        if self.playing && self.drive.is_none() {
            let length = self
                .map
                .as_ref()
                .and_then(Map::way)
                .map_or(0.0, |w| w.length());
            // The whole way in some seconds, however long.
            let pace = (length / 12.0).max(0.5);
            self.along += pace * f64::from(ctx.input(|i| i.stable_dt)).min(0.1);
            if self.along >= length {
                (self.along, self.playing) = (length, false);
            }
            ctx.request_repaint();
        }
        let clicked = self.draw(ui).filter(|_| self.drive.is_none());
        if let Some(at) = clicked {
            *(if self.for_start {
                &mut self.start
            } else {
                &mut self.goal
            }) = Some(at);
            self.for_start = false;
            self.plan();
            ctx.request_repaint();
        }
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
            let _ = canvas.set_attribute(&format!("data-map3d-{name}"), &value);
        };
        let drive = self.drive.as_ref();
        let through = drive.map_or(true, Recorded::complete);
        let ready = self.work.is_none() && !self.asks_why && through;
        let driven = drive.map_or(String::new(), |d| {
            let status = d.frame().map_or("", |f| kind(f.status));
            let answer = d.answer().map_or(String::new(), ToString::to_string);
            format!(
                "{}/{} differ {} {status}\n{answer}\noff {:?}",
                d.cursor,
                d.last(),
                d.differ,
                d.off
            )
        });
        set("drive", driven);
        set("ready", u8::from(ready).to_string());
        set("title", self.title.clone());
        set("error", self.error.clone().unwrap_or_default());
        let why: Vec<String> = self.why.iter().map(ToString::to_string).collect();
        set("why", why.join("\n"));
        let faults: Vec<String> = self.faults.iter().map(ToString::to_string).collect();
        set("faults", faults.join("\n"));
        let map = self.map.as_ref();
        let way = map.and_then(Map::way);
        set(
            "way",
            way.map_or(String::new(), |w| format!("{:.2}", w.length())),
        );
        set("area", map.map_or(String::new(), Map::area));
        let end = |p: Option<Point3D>| {
            p.map_or(String::new(), |p| {
                format!("[{:.3},{:.3},{:.3}]", p.x, p.y, p.z)
            })
        };
        set("start", end(self.start));
        set("goal", end(self.goal));
        let l = &self.limits;
        set(
            "limits",
            format!(
                "[{},{},{},{},{},{}]",
                l.robot_radius,
                l.robot_height,
                l.max_slope.to_degrees(),
                l.max_step,
                l.resolution,
                l.scatter.unwrap_or(-1.0)
            ),
        );
        let seen = |p: Option<Point3D>| p.and_then(|p| self.view.place(p));
        let marks = [
            ("start-mark", seen(self.start)),
            ("goal-mark", seen(self.goal)),
        ];
        let marks = marks
            .iter()
            .filter_map(|(n, p)| Some(((*n).to_owned(), (*p)?)));
        let places: Vec<String> = (self.places.iter().cloned())
            .chain(marks)
            .map(|(name, p)| format!("\"{name}\":[{},{}]", p.x, p.y))
            .collect();
        set("actions", format!("{{{}}}", places.join(",")));
    }
}

fn sentence(text: &str) -> String {
    let mut letters = text.chars();
    let first = letters.next().map(|c| c.to_ascii_uppercase());
    let end = if text.ends_with(['.', '?']) { "" } else { "." };
    first.into_iter().chain(letters).collect::<String>() + end
}

/// What is at a place in a few words, for the picture.
fn short(s: &Shortfall) -> String {
    match s.limit {
        Limit::Slope => format!("{:.1}° steep", s.found.to_degrees()),
        Limit::Step => format!("step of {:.0} cm", 100.0 * s.found),
        Limit::Height => format!("{:.2} m of room above", s.found),
        Limit::Radius => format!("about {:.2} m wide", 2.0 * s.found),
    }
}

/// Colours of the ground, for the picture and what explains it.
const REACHED: Color32 = Color32::from_rgb(58, 160, 140);
const APART: Color32 = Color32::from_rgb(104, 120, 176);
const TIGHT: Color32 = Color32::from_rgb(78, 84, 98);
const STEEP: Color32 = Color32::from_rgb(214, 132, 48);

#[cfg(test)]
mod tests;
