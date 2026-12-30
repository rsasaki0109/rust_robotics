//! A robot in a building that it has no map of: it makes one, remembers what it sees on
//! the way, and goes to look for a thing when asked.

use egui::{Color32, Pos2, Rect, Sense, Stroke, Vec2};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus};
use rust_robotics::navigation::memory::{MemoryConfig, Place, Sighting, SpatialMemory, View};
use rust_robotics::navigation::{
    Goal, MapFile, NavigationStatus, NavigationUpdate, Navigator, NavigatorConfig, RobotState, Scan,
};
use rust_robotics_core::{Point2D, Pose2D};
use rust_robotics_slam::scan_to_map::{compose_pose, relative_pose};

use crate::ui_kit;

#[path = "../../rust_robotics/examples/support/floor.rs"]
mod floor;

use floor::{Base, Dice, Floor};

const DAY: f64 = 86_400.0;
/// The camera: angle of view \[rad\], and how far it tells things \[m\].
const CAMERA: (f64, f64) = (1.4, 3.0);
const SPEEDS: [usize; 4] = [1, 2, 4, 8];
/// Most periods that are gone through in a frame, so that the page stays responsive.
const MOST_STEPS: f64 = 8.0;
/// Periods between pictures of the map.
const PICTURE: usize = 12;

const GROUND: Color32 = Color32::from_rgb(12, 16, 22);
const ROBOT: Color32 = Color32::from_rgb(255, 152, 56);
const PATH: Color32 = Color32::from_rgb(110, 165, 240);
const TRAIL: Color32 = Color32::from_rgb(70, 110, 90);
const LASER: Color32 = Color32::from_rgb(240, 90, 90);
const REAL: Color32 = Color32::from_rgb(120, 126, 138);
const THINGS: [(&str, Color32); 4] = [
    ("cup", Color32::from_rgb(250, 220, 90)),
    ("book", Color32::from_rgb(120, 210, 240)),
    ("plant", Color32::from_rgb(110, 220, 130)),
    ("toolbox", Color32::from_rgb(235, 130, 200)),
];

enum Task {
    Explore,
    Idle,
    /// Somewhere that was clicked.
    Drive,
    Search {
        name: &'static str,
        left: Vec<Place>,
        looked: usize,
        /// Where to go round if it is nowhere, once that is needed.
        round: Option<Vec<Point2D>>,
    },
}

pub struct ExploreDemo {
    seed: u64,
    rooms: usize,
    floor: Floor,
    start: Pose2D,
    base: Base,
    explorer: Explorer,
    /// Once there is a map.
    drive: Option<(Navigator, MapFile)>,
    /// Where it takes itself to be, and what the wheels said then.
    pose: Pose2D,
    wheels: Pose2D,
    task: Task,
    memory: SpatialMemory,
    /// Days that have gone by.
    days: f64,
    /// Where each thing is, as a number of a desk.
    things: Vec<usize>,
    dice: Dice,
    scan: Option<Scan>,
    trail: Vec<Point2D>,
    /// How much of it is from making the map.
    surveyed: usize,
    log: Vec<String>,
    steps: usize,
    owed: f64,
    running: bool,
    speed: usize,
    show_real: bool,
    picture: Option<(egui::TextureHandle, Point2D, Vec2)>,
    drawn: usize,
    places: Vec<(&'static str, Pos2)>,
}

impl Default for ExploreDemo {
    fn default() -> Self {
        Self::new(1, 1)
    }
}

impl ExploreDemo {
    fn new(seed: u64, rooms: usize) -> Self {
        let (floor, start) = Floor::office(seed, rooms);
        let mut dice = Dice::new(seed ^ 0xD1CE);
        let mut desks: Vec<usize> = (0..floor.desks.len()).collect();
        let things = THINGS.map(|_| {
            let k = (dice.even() * desks.len() as f64) as usize;
            desks.swap_remove(k.min(desks.len() - 1))
        });
        Self {
            seed,
            rooms,
            base: Base::new(start, seed),
            explorer: Explorer::new(ExplorerConfig::default()).expect("the defaults are valid"),
            drive: None,
            pose: Pose2D::origin(),
            wheels: Pose2D::origin(),
            task: Task::Explore,
            memory: SpatialMemory::new(MemoryConfig::default()).expect("the defaults are valid"),
            days: 0.0,
            things: things.to_vec(),
            dice,
            scan: None,
            trail: Vec::new(),
            surveyed: 0,
            log: vec!["It has no map and sets out.".into()],
            steps: 0,
            owed: 0.0,
            running: true,
            speed: 8,
            show_real: false,
            picture: None,
            drawn: 0,
            places: Vec::new(),
            floor,
            start,
        }
    }

    pub fn share_query(&self) -> String {
        format!(
            "tab=explore&explore_seed={}&explore_rooms={}",
            self.seed, self.rooms
        )
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let seed = crate::share::bounded_usize(query, "explore_seed", 9999);
        let rooms = crate::share::bounded_usize(query, "explore_rooms", 3).map(|r| r.max(1));
        if seed.is_some() || rooms.is_some() {
            *self = Self::new(
                seed.map_or(self.seed, |s| s as u64),
                rooms.unwrap_or(self.rooms),
            );
        }
    }

    /// Time of the memory, which goes on from day to day.
    fn now(&self) -> f64 {
        self.base.time + self.days * DAY
    }

    /// On the map, which begins where the robot was at first.
    fn on_map(&self, p: Point2D) -> Point2D {
        let p = relative_pose(self.start, Pose2D::new(p.x, p.y, 0.0));
        Point2D::new(p.x, p.y)
    }

    fn step(&mut self) {
        let scan = (self.steps % 4 == 0).then(|| {
            let range = ExplorerConfig::default().range;
            self.base.scan(&self.floor, &[], range)
        });
        let state = self.base.state();
        let update = match &mut self.drive {
            None => {
                if let Some(scan) = &scan {
                    self.explorer.observe_scan(scan);
                }
                let update = self.explorer.update(&state);
                self.pose = self.explorer.pose().unwrap_or(self.pose);
                update
            }
            Some((navigator, _)) => {
                // From where it was, by its wheels; the navigator lays the scans over the
                // map.
                let pose = compose_pose(self.pose, relative_pose(self.wheels, state.pose));
                if let Some(scan) = &scan {
                    navigator.observe_scan(&Scan {
                        sensor: pose,
                        ..scan.clone()
                    });
                }
                let update = navigator.update(&RobotState { pose, ..state });
                self.pose = navigator.pose().unwrap_or(pose);
                update
            }
        };
        self.wheels = state.pose;
        if let Some(scan) = scan {
            let scan = Scan {
                sensor: self.pose,
                ..scan
            };
            self.look(&scan);
            self.scan = Some(scan);
        }
        let here = Point2D::new(self.pose.x, self.pose.y);
        if self.trail.last().map_or(true, |p| far(*p, here) > 0.1) {
            self.trail.push(here);
        }
        self.base.step(&update, 0.05);
        self.steps += 1;
        self.go_on(&update);
    }

    /// What the camera shows goes into the memory.
    fn look(&mut self, scan: &Scan) {
        let truth = self.base.truth;
        let seen: Vec<Sighting> = THINGS
            .iter()
            .zip(&self.things)
            .filter_map(|((name, _), desk)| {
                let at = self.floor.desks[*desk];
                let p = relative_pose(truth, Pose2D::new(at.x, at.y, 0.0));
                let distance = p.x.hypot(p.y);
                let ahead = p.y.atan2(p.x).abs() < 0.5 * CAMERA.0 && distance < CAMERA.1;
                // Things are at the front edge of a desk.
                let clear = (0..((distance - 0.2).max(0.0) / 0.05) as usize).all(|k| {
                    let t = k as f64 * 0.05 / distance;
                    let x = truth.x + t * (at.x - truth.x);
                    !self.floor.is_wall(x, truth.y + t * (at.y - truth.y))
                });
                let p = compose_pose(self.pose, p);
                (ahead && clear).then(|| Sighting::new(name, Point2D::new(p.x, p.y)))
            })
            .collect();
        let view = View::new(self.pose, CAMERA.0, CAMERA.1).behind(scan);
        let now = self.now();
        for s in &seen {
            if self.memory.find(&s.name, now).is_empty() {
                self.log.push(format!("Saw the {}.", s.name));
            }
        }
        self.memory.look(&view, &seen, now);
        if let Task::Search {
            name,
            looked,
            round,
            ..
        } = &self.task
        {
            if seen.iter().any(|s| s.name == *name) {
                let place = match looked {
                    _ if round.is_some() => "on its round".into(),
                    0 => "on the way".into(),
                    k => format!("at place number {k}"),
                };
                self.log.push(format!("Found the {name} {place}."));
                self.task = Task::Idle;
                if let Some((navigator, _)) = &mut self.drive {
                    navigator.cancel();
                }
            }
        }
    }

    /// What to do when something is done.
    fn go_on(&mut self, update: &NavigationUpdate) {
        let ended = matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        );
        match &self.task {
            Task::Explore if self.explorer.status() == ExplorerStatus::Finished => {
                let map = self.explorer.map();
                match Navigator::new(NavigatorConfig::default(), &map.map()) {
                    Ok(navigator) => self.drive = Some((navigator, map)),
                    Err(e) => self.log.push(e.to_string()),
                }
                let report = self.explorer.report();
                self.log.push(format!(
                    "The map is ready: {:.0} m² after {:.0} m of way.",
                    report.seen, report.travelled
                ));
                self.task = Task::Idle;
                self.surveyed = self.trail.len();
                self.drawn = 0;
            }
            Task::Drive if ended => {
                if let (NavigationStatus::Failed, Some((n, _))) = (update.status, &self.drive) {
                    self.log.push(n.explain().to_string());
                }
                self.task = Task::Idle;
            }
            Task::Search { .. } if ended => self.next_place(),
            _ => {}
        }
    }

    fn search(&mut self, name: &'static str) {
        let now = self.now();
        let here = Point2D::new(self.pose.x, self.pose.y);
        let mut left = self.memory.search(&self.memory.find(name, now), here, far);
        // Then where other things are kept.
        for (other, _) in THINGS.iter().filter(|t| t.0 != name) {
            for place in self.memory.find(other, now) {
                if left.iter().all(|p| far(p.at, place.at) > 0.7) {
                    left.push(place);
                }
            }
        }
        self.log.push(format!("Where is the {name}?"));
        left.reverse();
        self.task = Task::Search {
            name,
            left,
            looked: 0,
            round: None,
        };
        self.next_place();
    }

    fn next_place(&mut self) {
        let pose = self.pose;
        let (
            Task::Search {
                name,
                left,
                looked,
                round,
            },
            Some((navigator, map)),
        ) = (&mut self.task, &mut self.drive)
        else {
            return;
        };
        while let Some(place) = left.pop() {
            let Some(stand) = in_front_of(map, place.at, pose) else {
                continue;
            };
            if navigator.set_goal(Goal::pose(stand)).is_ok() {
                *looked += 1;
                self.log.push(match place.name == *name {
                    true => format!("Looking where it is with {:.0} %.", 100.0 * place.chance),
                    false => format!("Looking where the {} is kept.", place.name),
                });
                return;
            }
        }
        // Where it came by when it made the map.
        let round = round.get_or_insert_with(|| {
            self.log.push("It is nowhere there. Going round.".into());
            let mut round: Vec<Point2D> = Vec::new();
            for p in &self.trail[..self.surveyed] {
                if round.iter().all(|q| far(*p, *q) > 1.5) {
                    round.push(*p);
                }
            }
            round
        });
        let here = Point2D::new(pose.x, pose.y);
        while let Some(k) =
            (0..round.len()).min_by(|a, b| far(round[*a], here).total_cmp(&far(round[*b], here)))
        {
            let p = round.swap_remove(k);
            if navigator.set_goal(Goal::position(p.x, p.y)).is_ok() {
                return;
            }
        }
        self.log.push(format!("The {name} is nowhere to be seen."));
        self.task = Task::Idle;
    }

    /// Somebody takes the thing to a free desk.
    fn carry(&mut self, k: usize) {
        let free: Vec<usize> = (0..self.floor.desks.len())
            .filter(|d| !self.things.contains(d))
            .collect();
        let pick = (self.dice.even() * free.len() as f64) as usize;
        if let Some(desk) = free.get(pick) {
            self.things[k] = *desk;
            let name = THINGS[k].0;
            self.log
                .push(format!("Somebody has carried the {name} elsewhere."));
        }
    }

    fn place(&mut self, name: &'static str, response: &egui::Response) {
        self.places.push((name, response.rect.center()));
    }

    pub fn controls(&mut self, _ctx: &egui::Context, ui: &mut egui::Ui) {
        let label = if self.running {
            "⏸ Pause"
        } else {
            "▶ Go on"
        };
        ui.horizontal_wrapped(|ui| {
            if ui.button(label).clicked() {
                self.running = !self.running;
            }
            for speed in SPEEDS {
                ui.selectable_value(&mut self.speed, speed, format!("{speed}x"));
            }
        });
        let is_ready = self.drive.is_some();
        ui_kit::section(ui, "Ask it");
        ui.add_enabled_ui(is_ready, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (k, (name, _)) in THINGS.iter().enumerate() {
                    let button = ui.button(format!("Where is the {name}?"));
                    if button.clicked() {
                        self.search(name);
                    }
                    self.place(["ask0", "ask1", "ask2", "ask3"][k], &button);
                }
            });
        });
        ui_kit::hint(
            ui,
            match is_ready {
                true => "Or click on the map to send it there.",
                false => "Once it has made its map.",
            },
        );
        ui_kit::section(ui, "Make it harder");
        ui.horizontal_wrapped(|ui| {
            let carry = ui.button("Carry the cup elsewhere");
            if carry.clicked() {
                self.carry(0);
            }
            self.place("carry", &carry);
            let day = ui.button("A day goes by");
            if day.clicked() {
                self.days += 1.0;
            }
            self.place("day", &day);
        });
        ui.checkbox(&mut self.show_real, "Show what is really there");
        ui_kit::section(ui, "Building");
        let mut rooms = self.rooms;
        ui.add(egui::Slider::new(&mut rooms, 1..=3).text("size"));
        let other = ui.button("Another building").clicked();
        if other || rooms != self.rooms {
            let speed = self.speed;
            *self = Self::new(self.seed + u64::from(other), rooms);
            self.speed = speed;
        }
        if let Some((_, map)) = &self.drive {
            let save = ui.button("Save the map for Nav2");
            if save.clicked() {
                if let Ok((yaml, image)) = map.to_files("explored.pgm") {
                    crate::files::save("explored.pgm", &image);
                    self.log
                        .push(crate::files::save("explored.yaml", yaml.as_bytes()));
                }
            }
            self.place("save", &save);
        }
        ui_kit::section(ui, "What happened");
        for line in self.log.iter().rev().take(8) {
            ui_kit::hint(ui, line);
        }
        ui_kit::legend(
            ui,
            &[
                (ROBOT, "robot"),
                (PATH, "way"),
                (LASER, "laser"),
                (THINGS[0].1, "remembered, and how likely it is still there"),
            ],
        );
        ui_kit::how_it_works(
            ui,
            "explore_how",
            "The robot has a laser scanner, a camera that tells four things apart, and wheels \
             that slip. It matches the scans to know where it is, and goes to where it will see \
             the most new ground for the way there. What the camera saw stays in its memory: \
             right after that it is sure, and with each day less so. Asked for a thing, it looks \
             at the places in the order that should take the shortest way. A place where the \
             thing turned out not to be counts less from then on.",
        );
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        if self.running {
            let dt = f64::from(ctx.input(|i| i.stable_dt).min(0.1));
            self.owed = (self.owed + dt * self.speed as f64 / 0.05).min(MOST_STEPS);
            while self.owed >= 1.0 {
                self.owed -= 1.0;
                self.step();
            }
            ctx.request_repaint();
        }
        self.draw(ctx, ui);
        self.publish();
        self.places.clear();
    }

    fn take_picture(&mut self, ctx: &egui::Context) {
        let is_old = self.drawn == 0 || self.drive.is_none() && self.steps >= self.drawn + PICTURE;
        if !is_old && self.picture.is_some() {
            return;
        }
        self.drawn = self.steps.max(1);
        let map = match &self.drive {
            Some((_, map)) => map.clone(),
            None => self.explorer.map(),
        };
        let rows = map.cells.chunks(map.width.max(1)).rev();
        let pixels = rows.flatten().map(|c| match c {
            0 => Color32::from_rgb(38, 52, 72),
            100 => Color32::from_rgb(215, 220, 230),
            _ => Color32::TRANSPARENT,
        });
        let image = egui::ColorImage {
            size: [map.width, map.height],
            pixels: pixels.collect(),
        };
        let size = Vec2::new(map.width as f32, map.height as f32) * map.resolution as f32;
        let options = egui::TextureOptions::NEAREST;
        match &mut self.picture {
            Some((texture, origin, before)) => {
                texture.set(image, options);
                (*origin, *before) = (map.origin, size);
            }
            None => {
                let texture = ctx.load_texture("explore_map", image, options);
                self.picture = Some((texture, map.origin, size));
            }
        }
    }

    fn draw(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.take_picture(ctx);
        let [w, h] = self.floor.size.map(|v| v as f32 + 1.0);
        // Turned if that fills the space better.
        let space = ui.available_size();
        let turned = (w > h) != (space.x > space.y);
        let aspect = if turned { w / h } else { h / w };
        let rect = ui_kit::fit_rect(ui, aspect, 4.0);
        let spare = (space.y - rect.height() - 4.0).max(0.0);
        let rect = rect.translate(Vec2::new(0.0, 0.3 * spare));
        let response = ui.allocate_rect(rect, Sense::click());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 6.0, GROUND);
        let scale = rect.width() / if turned { h } else { w };
        let corner = self.on_map(Point2D::new(-0.5, -0.5));
        let to_screen = |p: Point2D| {
            let (x, y) = (
                (p.x - corner.x) as f32 * scale,
                (p.y - corner.y) as f32 * scale,
            );
            match turned {
                false => Pos2::new(rect.left() + x, rect.bottom() - y),
                true => Pos2::new(rect.left() + y, rect.top() + x),
            }
        };
        if let Some((texture, origin, size)) = &self.picture {
            // Corners with where they are in the image, whose top is the far side.
            let at = |i: f32, j: f32| {
                let p = Point2D::new(
                    origin.x + f64::from(i * size.x),
                    origin.y + f64::from(j * size.y),
                );
                egui::epaint::Vertex {
                    pos: to_screen(p),
                    uv: Pos2::new(i, 1.0 - j),
                    color: Color32::WHITE,
                }
            };
            let mut mesh = egui::Mesh::with_texture(texture.id());
            mesh.vertices = vec![at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(0.0, 1.0)];
            mesh.indices = vec![0, 1, 2, 0, 2, 3];
            painter.add(egui::Shape::mesh(mesh));
        }
        if self.show_real {
            let (cells, width, _) = self.floor.map();
            for (k, _) in cells
                .iter()
                .enumerate()
                .filter(|(k, c)| **c > 0 && k % 2 == 0)
            {
                let at = |k: usize| (k as f64 + 0.5) * 0.05;
                let p = self.on_map(Point2D::new(at(k % width), at(k / width)));
                painter.circle_filled(to_screen(p), 0.7, REAL);
            }
            for ((_, color), desk) in THINGS.iter().zip(&self.things) {
                let p = to_screen(self.on_map(self.floor.desks[*desk]));
                painter.circle_stroke(p, 8.0, Stroke::new(1.5_f32, *color));
            }
        }
        let line = |points: &[Point2D], color, width| {
            let points = points.iter().map(|p| to_screen(*p)).collect();
            painter.add(egui::Shape::line(points, Stroke::new(width, color)));
        };
        line(&self.trail, TRAIL, 1.5_f32);
        let path = match &self.drive {
            Some((navigator, _)) if !matches!(self.task, Task::Idle) => navigator.path(),
            Some(_) => &[],
            None => self.explorer.path(),
        };
        line(path, PATH, 2.5_f32);
        if let Some(goal) = path.last() {
            painter.circle_stroke(to_screen(*goal), 6.0, Stroke::new(2.0_f32, PATH));
        }
        let pose = self.pose;
        let ahead = |turn: f64, r: f64| {
            let (sin, cos) = (pose.yaw + turn).sin_cos();
            to_screen(Point2D::new(pose.x + r * cos, pose.y + r * sin))
        };
        if let Some(scan) = &self.scan {
            for p in scan.hits.iter().step_by(2) {
                let p = compose_pose(scan.sensor, Pose2D::new(p.x, p.y, 0.0));
                painter.circle_filled(to_screen(Point2D::new(p.x, p.y)), 1.3, LASER);
            }
        }
        let mut fan = vec![ahead(0.0, 0.0)];
        fan.extend((-6..=6).map(|k| ahead(f64::from(k) / 12.0 * CAMERA.0, CAMERA.1)));
        painter.add(egui::Shape::convex_polygon(
            fan,
            Color32::from_rgba_premultiplied(24, 18, 10, 24),
            Stroke::NONE,
        ));
        painter.circle_filled(ahead(0.0, 0.0), (0.22 * scale).max(5.0), ROBOT);
        painter.line_segment(
            [ahead(0.0, 0.0), ahead(0.0, 0.3)],
            Stroke::new(2.0_f32, Color32::BLACK),
        );
        self.draw_memory(&painter, to_screen);
        let text = self.headline();
        ui_kit::overlay_text(ui, rect, &text);
        if let Some(p) = response
            .interact_pointer_pos()
            .filter(|_| response.clicked())
        {
            let d = p - rect.left_top();
            let (x, y) = match turned {
                false => (d.x, rect.height() - d.y),
                true => (d.y, d.x),
            };
            self.send_to(Point2D::new(
                corner.x + f64::from(x / scale),
                corner.y + f64::from(y / scale),
            ));
        }
    }

    fn draw_memory(&self, painter: &egui::Painter, to_screen: impl Fn(Point2D) -> Pos2) {
        for (name, color) in THINGS {
            for place in self.memory.find(name, self.now()) {
                if place.chance < 0.05 {
                    continue;
                }
                let p = to_screen(place.at);
                let color = color.gamma_multiply(0.35 + 0.65 * place.chance as f32);
                painter.circle_filled(p, 5.0, color);
                let text = format!("{name} {:.0} %", 100.0 * place.chance);
                let font = egui::FontId::proportional(12.5);
                let galley = painter.layout_no_wrap(text, font, color);
                let at = p + Vec2::new(-0.5 * galley.size().x, 7.0);
                let back = Rect::from_min_size(at, galley.size()).expand(2.0);
                painter.rect_filled(back, 3.0, Color32::from_black_alpha(150));
                painter.galley(at, galley, color);
            }
        }
    }

    fn headline(&self) -> String {
        match &self.task {
            Task::Explore => {
                let what = match self.explorer.status() {
                    ExplorerStatus::Returning => "All seen. On the way back",
                    ExplorerStatus::Revisiting => "Checking where it is",
                    _ => "Exploring",
                };
                format!("{what}, {:.0} s", self.base.time)
            }
            Task::Idle => match self.log.last() {
                Some(line) => line.lines().next().unwrap_or_default().to_owned(),
                None => String::new(),
            },
            Task::Drive => "On its way".into(),
            Task::Search { name, .. } => format!("Looking for the {name}"),
        }
    }

    fn send_to(&mut self, p: Point2D) {
        if let Some((navigator, _)) = &mut self.drive {
            match navigator.set_goal(Goal::position(p.x, p.y)) {
                Ok(()) => self.task = Task::Drive,
                Err(_) => self.log.push("That is not on its map.".into()),
            }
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
            let _ = canvas.set_attribute(&format!("data-finder-{name}"), &value);
        };
        let task = match &self.task {
            Task::Explore => "explore",
            Task::Idle => "idle",
            Task::Drive => "drive",
            Task::Search { .. } => "search",
        };
        set("task", task.into());
        set("time", format!("{:.1}", self.base.time));
        set("log", self.log.join("\n"));
        set("things", self.memory.things().len().to_string());
        let places = self.places.iter();
        let places: Vec<String> = places
            .map(|(name, p)| format!("\"{name}\":[{},{}]", p.x, p.y))
            .collect();
        set("actions", format!("{{{}}}", places.join(",")));
    }
}

fn far(a: Point2D, b: Point2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

/// Where the robot can stand and look at `p`, close to where it is.
fn in_front_of(map: &MapFile, p: Point2D, robot: Pose2D) -> Option<Pose2D> {
    let cell = |x: f64, y: f64| {
        let x = ((x - map.origin.x) / map.resolution).floor();
        let y = ((y - map.origin.y) / map.resolution).floor();
        let inside = x >= 0.0 && y >= 0.0 && x < map.width as f64 && y < map.height as f64;
        inside.then(|| map.cells[y as usize * map.width + x as usize])
    };
    let has_room = |q: Point2D| {
        (0..16).all(|k| {
            let (sin, cos) = (f64::from(k) / 8.0 * std::f64::consts::PI).sin_cos();
            [0.0, 0.18, 0.36]
                .iter()
                .all(|r| cell(q.x + r * cos, q.y + r * sin) == Some(0))
        })
    };
    let sees = |q: Point2D| {
        let long = far(q, p);
        (0..((long - 0.3) / 0.05) as usize).all(|k| {
            let t = k as f64 * 0.05 / long;
            cell(q.x + t * (p.x - q.x), q.y + t * (p.y - q.y)) == Some(0)
        })
    };
    let here = Point2D::new(robot.x, robot.y);
    (0..72)
        .map(|k| {
            let (sin, cos) = (f64::from(k % 24) / 12.0 * std::f64::consts::PI).sin_cos();
            let r = 0.8 + 0.25 * f64::from(k / 24);
            Point2D::new(p.x + r * cos, p.y + r * sin)
        })
        .filter(|q| has_room(*q) && sees(*q))
        .min_by(|a, b| far(*a, here).total_cmp(&far(*b, here)))
        .map(|q| Pose2D::new(q.x, q.y, (p.y - q.y).atan2(p.x - q.x)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow without --release")]
    fn makes_a_map_and_finds_what_was_carried_away() {
        for seed in [1, 2] {
            let mut demo = ExploreDemo::new(seed, 1);
            let until_idle = |demo: &mut ExploreDemo, most: f64| {
                let begin = demo.base.time;
                while !matches!(demo.task, Task::Idle) {
                    demo.step();
                    let truth = demo.on_map(Point2D::new(demo.base.truth.x, demo.base.truth.y));
                    let here = Point2D::new(demo.pose.x, demo.pose.y);
                    assert!(far(truth, here) < 0.4, "it is lost: {truth:?} {here:?}");
                    assert!(demo.base.time < begin + most, "{:?}", demo.log);
                }
            };
            until_idle(&mut demo, 900.0);
            assert!(demo.drive.is_some());
            let seen = demo.memory.things().len();
            assert!(seen >= 3, "seed {seed}: {seen} {:?}", demo.log);
            demo.search("cup");
            until_idle(&mut demo, 400.0);
            assert!(
                demo.log.iter().any(|l| l.starts_with("Found the cup")),
                "{:?}",
                demo.log
            );
            demo.days += 1.0;
            demo.search("book");
            until_idle(&mut demo, 400.0);
            demo.carry(0);
            demo.search("cup");
            until_idle(&mut demo, 900.0);
            println!("{seed}: {:#?}", demo.log);
            let last = demo.log.last().unwrap();
            assert!(last.starts_with("Found the cup"), "seed {seed}: {last}");
        }
    }

    #[test]
    fn a_link_opens_the_same_building() {
        let mut demo = ExploreDemo::default();
        demo.apply_share_query("tab=explore&explore_seed=7&explore_rooms=2");
        assert_eq!((demo.seed, demo.rooms), (7, 2));
        assert_eq!(
            demo.share_query(),
            "tab=explore&explore_seed=7&explore_rooms=2"
        );
        demo.apply_share_query("explore_rooms=99");
        assert_eq!(demo.rooms, 2);
    }
}
