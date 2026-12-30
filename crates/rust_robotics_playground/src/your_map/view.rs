//! The ground, the points around it and the way, to look at from all sides.

use egui::{Color32, Pos2, Rect, Sense, Stroke, Vec2};
use nalgebra::Isometry3;
use rust_robotics::manipulation::robot_model::Geometry;
use rust_robotics::navigation::terrain::{MapFault, NoWay};
use rust_robotics_core::Point3D;

use super::map::{Kind, Map};
use super::recorded::Recorded;
use super::{YourMapDemo, APART, REACHED, STEEP, TIGHT};
use crate::drive_replay::view::{BETTER, WRONG};
use crate::plan_replay::raster::{Camera, Layer};
use crate::plan_replay::solid::{self, Point};

const BACKGROUND: Color32 = Color32::from_rgb(14, 17, 23);
const START: Color32 = Color32::from_rgb(110, 190, 255);
const ROUTE: Color32 = Color32::from_rgb(255, 236, 140);
const ROBOT: Color32 = Color32::from_rgb(235, 240, 245);
/// Colours of points from low to high.
const DOTS: [Color32; 3] = [
    Color32::from_rgb(92, 100, 130),
    Color32::from_rgb(150, 142, 158),
    Color32::from_rgb(214, 196, 178),
];
/// Most pixels and pieces of ground while something moves, and when all is still.
const PIXELS: [f32; 2] = [0.3e6, 1.2e6];
const PIECES: [usize; 2] = [50_000, 400_000];
/// So long after the last move it is still \[s\].
const REST: f64 = 0.2;
/// No further from the robot when the picture stays with it \[m\].
const CLOSE: f32 = 14.0;

#[derive(Clone, PartialEq)]
struct Drawn {
    version: u64,
    camera: Camera,
    size: [usize; 2],
    fine: bool,
    dots: bool,
    cut: Option<f64>,
    along: Option<f64>,
    /// Frame of the drive, and which scan is the last that is known.
    drive: Option<(usize, usize)>,
    ends: [Option<Point3D>; 2],
    marks: Vec<Point3D>,
}

pub struct View {
    camera: Option<Camera>,
    drawn: Option<(Drawn, egui::TextureHandle)>,
    rect: Rect,
    /// When it moved last \[s\].
    moved: f64,
    /// The last click was in here.
    clicked: bool,
    pub dots: bool,
    /// Nothing above this height is shown \[m\].
    pub cut: Option<f64>,
}

impl Default for View {
    fn default() -> Self {
        Self {
            camera: None,
            drawn: None,
            rect: Rect::NOTHING,
            moved: f64::NEG_INFINITY,
            clicked: false,
            dots: true,
            cut: None,
        }
    }
}

fn point(p: Point3D) -> Point {
    Point::new(p.x as f32, p.y as f32, p.z as f32)
}

/// Worst places of what is in the way.
fn marks(why: &[NoWay], faults: &[MapFault]) -> Vec<(Point3D, String)> {
    let mut marks = Vec::new();
    for no_way in why {
        match no_way {
            NoWay::Limits { short, .. } => {
                marks.extend(short.iter().map(|s| (s.at, super::short(s))));
            }
            NoWay::GroundEnds { at, beyond } => {
                marks.push((*at, "the ground ends".to_owned()));
                marks.push((*beyond, "and goes on".to_owned()));
            }
            NoWay::NoPlaceAtGoal { at, .. } => marks.push((*at, "no place here".to_owned())),
            NoWay::NoGroundAtStart { at, .. } => marks.push((*at, "no ground here".to_owned())),
            NoWay::Taken { at } => marks.push((*at, "taken".to_owned())),
        }
    }
    for fault in faults {
        marks.push(match fault {
            MapFault::Rough { at, .. } => (*at, "rough here?".to_owned()),
            MapFault::Patchy { at, .. } => (*at, "points missing?".to_owned()),
        });
    }
    marks
}

impl View {
    /// Look at all of it again.
    pub fn reset(&mut self) {
        (self.camera, self.drawn, self.cut) = (None, None, None);
    }

    /// Where a place is on the screen.
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub fn place(&self, p: Point3D) -> Option<Pos2> {
        let at = self.camera?.eye(self.rect.size()).place(&point(p))?;
        Some(self.rect.min + at.to_vec2()).filter(|p| self.rect.contains(*p))
    }

    fn turn(&mut self, ui: &egui::Ui, response: &egui::Response) -> bool {
        let Some(camera) = &mut self.camera else {
            return true;
        };
        let before = *camera;
        let by = response.drag_delta();
        let several = ui.input(|i| i.multi_touch());
        if let Some(touch) = several {
            camera.pan(touch.translation_delta, self.rect.height());
        } else if ui.input(|i| i.modifiers.shift)
            || response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
        {
            camera.pan(by, self.rect.height());
        } else {
            camera.yaw -= by.x * 0.008;
            camera.pitch = (camera.pitch + by.y * 0.008).clamp(0.05, 1.55);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let zoom = ui.input(|i| i.zoom_delta()) * (scroll * 0.004).exp();
            camera.distance = (camera.distance / zoom).clamp(0.5, 5000.0);
        }
        *camera != before
    }
}

/// All of the ground, from above and a corner.
fn overview(map: &Map, size: Vec2) -> Camera {
    let (mut low, mut high) = ([f32::INFINITY; 2], [f32::NEG_INFINITY; 2]);
    let mut xy: [Vec<f32>; 2] = Default::default();
    for (s, kind) in map.surfaces().surfaces().iter().zip(map.kinds()) {
        if *kind == Kind::Reached {
            xy[0].push(s.position.x as f32);
            xy[1].push(s.position.y as f32);
        }
    }
    for k in 0..2 {
        if let Some(all) = Some(&mut xy[k]).filter(|v| !v.is_empty()) {
            all.sort_unstable_by(f32::total_cmp);
            (low[k], high[k]) = (all[0], all[all.len() - 1]);
        } else {
            let corner = [map.surfaces().origin().x, map.surfaces().origin().y][k] as f32;
            let (w, h) = map.surfaces().size();
            let long = [w, h][k] as f32 * map.config().resolution as f32;
            (low[k], high[k]) = (corner, corner + long);
        }
    }
    let [bottom, top] = map.heights().map(|z| z as f32);
    let long = (high[0] - low[0]).hypot(high[1] - low[1]).max(3.0);
    Camera {
        target: Point::new(
            0.5 * (low[0] + high[0]),
            0.5 * (low[1] + high[1]),
            bottom + 0.25 * (top - bottom).min(long),
        ),
        yaw: -1.9,
        pitch: 0.85,
        distance: Camera::distance_for(0.52 * long, size),
    }
}

fn picture(map: &Map, drive: Option<&Recorded>, wanted: &Drawn) -> egui::ColorImage {
    let size = wanted.size;
    let eye = wanted.camera.eye(Vec2::new(size[0] as f32, size[1] as f32));
    let width = (size[1] as f32 / 420.0).max(1.0);
    let cut = wanted.cut.unwrap_or(f64::INFINITY);
    let mut world = Layer::new(size);

    // Fewer and larger pieces if there are too many.
    let surfaces = map.surfaces().surfaces();
    let most = PIECES[usize::from(wanted.fine)];
    let every = ((surfaces.len() as f64 / most as f64).sqrt().ceil() as i64).max(1);
    let cell = map.config().resolution;
    let origin = map.surfaces().origin();
    let half = (0.5 * cell * every as f64) as f32 * 1.02;
    let [bottom, top] = map.heights();
    for (s, kind) in surfaces.iter().zip(map.kinds()) {
        let p = s.position;
        let shown = |v: f64, from: f64| ((v - from) / cell).floor() as i64 % every == 0;
        if p.z > cut || every > 1 && !(shown(p.x, origin.x) && shown(p.y, origin.y)) {
            continue;
        }
        let color = match kind {
            Kind::Reached => REACHED,
            Kind::Apart => APART,
            Kind::Tight => TIGHT,
            Kind::Steep => STEEP,
        };
        // Higher ground is lighter, or storeys could not be told apart.
        let share = ((p.z - bottom) / (top - bottom).max(1.0)).clamp(0.0, 1.0) as f32;
        let color = Color32::BLACK.lerp_to_gamma(color, 0.78 + 0.22 * share);
        let p = point(p);
        let corner = |x: f32, y: f32| Point::new(p.x + x * half, p.y + y * half, p.z);
        let [a, b, c, d] = [
            corner(-1.0, -1.0),
            corner(1.0, -1.0),
            corner(1.0, 1.0),
            corner(-1.0, 1.0),
        ];
        world.solid(&eye, &[[a, b, c], [a, c, d]], color);
    }
    if wanted.dots {
        let every = if wanted.fine { 1 } else { 4 };
        for p in map.dots().iter().step_by(every).filter(|p| p.z <= cut) {
            let share = ((p.z - bottom) / (top - bottom).max(1.0)).clamp(0.0, 1.0) as f32;
            let k = usize::from(share > 0.5);
            let color = DOTS[k].lerp_to_gamma(DOTS[k + 1], 2.0 * share - k as f32);
            world.dot(&eye, &point(*p), 1.3 * width, color);
        }
    }

    // What is hidden shines through.
    let mut front = Layer::new(size);
    let raised = |p: Point3D| point(p) + Point::new(0.0, 0.0, 0.06);
    if let Some(way) = map.way() {
        for w in way.points().windows(2) {
            front.line(&eye, &raised(w[0]), &raised(w[1]), 3.0 * width, ROUTE);
        }
        if let Some(along) = wanted.along {
            let c = map.config();
            let shape = solid::of_geometry(&Geometry::Cylinder {
                radius: c.robot_radius,
                length: c.robot_height,
            });
            let p = way.at(along);
            let pose = Isometry3::translation(p.x, p.y, p.z + 0.5 * c.robot_height + 0.03);
            front.solid(&eye, &solid::moved(&shape, &pose), ROBOT);
        }
    }
    if let Some((drive, frame)) = drive.and_then(|d| Some((d, d.frame()?))) {
        for w in drive.ways[frame.way].windows(2) {
            front.line(&eye, &raised(w[0]), &raised(w[1]), 2.0 * width, ROUTE);
        }
        // Where it was so far, in pieces that can be seen.
        let piece = 0.002 * f64::from(wanted.camera.distance);
        let mut last = drive.frames[0].state.position;
        for f in &drive.frames[..=drive.cursor.min(drive.last())] {
            let p = f.state.position;
            if p.distance(&last) > piece {
                front.line(&eye, &raised(last), &raised(p), 4.0 * width, START);
                last = p;
            }
        }
        for p in &drive.seen[frame.seen] {
            front.dot(&eye, &point(*p), 3.0 * width, WRONG);
        }
        let c = map.config();
        let shape = solid::of_geometry(&Geometry::Cylinder {
            radius: c.robot_radius,
            length: c.robot_height,
        });
        let p = frame.state.position;
        let middle = p.z + 0.5 * c.robot_height + 0.03;
        let pose = Isometry3::translation(p.x, p.y, middle);
        front.solid(&eye, &solid::moved(&shape, &pose), ROBOT);
        let (sin, cos) = frame.state.yaw.sin_cos();
        let ahead = 2.2 * c.robot_radius;
        let nose = Point3D::new(p.x + ahead * cos, p.y + ahead * sin, middle);
        let from = Point3D::new(p.x, p.y, middle);
        front.line(&eye, &point(from), &point(nose), 3.0 * width, ROBOT);
    }
    let tall = 0.04 * wanted.camera.distance;
    let colors = [START, BETTER];
    for (p, color) in wanted.ends.iter().zip(colors) {
        if let Some(p) = p {
            let foot = point(*p);
            let head = foot + Point::new(0.0, 0.0, tall);
            front.line(&eye, &foot, &head, 3.0 * width, color);
            front.dot(&eye, &head, 9.0 * width, color);
        }
    }
    for p in &wanted.marks {
        let foot = point(*p);
        let head = foot + Point::new(0.0, 0.0, 1.6 * tall);
        front.line(&eye, &foot, &head, 3.0 * width, WRONG);
        front.dot(&eye, &foot, 9.0 * width, WRONG);
    }
    world.blend(&front, 1.0, 0.45);
    world.picture(BACKGROUND)
}

/// The ground that is seen at this place in the picture.
fn ground_at(
    map: &Map,
    camera: &Camera,
    size: Vec2,
    at: Vec2,
    cut: Option<f64>,
) -> Option<Point3D> {
    let (from, along) = camera.eye(size).ray(at);
    let half = 0.5 * map.config().resolution as f32 * 1.02;
    let cut = cut.unwrap_or(f64::INFINITY);
    let mut best: Option<(f32, Point3D)> = None;
    for s in map.surfaces().surfaces() {
        if s.position.z > cut {
            continue;
        }
        let p = point(s.position);
        let far = (p.z - from.z) / along.z;
        if !(far > 0.0 && far.is_finite()) || best.is_some_and(|b| b.0 < far) {
            continue;
        }
        let off = from + along * far - p;
        if off.x.abs() <= half && off.y.abs() <= half {
            best = Some((far, s.position));
        }
    }
    best.map(|b| b.1)
}

impl YourMapDemo {
    /// The picture. Returns the ground that was clicked on.
    pub(super) fn draw(&mut self, ui: &mut egui::Ui) -> Option<Point3D> {
        let rect = crate::ui_kit::fit_rect(ui, 0.72, 90.0);
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        self.view.rect = rect;
        let working = self.work.as_ref().map(super::Work::says);
        let Some(map) = &self.map else {
            ui.painter_at(rect).rect_filled(rect, 6.0, BACKGROUND);
            let text = working.unwrap_or("Open a file, or choose one of the examples.");
            crate::ui_kit::overlay_text(ui, rect, text);
            return None;
        };
        // Not if the click before was on a button.
        let turned = response.double_clicked() && self.view.clicked;
        if ui.input(|i| i.pointer.any_click()) {
            self.view.clicked = response.clicked();
        }
        if turned {
            self.view.camera = None;
        }
        let now = ui.input(|i| i.time);
        let robot = self
            .drive
            .as_ref()
            .and_then(|d| d.frame()?.state.position.into());
        if let (Some(camera), Some(p), true) = (&mut self.view.camera, robot, self.along_with) {
            camera.target = point(p);
            camera.distance = camera.distance.min(CLOSE);
        }
        if self.view.turn(ui, &response) || self.playing {
            self.view.moved = now;
        }
        // A hand rests for a moment now and then.
        let moves = now - self.view.moved < REST;
        let camera = *self
            .view
            .camera
            .get_or_insert_with(|| overview(map, rect.size()));
        let mut clicked = None;
        if response.clicked() && !turned {
            let at = response.interact_pointer_pos().map(|p| p - rect.min);
            clicked = at.and_then(|at| ground_at(map, &camera, rect.size(), at, self.view.cut));
        }
        if moves {
            // Once more when it is still.
            let rest = std::time::Duration::from_secs_f64(REST);
            ui.ctx().request_repaint_after(rest);
        }
        let sharp = 2.0 * ui.ctx().pixels_per_point();
        let most = PIXELS[usize::from(!moves)];
        let scale = (most / rect.area()).sqrt().min(sharp);
        let frame = self.drive.as_ref().and_then(Recorded::frame);
        let answer = self.drive.as_ref().and_then(Recorded::answer);
        let marks = match answer {
            Some(answer) => marks(&answer.ground, &answer.map),
            None => marks(&self.why, &self.faults),
        };
        let goal = |d: &Recorded| d.goals[d.frame()?.goal];
        let ends = match (&self.drive, frame) {
            (Some(drive), frame) => [frame.map(|f| f.state.position), goal(drive)],
            _ => [self.start, self.goal],
        };
        let wanted = Drawn {
            version: map.version,
            camera,
            size: [rect.width(), rect.height()].map(|v| (v * scale).max(1.0) as usize),
            fine: !moves,
            dots: self.view.dots,
            cut: self.view.cut,
            along: (self.playing || self.along > 0.0).then_some(self.along),
            drive: self.drive.as_ref().map(|d| (d.cursor, d.seen.len())),
            ends,
            marks: marks.iter().map(|m| m.0).collect(),
        };
        let texture = match self.view.drawn.take() {
            Some((drawn, texture)) if drawn == wanted => texture,
            old => {
                let image = picture(map, self.drive.as_ref(), &wanted);
                let options = egui::TextureOptions::LINEAR;
                match old {
                    Some((_, mut texture)) => {
                        texture.set(image, options);
                        texture
                    }
                    None => ui.ctx().load_texture("your_map", image, options),
                }
            }
        };
        let whole = Rect::from_min_max(Pos2::ZERO, egui::pos2(1.0, 1.0));
        ui.painter_at(rect)
            .image(texture.id(), rect, whole, Color32::WHITE);
        self.view.drawn = Some((wanted, texture));

        let from = if self.drive.is_some() {
            "robot"
        } else {
            "start"
        };
        let ends = [(ends[0], from, START), (ends[1], "goal", BETTER)];
        let ends = ends
            .into_iter()
            .filter_map(|(p, text, color)| Some((p?, text.to_owned(), color, 0.04)));
        let wrong = marks.into_iter().map(|(p, text)| (p, text, WRONG, 0.064));
        let labels = wrong.chain(ends).map(|(p, text, color, up)| {
            let above = Point::new(0.0, 0.0, up * camera.distance);
            (point(p) + above, text, color)
        });
        label(ui, rect, &camera, labels.collect());
        if let Some(text) = working {
            crate::ui_kit::overlay_text(ui, rect, text);
        }
        ui.add_space(6.0);
        crate::ui_kit::legend(
            ui,
            &[
                (REACHED, "it gets there"),
                (APART, "room, but no way there"),
                (TIGHT, "too close to an edge or wall"),
                (STEEP, "too steep"),
            ],
        );
        let mut caption = self.title.clone();
        if self.drive.is_some() {
            caption += " · blue: where it was, yellow: its way, red: obstacles in the last scan";
        }
        if let Some([x, y]) = map.corner {
            caption += &format!(" · coordinates count from ({x:.0}, {y:.0})");
        }
        crate::ui_kit::hint(
            ui,
            &format!("{caption} · drag to turn, right-drag or two fingers to move, scroll to zoom, double-click to see all"),
        );
        clicked
    }
}

fn label(ui: &egui::Ui, rect: Rect, camera: &Camera, texts: Vec<(Point, String, Color32)>) {
    let eye = camera.eye(rect.size());
    let painter = ui.painter_at(rect);
    let mut taken: Vec<Rect> = Vec::new();
    for (at, text, color) in texts {
        let Some(at) = eye.place(&at) else { continue };
        let at = rect.min + at.to_vec2();
        if !rect.contains(at) {
            continue;
        }
        let font = egui::FontId::proportional(13.0);
        let galley = painter.layout_no_wrap(text, font, color);
        let mut place = Rect::from_min_size(at + Vec2::new(12.0, -8.0), galley.size()).expand(4.0);
        // Within the picture, and below those before.
        place = place.translate(Vec2::new((rect.right() - place.right()).min(0.0), 0.0));
        while let Some(other) = taken.iter().find(|t| t.intersects(place)) {
            place = place.translate(Vec2::new(0.0, other.bottom() - place.top() + 1.0));
        }
        painter.line_segment([at, place.clamp(at)], Stroke::new(1.0_f32, color));
        painter.rect_filled(place, 4.0, Color32::from_black_alpha(185));
        painter.galley(place.min + Vec2::splat(4.0), galley, color);
        taken.push(place);
    }
}

#[cfg(test)]
impl YourMapDemo {
    pub fn picture(&self, size: [usize; 2]) -> egui::ColorImage {
        let map = self.map.as_ref().unwrap();
        picture(
            map,
            self.drive.as_ref(),
            &Drawn {
                version: 0,
                camera: overview(map, Vec2::new(size[0] as f32, size[1] as f32)),
                size,
                fine: true,
                dots: true,
                cut: self.view.cut,
                along: (self.along > 0.0).then_some(self.along),
                drive: None,
                ends: [self.start, self.goal],
                marks: marks(&self.why, &self.faults).iter().map(|m| m.0).collect(),
            },
        )
    }

    /// Clicks where a place is seen in the whole picture.
    pub fn click(&self, p: Point3D) -> Option<Point3D> {
        let (map, size) = (self.map.as_ref()?, Vec2::new(900.0, 640.0));
        let camera = overview(map, size);
        let at = camera.eye(size).place(&point(p))?;
        ground_at(map, &camera, size, at.to_vec2(), self.view.cut)
    }
}
