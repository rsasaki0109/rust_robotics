//! Draws the arm and all around it.

use std::rc::Rc;

use egui::{Color32, Pos2, Rect, Sense, Stroke, Vec2};
use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::PlanningScene;

use super::case::{Case, Path, Stage, Still};
use super::raster::{Camera, Eye, Layer};
use super::solid::{self, Point, Triangle};
use super::{PlanReplayDemo, Show};

pub const WRONG: Color32 = Color32::from_rgb(255, 120, 110);
const BETTER: Color32 = Color32::from_rgb(90, 215, 130);
const GOAL: Color32 = Color32::from_rgb(200, 140, 255);
const TRAIL: Color32 = Color32::from_rgb(90, 170, 255);
const ARM: [Color32; 2] = [
    Color32::from_rgb(198, 212, 226),
    Color32::from_rgb(140, 178, 205),
];
const HELD: Color32 = Color32::from_rgb(255, 200, 70);
const OBJECT: Color32 = Color32::from_rgb(142, 124, 98);
/// An object that is touched.
const TOUCHED: Color32 = Color32::from_rgb(190, 108, 72);
const BODY_WRONG: Color32 = Color32::from_rgb(255, 78, 66);
const GRID: Color32 = Color32::from_rgb(46, 54, 66);
const BACKGROUND: Color32 = Color32::from_rgb(14, 17, 23);

/// Motions need a little more room than states \[m\], see `is_motion_valid`.
pub const ROOM: f64 = 1.5e-4;
/// Most pixels that are drawn while something moves, and when all is still.
const PIXELS: [f32; 2] = [0.35e6, 1.6e6];

type Solid = Rc<Vec<Triangle>>;

/// Shapes of a scene as triangles.
pub struct Bodies {
    /// By link, in its frame: while something moves, and when all is still.
    links: Vec<[Solid; 2]>,
    held: Vec<Solid>,
    objects: Vec<Solid>,
    /// Length of the arm when stretched \[m\].
    reach: f32,
}

impl Bodies {
    /// What is as in the stage before is taken from there.
    pub fn new(scene: &PlanningScene, before: Option<&Stage>) -> Self {
        let chain = scene.chain();
        let link = |k: usize| {
            let shapes = chain.link_geometry(k);
            let same = before.filter(|b| b.scene.chain().link_geometry(k) == shapes);
            if let Some(before) = same {
                return before.bodies.links[k].clone();
            }
            let each = shapes
                .iter()
                .map(|s| solid::moved(&solid::of_geometry(&s.geometry), &s.origin));
            let all: Vec<Triangle> = each.flatten().collect();
            let fine = solid::coarse(&all, 20_000, [400.0, 100.0]);
            let quick = solid::coarse(&fine, 2_500, [80.0, 32.0]);
            [quick, fine].map(Rc::new)
        };
        let object = |o: &rust_robotics::manipulation::WorldObject| {
            let same = before.and_then(|b| {
                let there = b.scene.objects().iter().position(|p| p == o)?;
                Some(b.bodies.objects[there].clone())
            });
            same.unwrap_or_else(|| Rc::new(solid::moved(&solid::of_shape(&o.shape), &o.pose)))
        };
        let rest = vec![0.0; chain.dof()];
        let poses = chain.link_poses(&rest);
        let steps = poses.windows(2);
        let steps = steps.map(|p| (p[1].translation.vector - p[0].translation.vector).norm());
        Self {
            links: (0..poses.len()).map(link).collect(),
            held: (scene.held_objects(&rest).iter())
                .map(|h| Rc::new(solid::of_shape(&h.shape)))
                .collect(),
            objects: scene.objects().iter().map(object).collect(),
            reach: (steps.sum::<f64>() as f32).max(0.05),
        }
    }
}

/// All that a picture depends on.
#[derive(Debug, Clone, PartialEq)]
struct Drawn {
    case: u64,
    stage: usize,
    state: Vec<f64>,
    show: Show,
    camera: Camera,
    size: [usize; 2],
    fine: bool,
}

#[derive(Default)]
pub struct View {
    /// None: all is in sight.
    camera: Option<Camera>,
    /// The goal can be dragged. By how much it was in this frame \[m\].
    pub movable: bool,
    pub moved: Option<Vector3<f64>>,
    grabbed: bool,
    /// Where the goal is on the page.
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub shown: Option<Pos2>,
    drawn: Option<(Drawn, egui::TextureHandle)>,
}

impl View {
    /// All is in sight again.
    pub fn reset(&mut self) {
        self.camera = None;
    }

    #[cfg(target_arch = "wasm32")]
    pub fn yaw(&self) -> f32 {
        self.camera.map_or(0.0, |c| c.yaw)
    }
}

pub fn touching(case: &Case, still: &Still) -> Vec<String> {
    let pairs = case.touching(still);
    let each = pairs.iter();
    each.map(|(a, b)| format!("{a} touches {b}")).collect()
}

pub fn reach(case: &Case) -> f32 {
    case.stages[0].bodies.reach
}

/// Links and named held objects where they are in a state.
type InPlace = (Vec<Vec<Triangle>>, Vec<(String, Vec<Triangle>)>);

fn in_place(case: &Case, still: &Still, fine: bool) -> InPlace {
    let Stage { scene, bodies } = &case.stages[still.stage];
    let q = &still.q;
    let poses = scene.chain().link_poses(q);
    let links = bodies.links.iter().map(|l| &l[usize::from(fine)]);
    let links = links.zip(&poses);
    let held = scene.held_objects(q);
    let held = held.iter().zip(&bodies.held);
    (
        links.map(|(link, pose)| solid::moved(link, pose)).collect(),
        held.map(|(h, shape)| (h.name.clone(), solid::moved(shape, &h.pose)))
            .collect(),
    )
}

/// Places that are not so far off that all else would be too small.
fn near(case: &Case, pose: Option<Isometry3<f64>>) -> Option<Isometry3<f64>> {
    pose.filter(|p| p.translation.vector.norm() < 3.0 * f64::from(reach(case)))
}

/// Sees the arm at both ends, the goal and what is around.
fn overview(case: &Case, size: Vec2) -> Camera {
    let mut points: Vec<Point> = Vec::new();
    let first = &case.goals[0];
    for still in [&case.start, first] {
        let (links, held) = in_place(case, still, false);
        points.extend(links.iter().flatten().flatten());
        points.extend(held.iter().flat_map(|h| &h.1).flatten());
    }
    if let Some(path) = &case.path {
        // The way of the tool, or it would leave the picture.
        for k in 0..=20 {
            let (stage, q) = path.at(path.end() * f64::from(k) / 20.0);
            let tool = case.stages[stage].scene.chain().forward_kinematics(&q);
            points.push(tool.translation.vector.cast());
        }
    }
    for pose in [first.goal, first.better] {
        points.extend(near(case, pose).map(|p| p.translation.vector.cast::<f32>()));
    }
    // Of what is large, only what is near.
    let most = 1.1 * reach(case);
    let objects = case.stages[0].bodies.objects.iter();
    let objects = objects.flat_map(|o| o.iter()).flatten();
    points.extend(objects.map(|p| p.map(|v| v.clamp(-most, most))));
    let first = points.first().copied().unwrap_or_default();
    let ends = points
        .iter()
        .fold((first, first), |(low, high), p| (low.inf(p), high.sup(p)));
    let radius = ((ends.1 - ends.0).norm() / 2.0).max(0.1);
    let mut camera = Camera {
        target: (ends.0 + ends.1) / 2.0,
        yaw: -0.95,
        pitch: 0.42,
        distance: 1.05 * Camera::distance_for(radius, size),
    };
    // Nearer as long as all stays in the picture, with room for names.
    let inner = Rect::from_min_size(Pos2::ZERO, size).shrink2(size * 0.08);
    for _ in 0..30 {
        let nearer = Camera {
            distance: 0.95 * camera.distance,
            ..camera
        };
        let eye = nearer.eye(size);
        let inside = |p: &Point| eye.place(p).is_some_and(|p| inner.contains(p));
        if !points.iter().all(inside) {
            break;
        }
        camera = nearer;
    }
    camera
}

/// An arrow along the tool, with its two other axes.
fn marker(
    layer: &mut Layer,
    eye: &Eye,
    pose: &Isometry3<f64>,
    length: f32,
    width: f32,
    c: Color32,
) {
    let at = |x: f32, y: f32, z: f32| -> Point {
        let p = pose * nalgebra::Point3::from(Vector3::new(x, y, z).cast::<f64>());
        p.coords.cast()
    };
    let l = length;
    let origin = at(0.0, 0.0, 0.0);
    // The tool comes along its z axis: the arrow ends at the goal.
    let (back, side) = (-0.35 * l, 0.16 * l);
    for (from, to) in [
        (at(0.0, 0.0, -1.4 * l), origin),
        (at(side, 0.0, back), origin),
        (at(-side, 0.0, back), origin),
        (at(0.0, side, back), origin),
        (at(0.0, -side, back), origin),
        (at(-0.5 * l, 0.0, 0.0), at(0.5 * l, 0.0, 0.0)),
        (at(0.0, -0.25 * l, 0.0), at(0.0, 0.25 * l, 0.0)),
    ] {
        layer.line(eye, &from, &to, width, c);
    }
}

/// The state shown, and the other end faintly.
fn picture(
    case: &Case,
    still: &Still,
    show: Show,
    camera: &Camera,
    size: [usize; 2],
    fine: bool,
) -> egui::ColorImage {
    let eye = camera.eye(Vec2::new(size[0] as f32, size[1] as f32));
    let width = (size[1] as f32 / 330.0).max(1.0);
    let pairs = case.touching(still);
    let wrong = |name: &str| pairs.iter().any(|(a, b)| a == name || b == name);
    let Stage { scene, bodies } = &case.stages[still.stage];
    let reach = reach(case);

    let mut world = Layer::new(size);
    let step = if reach > 0.4 { 0.2 } else { 0.05 };
    let most = (1.5 * reach / step).ceil();
    for k in -(most as i32)..=most as i32 {
        let (a, b) = (k as f32 * step, most * step);
        for (from, to) in [([a, -b], [a, b]), ([-b, a], [b, a])] {
            let [from, to] = [from, to].map(|p| Point::new(p[0], p[1], 0.0));
            world.line(&eye, &from, &to, 0.6 * width, GRID);
        }
    }
    for (object, shape) in scene.objects().iter().zip(&bodies.objects) {
        let color = if wrong(&object.name) { TOUCHED } else { OBJECT };
        world.solid(&eye, shape, color);
    }

    let arm = |layer: &mut Layer, still: &Still, marked: bool| {
        let (links, held) = in_place(case, still, fine);
        let names = scene.chain().link_names();
        let shaped = links.iter().zip(names).filter(|(link, _)| !link.is_empty());
        for (k, (link, name)) in shaped.enumerate() {
            let bad = marked && wrong(name);
            layer.solid(&eye, link, if bad { BODY_WRONG } else { ARM[k % 2] });
        }
        for (name, shape) in &held {
            let bad = marked && wrong(name);
            layer.solid(&eye, shape, if bad { BODY_WRONG } else { HELD });
        }
    };
    let other = match show {
        Show::Start => case.goals[0].clone(),
        Show::Goal(_) => case.start.clone(),
        Show::Path => case.state(show, f64::INFINITY),
    };
    let mut ghost = Layer::new(size);
    arm(&mut ghost, &other, false);
    world.blend(&ghost, 0.28, 0.08);

    // What is hidden shines through, or a hand inside a table would be gone.
    let mut front = Layer::new(size);
    arm(&mut front, still, true);
    if let (Show::Path, Some(path)) = (show, &case.path) {
        let steps = 120;
        let tool = |k: usize| -> Point {
            let (_, q) = path.at(path.end() * k as f64 / f64::from(steps));
            let tool = scene.chain().forward_kinematics(&q);
            tool.translation.vector.cast()
        };
        let mut before = tool(0);
        for k in 1..=steps as usize {
            let next = tool(k);
            front.line(&eye, &before, &next, 1.6 * width, TRAIL);
            before = next;
        }
    }
    world.blend(&front, 1.0, 0.4);
    let mut marks = Layer::new(size);
    let length = 0.13 * reach;
    let goal = near(case, still.goal);
    if let Some(goal) = &goal {
        marker(&mut marks, &eye, goal, length, 2.0 * width, GOAL);
    }
    if let Some(there) = near(case, still.better) {
        marker(&mut marks, &eye, &there, length, 2.0 * width, BETTER);
        if let Some(goal) = goal {
            let [a, b] = [goal, there].map(|p| p.translation.vector.cast());
            marks.line(&eye, &a, &b, width, BETTER);
        }
    }
    world.blend(&marks, 1.0, 0.75);
    world.picture(BACKGROUND)
}

#[cfg(test)]
pub fn picture_of(case: &Case, show: Show, size: [usize; 2]) -> egui::ColorImage {
    let camera = overview(case, Vec2::new(size[0] as f32, size[1] as f32));
    picture(case, &case.state(show, 0.0), show, &camera, size, true)
}

/// For a picture of a path that is moving, and of how many triangles.
#[cfg(test)]
pub fn time_to_draw(case: &Case, size: [usize; 2]) -> (std::time::Duration, usize) {
    let camera = overview(case, Vec2::new(size[0] as f32, size[1] as f32));
    let clock = web_time::Instant::now();
    let still = case.state(Show::Path, 0.5);
    picture(case, &still, Show::Path, &camera, size, false);
    let links = case.stages[0].bodies.links.iter();
    (clock.elapsed(), links.map(|l| l[0].len()).sum())
}

impl PlanReplayDemo {
    pub(super) fn draw(&mut self, ui: &mut egui::Ui) {
        let rect = crate::ui_kit::fit_rect(ui, 0.72, 150.0);
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        let Some(case) = &self.case else {
            ui.painter_at(rect).rect_filled(rect, 6.0, BACKGROUND);
            let text = self.error.as_deref().unwrap_or(self.waiting);
            crate::ui_kit::overlay_text(ui, rect, text);
            return;
        };
        let still = case.state(self.show, self.clock);

        let moves = self.pull(ui, rect, &response) || self.turn(ui, rect, &response);
        let Some(case) = &self.case else { return };
        let camera = *self
            .view
            .camera
            .get_or_insert_with(|| overview(case, rect.size()));
        let fine = !moves && !self.playing;
        let most = PIXELS[usize::from(fine)];
        if moves {
            // Once more when it is still.
            ui.ctx().request_repaint();
        }
        let sharp = 2.0 * ui.ctx().pixels_per_point();
        let scale = (most / rect.area()).sqrt().min(sharp);
        let size = [rect.width(), rect.height()].map(|v| (v * scale).max(1.0) as usize);
        let wanted = Drawn {
            case: case.id,
            stage: still.stage,
            state: still.q.clone(),
            show: self.show,
            camera,
            size,
            fine,
        };
        let texture = match self.view.drawn.take() {
            Some((drawn, texture)) if drawn == wanted => texture,
            old => {
                let image = picture(case, &still, self.show, &camera, size, fine);
                let options = egui::TextureOptions::LINEAR;
                match old {
                    Some((_, mut texture)) => {
                        texture.set(image, options);
                        texture
                    }
                    None => ui.ctx().load_texture("plan_replay", image, options),
                }
            }
        };
        let whole = Rect::from_min_max(Pos2::ZERO, egui::pos2(1.0, 1.0));
        ui.painter_at(rect)
            .image(texture.id(), rect, whole, Color32::WHITE);
        self.view.drawn = Some((wanted, texture));
        labels(ui, rect, case, &still, &camera);
        if self.next.is_some() {
            crate::ui_kit::overlay_text(ui, rect, "Planning again…");
        }

        let caption = self.caption(case, &still);
        ui.add_space(6.0);
        self.transport(ui);
        ui.label(caption);
        crate::ui_kit::legend(
            ui,
            &[
                (BODY_WRONG, "touches"),
                (TOUCHED, "is touched"),
                (GOAL, "goal of the tool"),
                (BETTER, "would work"),
                (TRAIL, "way of the tool"),
            ],
        );
    }

    /// Takes the goal along; whether it is held.
    fn pull(&mut self, ui: &egui::Ui, rect: Rect, response: &egui::Response) -> bool {
        /// Around the goal \[points\].
        const NEAR: f32 = 34.0;
        let view = &mut self.view;
        view.moved = None;
        let (true, Some(camera), Some(case)) = (view.movable, view.camera, &self.case) else {
            return false;
        };
        let goal = &case.goals[0];
        let tool = || case.stages[0].scene.chain().forward_kinematics(&goal.q);
        let at: Point = goal.goal.unwrap_or_else(tool).translation.vector.cast();
        let shown = camera.eye(rect.size()).place(&at);
        let shown = shown.map(|at| rect.min + at.to_vec2());
        view.shown = shown;
        let over = |p: Option<Pos2>| {
            let away = p.zip(shown).map(|(p, at)| p.distance(at));
            away.is_some_and(|away| away < NEAR)
        };
        let primary = egui::PointerButton::Primary;
        if response.drag_started_by(primary) {
            view.grabbed = over(ui.input(|i| i.pointer.press_origin()));
        }
        view.grabbed &= response.dragged_by(primary);
        if view.grabbed || over(response.hover_pos()) {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Move);
        }
        if view.grabbed && response.drag_delta() != Vec2::ZERO {
            let by = camera.drag(&at, response.drag_delta(), rect.height());
            view.moved = Some(by.cast());
        }
        view.grabbed
    }

    /// Turns the camera; whether it moved.
    fn turn(&mut self, ui: &egui::Ui, rect: Rect, response: &egui::Response) -> bool {
        if response.double_clicked() {
            self.view.camera = None;
            return true;
        }
        let Some(camera) = &mut self.view.camera else {
            return true;
        };
        let before = *camera;
        let by = response.drag_delta();
        let aside = ui.input(|i| i.modifiers.shift);
        if aside
            || response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
        {
            camera.pan(by, rect.height());
        } else {
            camera.yaw -= by.x * 0.008;
            camera.pitch = (camera.pitch + by.y * 0.008).clamp(-1.5, 1.5);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let zoom = ui.input(|i| i.zoom_delta()) * (scroll * 0.004).exp();
            camera.distance = (camera.distance / zoom).clamp(0.1, 60.0);
        }
        *camera != before
    }

    fn caption(&self, case: &Case, still: &Still) -> String {
        let touching = touching(case, still);
        if case.is_task() && matches!(self.show, Show::Path | Show::Goal(_)) {
            // That says already what touches.
            return format!("{} · {}", self.title, still.text);
        }
        let touching = match touching.len() {
            0 => "nothing touches".to_owned(),
            1..=3 => touching.join(", "),
            n => format!("{} and {} more", touching[..3].join(", "), n - 3),
        };
        let kept = case
            .kept(still)
            .map_or(String::new(), |k| format!(" · {k}"));
        format!("{} · {} · {touching}{kept}", self.title, still.text)
    }

    /// Which state to look at.
    fn transport(&mut self, ui: &mut egui::Ui) {
        let Some(case) = &self.case else { return };
        let postures = case.goals.len();
        let end = case.path.as_ref().map(Path::end);
        let (goal_name, other_name) = match (case.is_task(), end) {
            (true, None) => ("Failure", "Other way"),
            (true, Some(_)) => ("End", "Other way"),
            _ => ("Goal", "Other posture"),
        };
        ui.horizontal_wrapped(|ui| {
            let start = ui.selectable_label(self.show == Show::Start, "Start");
            self.place("start", &start);
            if start.clicked() {
                (self.show, self.playing) = (Show::Start, false);
            }
            let at = match self.show {
                Show::Goal(k) => Some(k),
                _ => None,
            };
            let goal = ui.selectable_label(at.is_some(), goal_name);
            self.place("goal", &goal);
            if goal.clicked() {
                (self.show, self.playing) = (Show::Goal(at.unwrap_or(0)), false);
            }
            if let (Some(k), true) = (at, postures > 1) {
                let next = ui.button(format!("{other_name} ({}/{postures})", k + 1));
                self.place("posture", &next);
                if next.clicked() {
                    self.show = Show::Goal((k + 1) % postures);
                }
            }
            if let Some(end) = end {
                let path = ui.selectable_label(self.show == Show::Path, "Path");
                self.place("path", &path);
                let label = if self.playing {
                    "⏸ Pause"
                } else {
                    "▶ Play"
                };
                let play = ui.button(label);
                self.place("play", &play);
                if path.clicked() {
                    self.show = Show::Path;
                }
                if play.clicked() {
                    self.playing = !self.playing;
                    self.show = Show::Path;
                    if self.clock >= end {
                        self.clock = 0.0;
                    }
                }
            }
        });
        if let Some(end) = end {
            // Of its own, as wide as there is room.
            ui.spacing_mut().slider_width = (ui.available_width() - 16.0).clamp(80.0, 600.0);
            let slider = egui::Slider::new(&mut self.clock, 0.0..=end).show_value(false);
            let slider = ui.add(slider);
            self.place("slider", &slider);
            if slider.dragged() || slider.changed() {
                (self.show, self.playing) = (Show::Path, false);
            }
        }
    }

    /// Where each joint is between its limits.
    pub(super) fn joints(&self, ui: &mut egui::Ui) {
        let Some(case) = &self.case else { return };
        crate::ui_kit::section(ui, "JOINTS");
        let still = case.state(self.show, self.clock);
        let (chain, q) = (case.stages[still.stage].scene.chain(), still.q);
        for (joint, &v) in chain.joints().iter().zip(&q) {
            let (rect, response) =
                ui.allocate_exact_size(Vec2::new(ui.available_width(), 17.0), Sense::hover());
            let painter = ui.painter_at(rect);
            let beyond = v < joint.lower - 1e-9 || v > joint.upper + 1e-9;
            let color = if beyond { WRONG } else { ARM[1] };
            let font = egui::FontId::proportional(12.5);
            let text = painter.layout_no_wrap(joint.name.clone(), font.clone(), color);
            let middle = rect.center().y;
            painter.galley(
                egui::pos2(rect.left(), middle - text.size().y / 2.0),
                text,
                color,
            );
            let turns = joint.lower.is_finite() && joint.upper.is_finite() && !joint.continuous;
            let bar = egui::Rangef::new(rect.left() + 0.42 * rect.width(), rect.right() - 52.0);
            if turns && bar.span() > 10.0 {
                let share = (v - joint.lower) / (joint.upper - joint.lower);
                let x = bar.min + bar.span() * share.clamp(-0.04, 1.04) as f32;
                painter.hline(bar, middle, Stroke::new(3.0_f32, GRID));
                painter.circle_filled(egui::pos2(x, middle), 4.5, color);
            }
            let end = egui::pos2(rect.right(), middle);
            let value = format!("{v:.2}");
            painter.text(end, egui::Align2::RIGHT_CENTER, value, font, color);
            let unit = if joint.prismatic { "m" } else { "rad" };
            response.on_hover_text(format!(
                "{}: {v:.4} {unit}, from {:.4} to {:.4}",
                joint.name, joint.lower, joint.upper
            ));
        }
    }
}

/// Says at the bodies what they touch, and which marks are goals.
fn labels(ui: &egui::Ui, rect: Rect, case: &Case, still: &Still, camera: &Camera) {
    let eye = camera.eye(rect.size());
    let mut texts: Vec<(Point, String, Color32)> = Vec::new();
    let mut by_body: Vec<(String, Vec<String>)> = Vec::new();
    for (first, second) in case.touching(still) {
        match by_body.iter_mut().find(|b| b.0 == first) {
            Some(body) => body.1.push(second),
            None => by_body.push((first, vec![second])),
        }
    }
    let (links, held) = match by_body.is_empty() {
        true => Default::default(),
        false => in_place(case, still, false),
    };
    let names = case.stages[still.stage].scene.chain().link_names();
    let named = names.iter().map(|n| &n[..]).zip(&links);
    let bodies: Vec<_> = named.chain(held.iter().map(|h| (&h.0[..], &h.1))).collect();
    for (first, seconds) in by_body.iter().take(4) {
        let body = bodies.iter().find(|b| b.0 == first);
        let Some((_, body)) = body.filter(|b| !b.1.is_empty()) else {
            continue;
        };
        let sum: Point = body.iter().flatten().sum();
        let middle = sum / (3 * body.len()) as f32;
        let text = format!("{first} touches {}", seconds.join(", "));
        texts.push((middle, text, WRONG));
    }
    let goals = [
        (still.goal, "goal", GOAL),
        (still.better, "would work", BETTER),
    ];
    for (pose, text, color) in goals {
        if let Some(pose) = near(case, pose) {
            let above = pose * nalgebra::Point3::new(0.0, 0.0, -0.2 * f64::from(reach(case)));
            texts.push((above.coords.cast(), text.to_owned(), color));
        }
    }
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
        let mut place = Rect::from_min_size(at + Vec2::new(16.0, -8.0), galley.size()).expand(4.0);
        // Within the picture, and below those before.
        place = place.translate(Vec2::new((rect.right() - place.right()).min(0.0), 0.0));
        while let Some(other) = taken.iter().find(|t| t.intersects(place)) {
            place = place.translate(Vec2::new(0.0, other.bottom() - place.top() + 1.0));
        }
        let near = place.clamp(at);
        painter.line_segment([at, near], Stroke::new(1.0_f32, color));
        painter.rect_filled(place, 4.0, Color32::from_black_alpha(185));
        painter.galley(place.min + Vec2::splat(4.0), galley, color);
        taken.push(place);
    }
}
