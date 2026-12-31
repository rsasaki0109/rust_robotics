//! The pictures beside the world: what the cameras and the lidar see, and what the
//! controller asks for and gets.

use egui::{pos2, Color32, Pos2, Rect, Stroke, Vec2};
use nalgebra::Isometry3;
use rust_robotics::manipulation::KinematicChain;
use rust_robotics_core::Point3D;

use super::errand::{edges, in_picture, look, scan, Moment, DT};
use super::shaded;
use super::view::{by_height, color, BACKGROUND, FOUND, HAND, LANDING, WAY};

/// Pixels of a camera.
const PIXELS: [usize; 2] = [144, 96];
/// Far enough to be black in the picture of distances \[m\].
const FAR: f32 = 6.0;
/// Around the robot, in the picture from above \[m\].
const AROUND: f32 = 4.5;
/// So long the curves go back \[s\].
const BACK: f64 = 12.0;
const ASKED: Color32 = Color32::from_rgb(255, 176, 80);
const DONE: Color32 = Color32::from_rgb(110, 190, 255);
const FAINT: Color32 = Color32::from_rgb(52, 60, 72);
const TEXT: Color32 = Color32::from_rgb(196, 204, 214);
/// Of the joints of the arm.
const JOINTS: [Color32; 6] = [
    Color32::from_rgb(255, 122, 26),
    Color32::from_rgb(255, 205, 70),
    Color32::from_rgb(120, 220, 120),
    Color32::from_rgb(80, 200, 230),
    Color32::from_rgb(130, 140, 255),
    Color32::from_rgb(240, 120, 210),
];

#[derive(Default)]
pub struct Panels {
    /// Of which moment.
    scan: Option<(usize, Vec<Point3D>)>,
    seen: Option<(usize, bool, [egui::TextureHandle; 2])>,
}

fn title(ui: &egui::Ui, rect: Rect, text: &str) {
    let font = egui::FontId::proportional(12.0);
    let galley = ui
        .painter()
        .layout(text.to_owned(), font, TEXT, rect.width() - 12.0);
    let at = rect.min + Vec2::new(6.0, 4.0);
    let behind = Rect::from_min_size(at, galley.size()).expand(3.0);
    ui.painter()
        .rect_filled(behind, 3.0, Color32::from_black_alpha(150));
    ui.painter().galley(at, galley, TEXT);
}

impl Panels {
    pub fn forget(&mut self) {
        (self.scan, self.seen) = (None, None);
    }

    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub fn points(&self) -> usize {
        self.scan.as_ref().map_or(0, |s| s.1.len())
    }

    /// Of the lidar, which turns five times in a second.
    pub fn scan(&mut self, at: usize, m: &Moment) -> &Vec<Point3D> {
        let turn = at / 4;
        if self.scan.as_ref().map_or(true, |s| s.0 != turn) {
            self.scan = Some((turn, scan(m)));
        }
        &self.scan.as_ref().expect("just taken").1
    }

    /// Colours and distances.
    pub fn camera(
        &mut self,
        ui: &egui::Ui,
        rect: Rect,
        at: usize,
        m: &Moment,
        pose: &Isometry3<f64>,
        hand: bool,
    ) {
        let picture = at / 2;
        let old = self
            .seen
            .as_ref()
            .map_or(true, |s| (s.0, s.1) != (picture, hand));
        if old {
            let seen = look(m, pose, PIXELS);
            let colors = seen
                .iter()
                .map(|(kind, bright, _)| shaded(color(*kind), *bright));
            let far = seen.iter().map(|(_, _, away)| {
                // Near is bright.
                let near = (1.0 - away / FAR).clamp(0.0, 1.0);
                Color32::from_rgb(20, 10, 60).lerp_to_gamma(by_height(f64::from(near)), near)
            });
            let images = [colors.collect(), far.collect()].map(|pixels| egui::ColorImage {
                size: PIXELS,
                pixels,
            });
            let [a, b] = images;
            let options = egui::TextureOptions::LINEAR;
            match &mut self.seen {
                Some((old, by, [colors, far])) => {
                    (*old, *by) = (picture, hand);
                    colors.set(a, options);
                    far.set(b, options);
                }
                None => {
                    let load = |name: &str, image| ui.ctx().load_texture(name, image, options);
                    let both = [load("fetch_colors", a), load("fetch_far", b)];
                    self.seen = Some((picture, hand, both));
                }
            }
        }
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4.0, BACKGROUND);
        let Some((_, _, textures)) = &self.seen else {
            return;
        };
        // Beside one another, or below where that makes them larger.
        let aspect = PIXELS[0] as f32 / PIXELS[1] as f32;
        let beside = rect.width() > aspect * rect.height();
        let cells = if beside {
            let middle = rect.center().x;
            [rect.with_max_x(middle - 1.0), rect.with_min_x(middle + 1.0)]
        } else {
            let middle = rect.center().y;
            [rect.with_max_y(middle - 1.0), rect.with_min_y(middle + 1.0)]
        };
        let name = if hand { "Hand camera" } else { "Head camera" };
        for ((texture, cell), text) in textures.iter().zip(cells).zip([name, "Distance"]) {
            // Fills its place, cut at the edges.
            let shape = cell.width() / cell.height() / aspect;
            let (u, v) = if shape > 1.0 {
                (1.0, 1.0 / shape)
            } else {
                (shape, 1.0)
            };
            let part = Rect::from_center_size(pos2(0.5, 0.5), Vec2::new(u, v));
            painter.image(texture.id(), cell, part, Color32::WHITE);
            let painter = ui.painter_at(cell);
            let place = |p: [f64; 2]| {
                let share = Vec2::new(p[0] as f32, p[1] as f32)
                    / Vec2::new(PIXELS[0] as f32, PIXELS[1] as f32);
                cell.min + (share - part.min.to_vec2()) / part.size() * cell.size()
            };
            for [a, b] in m.found.iter().flat_map(edges) {
                let ends = [a, b].map(|p| in_picture(pose, PIXELS, &p).map(place));
                if let [Some(a), Some(b)] = ends {
                    painter.line_segment([a, b], Stroke::new(1.5_f32, FOUND));
                }
            }
            title(ui, cell, text);
        }
    }

    /// The lidar and the plan from above, the robot looking up.
    pub fn above(&self, ui: &egui::Ui, rect: Rect, m: &Moment, scan: &[Point3D]) {
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4.0, BACKGROUND);
        let scale = 0.5 * rect.width().max(rect.height()) / AROUND;
        let here = m.stance.position;
        let (sin, cos) = m.stance.yaw.sin_cos();
        let place = |p: &Point3D| -> Pos2 {
            let (dx, dy) = (p.x - here.x, p.y - here.y);
            let (ahead, left) = (dx * cos + dy * sin, dy * cos - dx * sin);
            rect.center() + Vec2::new(-left as f32, -ahead as f32) * scale
        };
        for ring in 1..=4 {
            let stroke = Stroke::new(1.0_f32, FAINT);
            painter.circle_stroke(rect.center(), ring as f32 * scale, stroke);
        }
        for p in scan {
            let up = p.z - here.z;
            // The ground is faint.
            let color = by_height(up / 1.8);
            let color = if up < 0.08 {
                color.gamma_multiply(0.35)
            } else {
                color
            };
            let at = place(p);
            if rect.contains(at) {
                painter.rect_filled(Rect::from_center_size(at, Vec2::splat(2.0)), 0.0, color);
            }
        }
        let way: Vec<Pos2> = m.way.iter().map(place).collect();
        let color = if m.by_hand { HAND } else { WAY };
        painter.line(way, Stroke::new(2.0_f32, color));
        let corner = |x: f64, y: f64| {
            let (x, y) = (here.x + x * cos - y * sin, here.y + x * sin + y * cos);
            place(&Point3D::new(x, y, 0.0))
        };
        let mut body = vec![
            corner(0.33, 0.12),
            corner(0.33, -0.12),
            corner(-0.33, -0.12),
            corner(-0.33, 0.12),
        ];
        body.push(body[0]);
        painter.line(body, Stroke::new(2.0_f32, Color32::WHITE));
        for foot in &m.feet {
            painter.circle_filled(place(foot), 2.5, Color32::WHITE);
        }
        for p in m.steps.iter().flatten() {
            painter.circle_filled(place(p), 2.5, LANDING);
        }
        title(ui, rect, "Lidar and plan");
    }
}

/// Where the last seconds are in a picture, and those moments.
fn times(moments: &[Moment], at: usize, rect: Rect) -> (usize, impl Fn(usize) -> f32) {
    let n = (BACK / DT) as usize;
    let first = (at + 1).saturating_sub(n).min(moments.len());
    let place = move |k: usize| rect.right() - (at - k) as f32 / n as f32 * rect.width();
    (first, place)
}

fn curve(painter: &egui::Painter, points: Vec<Pos2>, width: f32, color: Color32) {
    if points.len() > 1 {
        painter.line(points, Stroke::new(width, color));
    }
}

/// What the controller asks for, and how the body goes.
pub fn speeds(ui: &egui::Ui, rect: Rect, moments: &[Moment], at: usize) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, BACKGROUND);
    let inner = rect
        .shrink2(Vec2::new(4.0, 2.0))
        .with_min_y(rect.top() + 22.0);
    let (first, x) = times(moments, at, inner);
    let half = 0.5 * inner.height();
    let rows = [("ahead, m/s", 0.6_f64), ("turn, rad/s", 1.2)];
    for (row, (name, most)) in rows.into_iter().enumerate() {
        let middle = inner.top() + (row as f32 + 0.5) * half;
        let y = |v: f64| middle - (v / most).clamp(-1.0, 1.0) as f32 * 0.46 * half;
        let line = [pos2(inner.left(), middle), pos2(inner.right(), middle)];
        painter.line_segment(line, Stroke::new(1.0_f32, FAINT));
        for (asked, color) in [(true, ASKED), (false, DONE)] {
            let points = (first..=at).filter_map(|k| {
                let m = moments.get(k)?;
                let s = if asked { &m.sent } else { &m.speed };
                let v = if row == 0 { s.ahead } else { s.turn };
                Some(pos2(x(k), y(v)))
            });
            // What was done lies on what was asked for.
            curve(
                &painter,
                points.collect(),
                if asked { 4.0 } else { 1.5 },
                color,
            );
        }
        let font = egui::FontId::proportional(11.0);
        let place = pos2(inner.left(), middle - 0.48 * half);
        painter.text(place, egui::Align2::LEFT_TOP, name, font, TEXT);
    }
    title(ui, rect, "Control");
    let font = egui::FontId::proportional(12.0);
    let right = rect.right_top() + Vec2::new(-6.0, 4.0);
    painter.text(right, egui::Align2::RIGHT_TOP, "asked", font.clone(), ASKED);
    painter.text(
        right - Vec2::new(42.0, 0.0),
        egui::Align2::RIGHT_TOP,
        "done",
        font,
        DONE,
    );
}

/// When each foot is on the ground, and where the joints of the arm are between their limits.
pub fn limbs(ui: &egui::Ui, rect: Rect, moments: &[Moment], at: usize, arm: &KinematicChain) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, BACKGROUND);
    let inner = rect
        .shrink2(Vec2::new(4.0, 2.0))
        .with_min_y(rect.top() + 22.0);
    let (first, x) = times(moments, at, inner);
    let feet = inner.with_max_y(inner.top() + 0.38 * inner.height());
    let high = feet.height() / 4.0;
    for foot in 0..4 {
        let y = feet.top() + foot as f32 * high;
        let mut begin = None;
        for k in first..=at + 1 {
            let down = k <= at && moments.get(k).is_some_and(|m| m.steps[foot].is_none());
            match (begin, down) {
                (None, true) => begin = Some(k),
                (Some(from), false) => {
                    let bar = Rect::from_min_max(
                        pos2(x(from), y + 1.0),
                        pos2(x(k.min(at)), y + high - 1.0),
                    );
                    painter.rect_filled(bar, 1.0, LANDING.gamma_multiply(0.6));
                    begin = None;
                }
                _ => {}
            }
        }
    }
    let joints = inner.with_min_y(feet.bottom() + 4.0);
    for (j, (joint, color)) in arm.joints().iter().zip(JOINTS).enumerate() {
        let points = (first..=at).filter_map(|k| {
            let q = moments.get(k)?.arm[j];
            let share = ((q - joint.lower) / (joint.upper - joint.lower)) as f32;
            Some(pos2(x(k), joints.bottom() - share * joints.height()))
        });
        curve(&painter, points.collect(), 1.5, color);
    }
    title(ui, rect, "Feet and arm joints");
}
