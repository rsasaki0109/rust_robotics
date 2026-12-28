//! Draws one moment of a drive on the map.

use egui::{Color32, Pos2, Rect, Sense, Shape, Stroke, Vec2};

use rust_robotics::navigation::zones::Zones;
use rust_robotics::navigation::NavigationStatus;
use rust_robotics_core::{Point2D, Pose2D};

use super::timeline::{kind, places, Map, Timeline};
use super::DriveReplayDemo;

pub const WRONG: Color32 = Color32::from_rgb(255, 120, 110);
pub const BETTER: Color32 = Color32::from_rgb(90, 215, 130);
const SCAN: Color32 = Color32::from_rgb(255, 200, 70);
const PATH: Color32 = Color32::from_rgb(90, 170, 255);
const TRAIL: Color32 = Color32::from_rgb(170, 180, 200);
const ROBOT: Color32 = Color32::from_rgb(120, 205, 225);
const CLOSED: Color32 = Color32::from_rgb(200, 70, 80);
const SLOW: Color32 = Color32::from_rgb(215, 160, 50);
const GOAL: Color32 = Color32::from_rgb(200, 140, 255);
/// Most texels of the map's picture along a side.
const PICTURE: usize = 2048;

/// What part of the map is seen.
#[derive(Default)]
pub struct View {
    map: Option<egui::TextureHandle>,
    /// Drawn over the map, and which of the timeline's.
    zones: Option<(usize, egui::TextureHandle)>,
    /// 1 shows all.
    zoom: f32,
    /// Shift of the map \[points\].
    pan: Vec2,
    /// Where on the map it was just clicked.
    pub clicked: Option<Point2D>,
}

fn color(status: NavigationStatus) -> Color32 {
    match status {
        NavigationStatus::Idle => Color32::from_rgb(90, 96, 108),
        NavigationStatus::WaitingForSensors => Color32::from_rgb(230, 170, 60),
        NavigationStatus::Driving | NavigationStatus::Turning => Color32::from_rgb(80, 150, 220),
        NavigationStatus::Recovering(_) => Color32::from_rgb(235, 130, 60),
        NavigationStatus::Reached => BETTER,
        NavigationStatus::Failed => WRONG,
    }
}

/// The map, first row on top as in all pictures, so drawn upside down.
fn picture(map: &Map) -> egui::ColorImage {
    let by = map.width.max(map.height).div_ceil(PICTURE).max(1);
    let size = [map.width.div_ceil(by), map.height.div_ceil(by)];
    let mut pixels = Vec::with_capacity(size[0] * size[1]);
    for row in 0..size[1] {
        for col in 0..size[0] {
            // The most occupied of those that share a pixel, so walls stay.
            let rows = (row * by..((row + 1) * by).min(map.height)).map(|y| y * map.width);
            let cells =
                rows.flat_map(|y| (col * by..((col + 1) * by).min(map.width)).map(move |x| y + x));
            pixels.push(match cells.map(|i| map.cells[i]).max() {
                Some(c) if c >= 65 => Color32::from_rgb(150, 160, 176),
                Some(0..) => Color32::from_rgb(28, 34, 43),
                _ => Color32::from_rgb(17, 20, 26),
            });
        }
    }
    egui::ColorImage { size, pixels }
}

/// The zones on the same cells, clear where there is none.
fn picture_of(zones: &Zones, map: &Map, top_speed: f64) -> egui::ColorImage {
    let by = map.width.max(map.height).div_ceil(PICTURE).max(1);
    let size = [map.width.div_ceil(by), map.height.div_ceil(by)];
    let side = map.resolution * by as f64;
    let pixels = (0..size[0] * size[1]).map(|i| {
        let (x, y) = ((i % size[0]) as f64 + 0.5, (i / size[0]) as f64 + 0.5);
        let p = Point2D::new(map.origin.x + x * side, map.origin.y + y * side);
        if zones.is_closed(p) {
            CLOSED.gamma_multiply(0.45)
        } else if zones.speed_limit(p, top_speed).is_some() {
            SLOW.gamma_multiply(0.3)
        } else {
            Color32::TRANSPARENT
        }
    });
    let pixels = pixels.collect();
    egui::ColorImage { size, pixels }
}

impl DriveReplayDemo {
    pub(super) fn draw(&mut self, ui: &mut egui::Ui) {
        let Some(timeline) = &self.timeline else {
            let text = "Choose a drive, or open a recording.";
            crate::ui_kit::hint(ui, self.error.as_deref().unwrap_or(text));
            return;
        };
        let map = &timeline.map;
        let size = Vec2::new(map.width as f32, map.height as f32) * map.resolution as f32;
        let aspect = (size.y / size.x).clamp(0.4, 1.2);
        let rect = crate::ui_kit::fit_rect(ui, aspect, 210.0);
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        if self.view.zoom < 1.0 || response.double_clicked() {
            (self.view.zoom, self.view.pan) = (1.0, Vec2::ZERO);
        }
        self.view.pan += response.drag_delta();
        if let Some(at) = response.hover_pos() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let by = ui.input(|i| i.zoom_delta()) * (scroll * 0.004).exp();
            let zoom = (self.view.zoom * by).clamp(1.0, 60.0);
            // What is under the pointer stays there.
            let from = at - rect.center();
            self.view.pan = from - (from - self.view.pan) * (zoom / self.view.zoom);
            self.view.zoom = zoom;
        }
        let whole = (rect.width() / size.x).min(rect.height() / size.y);
        let scale = whole * self.view.zoom;
        // Some of the map stays in sight.
        let most = size * scale / 2.0;
        self.view.pan = self.view.pan.clamp(-most, most);
        let origin = [map.origin.x as f32, map.origin.y as f32];
        let middle = rect.center() + self.view.pan;
        let to = |p: [f32; 2]| {
            middle
                + Vec2::new(
                    (p[0] - origin[0] - size.x / 2.0) * scale,
                    (origin[1] + size.y / 2.0 - p[1]) * scale,
                )
        };
        let at = |p: &Point2D| to([p.x as f32, p.y as f32]);
        let click = response.interact_pointer_pos();
        self.view.clicked = click.filter(|_| response.clicked()).map(|p| {
            let off = (p - middle) / scale;
            let x = origin[0] + size.x / 2.0 + off.x;
            let y = origin[1] + size.y / 2.0 - off.y;
            Point2D::new(f64::from(x), f64::from(y))
        });

        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 6.0, Color32::from_rgb(12, 15, 20));
        let texture = self.view.map.get_or_insert_with(|| {
            let options = egui::TextureOptions::NEAREST;
            ui.ctx().load_texture("replay_map", picture(map), options)
        });
        let corners = Rect::from_two_pos(to(origin), to([origin[0] + size.x, origin[1] + size.y]));
        let turned = Rect::from_min_max(egui::pos2(0.0, 1.0), egui::pos2(1.0, 0.0));
        painter.image(texture.id(), corners, turned, Color32::WHITE);

        let Some(frame) = timeline.frames.get(self.cursor) else {
            crate::ui_kit::overlay_text(ui, rect, "Reading the recording…");
            return;
        };
        let zones = &timeline.zones[frame.zones];
        if !zones.is_empty() {
            let drawn = self.view.zones.take().filter(|z| z.0 == frame.zones);
            let (_, texture) = self.view.zones.insert(drawn.unwrap_or_else(|| {
                let picture = picture_of(zones, map, timeline.top_speed);
                let options = egui::TextureOptions::NEAREST;
                (
                    frame.zones,
                    ui.ctx().load_texture("replay_zones", picture, options),
                )
            }));
            painter.image(texture.id(), corners, turned, Color32::WHITE);
        }
        let line = |points: Vec<Pos2>, stroke: Stroke| painter.add(Shape::line(points, stroke));
        if self.show_trail {
            let frames = &timeline.frames[..=self.cursor];
            // Not more points than can be told apart.
            let every = frames.len().div_ceil(4000);
            let trail = frames.iter().step_by(every).chain([frame]);
            let trail = trail
                .filter_map(|f| f.pose)
                .map(|p| to([p.x as f32, p.y as f32]));
            line(
                trail.collect(),
                Stroke::new(1.5_f32, TRAIL.gamma_multiply(0.7)),
            );
        }
        if self.show_path {
            let path = timeline.paths[frame.path].iter().map(|p| to(*p));
            line(path.collect(), Stroke::new(2.5_f32, PATH));
        }
        if self.show_scan {
            for p in &timeline.scans[frame.scan] {
                painter.circle_filled(to(*p), 2.0, SCAN);
            }
        }
        let radius = timeline.radius as f32 * scale;
        for (k, goal) in timeline.goals[frame.goals].iter().enumerate() {
            let p = at(&goal.position);
            let fade = if k == 0 { 1.0 } else { 0.5 };
            let stroke = Stroke::new(2.0_f32, GOAL.gamma_multiply(fade));
            match goal.yaw {
                Some(yaw) if !timeline.corners.is_empty() => {
                    let pose = Pose2D::new(0.0, 0.0, yaw);
                    let points = outline(p, pose, &timeline.corners, scale);
                    painter.add(egui::Shape::closed_line(points, stroke));
                }
                _ => {
                    painter.circle_stroke(p, radius.max(5.0), stroke);
                }
            }
            painter.circle_filled(p, 3.5, stroke.color);
            if let Some(yaw) = goal.yaw {
                let (sin, cos) = (yaw as f32).sin_cos();
                painter.line_segment([p, p + Vec2::new(cos, -sin) * radius.max(12.0)], stroke);
            }
        }
        if let Some(pose) = frame.pose {
            let middle = at(&Point2D::new(pose.x, pose.y));
            robot(&painter, middle, pose, radius, &timeline.corners, scale);
        }
        if let Some((_, answer)) = timeline.answer(self.cursor) {
            let (wrong, better) = places(answer);
            for p in wrong.iter().map(at) {
                painter.circle_stroke(p, 11.0, Stroke::new(3.0_f32, WRONG));
                painter.circle_stroke(p, 17.0, Stroke::new(1.5_f32, WRONG.gamma_multiply(0.6)));
            }
            for p in better.iter().map(at) {
                let stroke = Stroke::new(3.0_f32, BETTER);
                painter.circle_stroke(p, radius.max(8.0), stroke);
                painter.line_segment([p - Vec2::X * 6.0, p + Vec2::X * 6.0], stroke);
                painter.line_segment([p - Vec2::Y * 6.0, p + Vec2::Y * 6.0], stroke);
            }
        }
        let has_zones = !zones.is_empty();
        let caption = self.caption(timeline);
        let note = self.note(timeline);
        ui.add_space(6.0);
        self.strip(ui);
        self.transport(ui);
        ui.label(caption);
        if let Some(note) = note {
            crate::ui_kit::hint(ui, &note);
        }
        self.corner = to(origin);
        self.scale = scale;
        let mut legend = vec![
            (SCAN, "scan"),
            (PATH, "planned path"),
            (TRAIL, "driven"),
            (GOAL, "goal"),
            (WRONG, "what is wrong"),
            (BETTER, "would help"),
        ];
        if has_zones {
            legend.extend([(CLOSED, "keep out"), (SLOW, "go slowly")]);
        }
        crate::ui_kit::legend(ui, &legend);
    }

    fn caption(&self, timeline: &Timeline) -> String {
        let frame = &timeline.frames[self.cursor];
        let mut text = format!(
            "{} · {:.1} s · {}",
            self.title,
            timeline.time(self.cursor),
            kind(frame.status)
        );
        if frame.recoveries > 0 {
            text += &format!(" · recovery {}", frame.recoveries);
        }
        let (v, w) = frame.sent;
        text += &format!(" · sent {v:.2} m/s, {:.0} deg/s", w.to_degrees());
        let limit = frame.pose.and_then(|p| {
            let zones = &timeline.zones[frame.zones];
            zones.speed_limit(Point2D::new(p.x, p.y), timeline.top_speed)
        });
        if let Some(limit) = limit {
            text += &format!(" · zone: at most {limit:.2} m/s");
        }
        text
    }

    /// About the recording as a whole.
    fn note(&self, timeline: &Timeline) -> Option<String> {
        if !timeline.complete() {
            return Some("Reading on…".to_owned());
        }
        if let Some(error) = &timeline.error {
            return Some(format!("The recording breaks off: {error}"));
        }
        let (v, w) = (timeline.off.0, timeline.off.1.to_degrees());
        let most = match v < 0.005 && w < 0.5 {
            true => "in the last digits".to_owned(),
            false => format!("by up to {v:.2} m/s and {w:.0} deg/s"),
        };
        (timeline.differ > 0).then(|| {
            format!(
                "Worked out again here, {} of {} commands differ from the recorded ones {most}, since this computer rounds differently. Poses, scans and what was sent are as recorded.",
                timeline.differ,
                timeline.frames.len(),
            )
        })
    }

    /// What it was doing over time; click to go there.
    fn strip(&mut self, ui: &mut egui::Ui) {
        let Some(timeline) = &self.timeline else {
            return;
        };
        let (rect, response) = ui.allocate_exact_size(
            Vec2::new(ui.available_width(), 18.0),
            Sense::click_and_drag(),
        );
        let painter = ui.painter_at(rect);
        let n = timeline.frames.len();
        let x = |k: usize| rect.left() + rect.width() * k as f32 / n as f32;
        let mut from = 0;
        for k in 1..=n {
            let status = timeline.frames[from].status;
            if k == n || kind(timeline.frames[k].status) != kind(status) {
                let part = Rect::from_x_y_ranges(x(from)..=x(k), rect.y_range());
                painter.rect_filled(part, 0.0, color(status));
                from = k;
            }
        }
        // Where it was asked, and something was wrong.
        for (k, _) in timeline.answers.iter().filter(|a| !a.1.problems.is_empty()) {
            let top = egui::pos2(x(*k), rect.top());
            let mark = [
                top - Vec2::X * 5.0,
                top + Vec2::X * 5.0,
                top + Vec2::Y * 8.0,
            ];
            painter.add(Shape::convex_polygon(
                mark.to_vec(),
                Color32::WHITE,
                Stroke::NONE,
            ));
        }
        let now = x(self.cursor) + rect.width() / n as f32 / 2.0;
        painter.vline(now, rect.y_range(), Stroke::new(2.0_f32, Color32::WHITE));
        if let Some(p) = response.interact_pointer_pos() {
            let part = ((p.x - rect.left()) / rect.width()).clamp(0.0, 1.0);
            self.cursor = ((part * n as f32) as usize).min(n - 1);
            self.clock = timeline.time(self.cursor);
            (self.playing, self.seek) = (false, None);
        }
        let hint = "Blue: driving, orange: recovering or waiting for sensors, red: gave up, green: reached. White marks: a reason was found.";
        self.place("strip", &response.on_hover_text(hint));
    }
}

/// The robot's corners on the screen.
fn outline(at: Pos2, pose: Pose2D, corners: &[Point2D], scale: f32) -> Vec<Pos2> {
    let (sin, cos) = (pose.yaw as f32).sin_cos();
    let corners = corners.iter().map(|c| (c.x as f32, c.y as f32));
    corners
        .map(|(x, y)| at + Vec2::new(cos * x - sin * y, -(sin * x + cos * y)) * scale)
        .collect()
}

fn robot(
    painter: &egui::Painter,
    at: Pos2,
    pose: Pose2D,
    radius: f32,
    corners: &[Point2D],
    scale: f32,
) {
    let radius = radius.max(6.0);
    let stroke = Stroke::new(2.0_f32, ROBOT);
    let fill = ROBOT.gamma_multiply(0.35);
    if corners.is_empty() {
        painter.circle(at, radius, fill, stroke);
    } else {
        // Drawn as a line, for it may have corners that go inwards.
        painter.circle_filled(at, radius, fill);
        let points = outline(at, pose, corners, scale);
        painter.add(egui::Shape::closed_line(points, stroke));
    }
    let (sin, cos) = (pose.yaw as f32).sin_cos();
    painter.line_segment([at, at + Vec2::new(cos, -sin) * radius * 1.3], stroke);
}
