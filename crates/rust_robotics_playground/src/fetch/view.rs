//! The building and the robot, to look at from all sides.

use egui::{Color32, Rect, Vec2};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::robot_model::Geometry;
use rust_robotics::manipulation::{KinematicChain, RobotModel};
use rust_robotics_core::Point3D;

use super::errand::{around, edges, Block, Kind, Moment};
use super::point;
use crate::plan_replay::raster::{Camera, Eye, Layer};
use crate::plan_replay::solid::{self, Point};

pub const BACKGROUND: Color32 = Color32::from_rgb(14, 17, 23);
/// Points of the lidar from low to high.
pub const SCAN: [Color32; 3] = [
    Color32::from_rgb(70, 110, 255),
    Color32::from_rgb(60, 220, 190),
    Color32::from_rgb(250, 225, 90),
];
pub const WAY: Color32 = Color32::from_rgb(255, 236, 140);
pub const HAND: Color32 = Color32::from_rgb(255, 120, 200);
pub const LANDING: Color32 = Color32::from_rgb(120, 255, 130);
/// What it has recognized.
pub const FOUND: Color32 = Color32::from_rgb(70, 235, 255);
const SHELL: Color32 = Color32::from_rgb(232, 236, 240);
const DARK: Color32 = Color32::from_rgb(70, 78, 92);
/// Most pixels.
const PIXELS: f32 = 0.45e6;
/// Where the legs begin, and how long each of their two parts is \[m\], as in the film.
const HIP: [f64; 3] = [0.26, 0.17, 0.365];
const BONE: f64 = 0.245;
const FOOT: f64 = 0.022;

pub fn color(kind: Kind) -> Color32 {
    match kind {
        Kind::Ground => Color32::from_rgb(120, 124, 130),
        Kind::Wall => Color32::from_rgb(196, 200, 202),
        Kind::Step => Color32::from_rgb(158, 156, 146),
        Kind::Glass => Color32::from_rgb(150, 196, 206),
        Kind::Wood => Color32::from_rgb(168, 118, 74),
        Kind::Rack => Color32::from_rgb(58, 92, 160),
        Kind::Door => Color32::from_rgb(34, 126, 142),
        Kind::Metal => Color32::from_rgb(172, 178, 186),
        Kind::Thing => Color32::from_rgb(255, 122, 26),
    }
}

/// From blue to yellow.
pub fn by_height(share: f64) -> Color32 {
    let share = share.clamp(0.0, 1.0) as f32;
    let k = usize::from(share > 0.5);
    SCAN[k].lerp_to_gamma(SCAN[k + 1], 2.0 * share - k as f32)
}

pub struct Shown<'a> {
    pub moment: &'a Moment,
    pub scan: &'a [Point3D],
    pub plan: bool,
    pub follow: bool,
}

#[derive(Default)]
pub struct View {
    camera: Option<Camera>,
    texture: Option<egui::TextureHandle>,
}

fn block((_, low, high): &Block, pose: &Isometry3<f64>) -> Vec<solid::Triangle> {
    let (low, high) = (Vector3::from(*low), Vector3::from(*high));
    let shape = solid::of_geometry(&Geometry::Box { size: high - low });
    let middle = Translation3::from(0.5 * (low + high));
    solid::moved(&shape, &(pose * middle))
}

/// A rod with round ends.
fn rod(a: Vector3<f64>, b: Vector3<f64>, radius: f64) -> Vec<solid::Triangle> {
    let length = (b - a).norm();
    let turn = UnitQuaternion::rotation_between(&Vector3::z(), &(b - a));
    let pose = Isometry3::from_parts((0.5 * (a + b)).into(), turn.unwrap_or_default());
    solid::moved(
        &solid::of_geometry(&Geometry::Capsule { radius, length }),
        &pose,
    )
}

/// The robot: its body and arm from the URDF, and legs down to where the feet are.
fn robot(layer: &mut Layer, eye: &Eye, m: &Moment, arm: &KinematicChain, model: &RobotModel) {
    let body = m.body();
    let poses = arm.link_poses(&m.arm);
    for link in &model.links {
        let finger = match link.name.as_str() {
            "left_finger" => m.finger,
            "right_finger" => -m.finger,
            _ => 0.0,
        };
        let on = if link.name.ends_with("finger") {
            "hand"
        } else {
            &link.name
        };
        let Some(k) = arm.link_names().iter().position(|n| n == on) else {
            continue;
        };
        let pose = body * poses[k] * Translation3::new(finger, 0.0, 0.0);
        // The second one of the body is a block in place of the legs.
        for c in link.collisions.iter().take(1) {
            let color = match link.name.as_str() {
                "body" | "upper_arm" | "forearm" => SHELL,
                _ => DARK,
            };
            let shape = solid::of_geometry(&c.geometry);
            layer.solid(eye, &solid::moved(&shape, &(pose * c.origin)), color);
        }
    }
    let ahead = body.rotation * Vector3::x();
    for (k, foot) in m.feet.iter().enumerate() {
        let [x, y, z] = HIP;
        let (x, y) = (if k < 2 { x } else { -x }, if k % 2 == 0 { y } else { -y });
        let hip = (body * nalgebra::Point3::new(x, y, z)).coords;
        let foot = Vector3::new(foot.x, foot.y, foot.z + FOOT);
        let along = foot - hip;
        let long = along.norm().min(1.99 * BONE);
        let down = along.normalize();
        // The knees are behind.
        let back = (down * ahead.dot(&down) - ahead).normalize();
        let out = (BONE * BONE - 0.25 * long * long).max(0.0).sqrt();
        let knee = hip + down * (0.5 * long) + back * out;
        layer.solid(eye, &rod(hip, knee, 0.034), SHELL);
        layer.solid(eye, &rod(knee, hip + down * long, 0.019), DARK);
    }
}

impl View {
    pub fn draw(
        &mut self,
        ui: &egui::Ui,
        rect: Rect,
        response: &egui::Response,
        shown: &Shown,
        arm: &KinematicChain,
        model: &RobotModel,
    ) {
        let m = shown.moment;
        let p = m.stance.position;
        let here = Point::new(p.x as f32, p.y as f32, p.z as f32 + 0.45);
        if response.double_clicked() {
            self.camera = None;
        }
        let camera = self.camera.get_or_insert(Camera {
            target: here,
            yaw: 0.85,
            pitch: 0.5,
            distance: 7.5,
        });
        let by = response.drag_delta();
        if ui.input(|i| i.modifiers.shift) || response.dragged_by(egui::PointerButton::Secondary) {
            camera.pan(by, rect.height());
        } else {
            camera.yaw -= by.x * 0.008;
            camera.pitch = (camera.pitch + by.y * 0.008).clamp(0.05, 1.55);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let zoom = ui.input(|i| i.zoom_delta()) * (scroll * 0.004).exp();
            camera.distance = (camera.distance / zoom).clamp(1.2, 40.0);
        }
        if shown.follow {
            // Softly, as a hand would.
            camera.target += (here - camera.target) * 0.15;
        }
        let sharp = 1.5 * ui.ctx().pixels_per_point();
        let scale = (PIXELS / rect.area()).sqrt().min(sharp);
        let size = [rect.width(), rect.height()].map(|v| (v * scale).max(1.0) as usize);
        let image = picture(size, camera, shown, arm, model);
        let options = egui::TextureOptions::LINEAR;
        match &mut self.texture {
            Some(texture) => texture.set(image, options),
            None => self.texture = Some(ui.ctx().load_texture("fetch_world", image, options)),
        }
        if let Some(texture) = &self.texture {
            let whole = Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            ui.painter()
                .image(texture.id(), rect, whole, Color32::WHITE);
        }
    }
}

fn picture(
    size: [usize; 2],
    camera: &Camera,
    shown: &Shown,
    arm: &KinematicChain,
    model: &RobotModel,
) -> egui::ColorImage {
    let m = shown.moment;
    let eye = camera.eye(Vec2::new(size[0] as f32, size[1] as f32));
    let width = (size[1] as f32 / 420.0).max(1.0);
    let from = eye.ray(Vec2::new(0.0, 0.0)).0;
    let at = [from.x, from.y, from.z].map(f64::from);
    let mut world = Layer::new(size);
    let mut clear = Layer::new(size);
    let below = m.stance.position.z < 1.0;
    for (kind, block_, pose) in around(m) {
        let (name, low, high) = block_;
        let triangles = block(&block_, &pose);
        // Outer walls only where they are behind.
        let hidden = match name {
            "west" => at[0] < high[0],
            "east" => at[0] > low[0],
            "south" => at[1] < high[1],
            "north" => at[1] > low[1],
            _ => false,
        };
        // And nothing of the upper storey that hides the lower one.
        let over = below && low[2] > 2.0 && kind != Kind::Thing;
        if hidden {
            continue;
        }
        let through = kind == Kind::Glass || over || name.starts_with("room") || name == "rack";
        let layer = if through { &mut clear } else { &mut world };
        layer.solid(&eye, &triangles, color(kind));
    }
    robot(&mut world, &eye, m, arm, model);
    world.blend(&clear, 0.22, 0.0);

    for p in shown.scan {
        let share = (p.z - m.stance.position.z) / 1.8;
        world.dot(&eye, &point(*p), 2.0 * width, by_height(share));
    }
    if !m.found.is_empty() {
        let mut front = Layer::new(size);
        for [a, b] in m.found.iter().flat_map(edges) {
            let [a, b] = [a, b].map(|p| Point::new(p.x as f32, p.y as f32, p.z as f32));
            front.line(&eye, &a, &b, 2.5 * width, FOUND);
        }
        world.blend(&front, 1.0, 0.6);
    }
    if shown.plan {
        let mut front = Layer::new(size);
        let up = if m.by_hand { 0.0 } else { 0.05 };
        let raised = |p: &Point3D| point(*p) + Point::new(0.0, 0.0, up);
        let color = if m.by_hand { HAND } else { WAY };
        for w in m.way.windows(2) {
            front.line(&eye, &raised(&w[0]), &raised(&w[1]), 3.0 * width, color);
        }
        for p in m.steps.iter().flatten() {
            front.dot(&eye, &point(*p), 7.0 * width, LANDING);
        }
        world.blend(&front, 1.0, 0.45);
    }
    world.picture(BACKGROUND)
}
