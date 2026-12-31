//! A robot on four legs with an arm fetches a box from upstairs, with all that it sees,
//! plans and does next to it: cameras, lidar, ways, the hand, speeds, feet and joints.

use std::collections::BTreeMap;

use egui::{Color32, Rect, Vec2};
use rust_robotics::manipulation::sample_robots::DOG_WITH_ARM_URDF;
use rust_robotics::manipulation::{KinematicChain, RobotModel};
use rust_robotics::planning::storeys::Stage;
use rust_robotics_core::Point3D;

use crate::ui_kit;
use crate::your_map::building;

#[path = "../../rust_robotics/examples/support/errand.rs"]
#[allow(dead_code)]
mod errand;
mod panels;
mod view;

use errand::{Errand, Moment, Settings, Trouble, DT};

/// What one can do to it, and what that is called in links.
const TROUBLES: [(Trouble, &str, &str); 4] = [
    (Trouble::Moves, "Move box", "moves"),
    (Trouble::Drops, "Make it drop", "drops"),
    (Trouble::Sticks, "Jam door", "sticks"),
    (Trouble::NoLift, "Stop lift", "nolift"),
];

const SPEEDS: [usize; 4] = [1, 2, 4, 8];
/// So long it may work ahead in each frame \[s\], and so far \[s\].
const WORK: f64 = 0.012;
const AHEAD: f64 = 20.0;
/// How long the lift takes to come, at most \[s\].
const WAITS: std::ops::RangeInclusive<f64> = 0.0..=60.0;
/// Where the box may be on the table, along it from its middle \[cm\], and how far turned \[deg\].
const ALONG: std::ops::RangeInclusive<f64> = -60.0..=60.0;
const TURNED: std::ops::RangeInclusive<f64> = -180.0..=180.0;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Eye {
    /// That in the hand while the arm works.
    Best,
    Head,
    Hand,
}

pub struct FetchDemo {
    wait: f64,
    along: f64,
    turned: f64,
    /// What went wrong so far, and when \[s\].
    troubles: Vec<(f64, Trouble)>,
    errand: Option<Errand>,
    error: Option<String>,
    done: bool,
    /// The map that it needs first, once made kept for another time.
    survey: building::Survey,
    playing: bool,
    speed: usize,
    owed: f64,
    at: usize,
    /// Go there once that much is worked out \[s\].
    wanted: Option<f64>,
    arm: KinematicChain,
    model: RobotModel,
    eye: Eye,
    show_scan: bool,
    show_plan: bool,
    follow: bool,
    view: view::View,
    panels: panels::Panels,
    places: BTreeMap<&'static str, Rect>,
}

impl Default for FetchDemo {
    fn default() -> Self {
        let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF).expect("ours is right");
        Self {
            wait: 12.0,
            along: 0.0,
            turned: 0.0,
            troubles: vec![],
            errand: None,
            error: None,
            done: false,
            survey: building::Survey::new(errand::SURVEY),
            playing: true,
            speed: 2,
            owed: 0.0,
            at: 0,
            wanted: None,
            arm: model.chain("body", "tool0").expect("it has both"),
            model,
            eye: Eye::Best,
            show_scan: true,
            show_plan: true,
            follow: true,
            view: view::View::default(),
            panels: panels::Panels::default(),
            places: BTreeMap::new(),
        }
    }
}

fn clock() -> f64 {
    use std::sync::OnceLock;
    static START: OnceLock<web_time::Instant> = OnceLock::new();
    START
        .get_or_init(web_time::Instant::now)
        .elapsed()
        .as_secs_f64()
}

impl FetchDemo {
    pub fn share_query(&self) -> String {
        let at = self.at as f64 * DT;
        let name = |t: &Trouble| TROUBLES.iter().find(|x| x.0 == *t).map_or("", |x| x.2);
        let troubles = self.troubles.iter();
        let troubles: Vec<_> = troubles
            .map(|(at, t)| format!("{}.{at:.2}", name(t)))
            .collect();
        let troubles = match troubles.is_empty() {
            true => String::new(),
            false => format!("&fetch_wrong={}", troubles.join("_")),
        };
        format!(
            "tab=fetch&fetch_wait={}&fetch_along={}&fetch_turned={}{troubles}&fetch_at={at:.0}",
            self.wait, self.along, self.turned
        )
    }

    pub fn apply_share_query(&mut self, query: &str) {
        let wait = crate::share::bounded_usize(query, "fetch_wait", *WAITS.end() as usize);
        if let Some(wait) = wait {
            self.wait = wait as f64;
            self.restart();
        }
        if let Some(all) = crate::share::value(query, "fetch_wrong") {
            let one = |text: &str| {
                let (name, at) = text.split_once('.')?;
                let trouble = TROUBLES.iter().find(|t| t.2 == name)?.0;
                let at = at.parse::<f64>().ok()?;
                (0.0..600.0).contains(&at).then_some((at, trouble))
            };
            self.troubles = all.split('_').take(12).filter_map(one).collect();
        }
        for (name, range, value) in [
            ("fetch_along", ALONG, &mut self.along),
            ("fetch_turned", TURNED, &mut self.turned),
        ] {
            let (low, high) = (*range.start() as f32, *range.end() as f32);
            if let Some(v) = crate::share::bounded_f32(query, name, low, high) {
                *value = f64::from(v.round());
            }
        }
        if let Some(at) = crate::share::bounded_usize(query, "fetch_at", 600) {
            self.wanted = Some(at as f64).filter(|at| *at > 0.0);
            self.playing = at == 0;
        }
    }

    fn restart(&mut self) {
        (self.errand, self.error, self.done) = (None, None, false);
        (self.at, self.owed, self.playing, self.wanted) = (0, 0.0, true, None);
        self.panels.forget();
    }

    /// Something goes wrong now, and it plays on from there.
    fn disturb(&mut self, trouble: Trouble) {
        let Some(errand) = &mut self.errand else {
            return;
        };
        let time = (self.at + 1) as f64 * DT;
        if let Err(e) = errand.disturb(time, trouble) {
            self.error = Some(e.to_string());
            return;
        }
        self.troubles.retain(|t| t.0 <= time);
        self.troubles.push((time, trouble));
        (self.error, self.done) = (None, false);
        // It worked that out before already, and does so in a moment again.
        self.at = self.at.min(errand.moments.len().saturating_sub(1));
        self.wanted = Some(time);
        self.playing = true;
        self.panels.forget();
    }

    fn moments(&self) -> &[Moment] {
        self.errand.as_ref().map_or(&[], |e| &e.moments)
    }

    fn work(&mut self, ctx: &egui::Context) {
        if self.done || self.error.is_some() {
            return;
        }
        let Some(errand) = &mut self.errand else {
            ctx.request_repaint();
            if self.survey.go_on(&errand::known()) {
                return;
            }
            let settings = Settings {
                wait: self.wait,
                troubles: self.troubles.clone(),
                thing: (0.01 * self.along, self.turned.to_radians()),
                clock,
                ..errand::settings()
            };
            match Errand::on_map(settings, self.survey.points.clone()) {
                Ok(errand) => self.errand = Some(errand),
                Err(e) => self.error = Some(e.to_string()),
            }
            return;
        };
        let begin = clock();
        let far = self.wanted.unwrap_or(self.at as f64 * DT + AHEAD);
        while clock() - begin < WORK && (errand.moments.len() as f64) * DT <= far {
            match errand.go_on() {
                Ok(true) => {}
                Ok(false) => {
                    self.done = true;
                    break;
                }
                Err(e) => {
                    self.error = Some(e.to_string());
                    break;
                }
            }
        }
        let there = errand.moments.len();
        if let Some(wanted) = self.wanted {
            if there as f64 * DT > wanted || self.done || self.error.is_some() {
                self.at = ((wanted / DT) as usize).min(there.saturating_sub(1));
                self.wanted = None;
            }
        }
        ctx.request_repaint();
    }

    fn play(&mut self, ctx: &egui::Context) {
        let last = self.moments().len().saturating_sub(1);
        if !self.playing || self.wanted.is_some() {
            return;
        }
        let dt = f64::from(ctx.input(|i| i.stable_dt).min(0.1));
        self.owed += dt * self.speed as f64 / DT;
        let steps = self.owed as usize;
        self.owed -= steps as f64;
        self.at = (self.at + steps).min(last);
        if self.at == last && self.done {
            self.playing = false;
        }
        ctx.request_repaint();
    }

    pub fn controls(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        ui_kit::section(ui, "Errand");
        ui.label("Fetch the box from upstairs, and put it on the bench.");
        ui.horizontal_wrapped(|ui| {
            for speed in SPEEDS {
                ui.selectable_value(&mut self.speed, speed, format!("{speed}x"));
            }
            let again = ui.button("↺ Again");
            self.places.insert("again", again.rect);
            if again.clicked() {
                if !self.troubles.is_empty() {
                    self.troubles.clear();
                    self.restart();
                }
                self.at = 0;
                self.playing = true;
                ctx.request_repaint();
            }
        });
        let lift = ui.add(
            egui::Slider::new(&mut self.wait, WAITS)
                .step_by(1.0)
                .suffix(" s")
                .text("wait for the lift"),
        );
        self.places.insert("wait", lift.rect);
        let along = ui.add(
            egui::Slider::new(&mut self.along, ALONG)
                .step_by(1.0)
                .suffix(" cm")
                .text("box along the table"),
        );
        self.places.insert("along", along.rect);
        let turned = ui.add(
            egui::Slider::new(&mut self.turned, TURNED)
                .step_by(1.0)
                .suffix("°")
                .text("box turned"),
        );
        let changed = |r: &egui::Response| r.drag_stopped() || r.changed() && !r.dragged();
        if [lift, along, turned].iter().any(changed) {
            self.troubles.clear();
            self.restart();
            ctx.request_repaint();
        }
        ui_kit::hint(
            ui,
            "It is not told where the box is: it looks with its hand.",
        );
        ui_kit::hint(ui, "It takes the stairs where they are sooner.");
        for route in self.errand.iter().flat_map(|e| &e.routes) {
            let by_lift = route.stages.iter().any(|s| matches!(s, Stage::Ride { .. }));
            let how = if by_lift { "by lift" } else { "by the stairs" };
            ui.label(format!("{how}: about {:.0} s", route.time));
        }

        ui_kit::section(ui, "Get in its way");
        ui_kit::hint(
            ui,
            "With the buttons in the picture. It is not told that either: it has to see or feel it, and help itself.",
        );

        ui_kit::section(ui, "What it does");
        let mut chosen = None;
        let mut before = "";
        for (k, m) in self.moments().iter().enumerate() {
            if m.what == before {
                continue;
            }
            before = m.what;
            let now = self.moments()[self.at].what == m.what && k <= self.at;
            let text = format!("{:5.0} s  {}", m.time, m.what);
            if ui.selectable_label(now, text).clicked() {
                chosen = Some(k);
            }
        }
        if let Some(k) = chosen {
            self.at = k;
        }
        if let Some(errand) = &self.errand {
            let most = errand.thought.iter().map(|t| t.1).fold(0.0, f64::max);
            if most > 0.0 {
                let n = errand.thought.len();
                let text = format!("{n} motions planned, {:.0} ms at most", 1e3 * most);
                ui_kit::hint(ui, &text);
            }
        }

        ui_kit::section(ui, "Show");
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.show_scan, "Scan");
            ui.checkbox(&mut self.show_plan, "Plan");
            ui.checkbox(&mut self.follow, "Follow");
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Camera");
            for (eye, name) in [
                (Eye::Best, "in use"),
                (Eye::Head, "head"),
                (Eye::Hand, "hand"),
            ] {
                ui.selectable_value(&mut self.eye, eye, name);
            }
        });
        ui_kit::legend(
            ui,
            &[
                (view::SCAN[1], "lidar"),
                (view::WAY, "way of the body"),
                (view::HAND, "way of the hand"),
                (view::LANDING, "where a foot lands"),
                (view::FOUND, "recognized"),
            ],
        );
        ui_kit::how_it_works(
            ui,
            "fetch_how",
            "All of it is worked out in this page while you watch, by the code of the library: \
             the ground in a scanned map, the way over it by stairs or lift, the place for each \
             foot, and body and arm planned together to push the button, open the door and take \
             the box. The lidar and the cameras look at the building as it is at that moment. \
             From the map it knows by which wall the button is, which doorway and which table. \
             Where exactly button, door and box are it finds with the depth camera in its hand, \
             by their shapes, whose sizes it knows. There is no physics: nothing slips or is \
             heavy.",
        );
    }

    /// Buttons for all that can go wrong now, at the bottom of the picture.
    fn trouble_buttons(&mut self, ui: &mut egui::Ui, world: Rect) {
        let Some(now) = self.moments().get(self.at).cloned() else {
            return;
        };
        let mut chosen = None;
        let part = world.shrink(8.0);
        let high = if part.width() > 520.0 { 28.0 } else { 82.0 };
        let part = part.with_min_y(part.bottom() - high);
        let place = egui::UiBuilder::new().max_rect(part);
        // Its place is taken already, so nothing below moves for them.
        ui.new_child(place).horizontal_wrapped(|ui| {
            for (trouble, text, name) in TROUBLES {
                let can = Errand::can_go_wrong(&now, trouble);
                let button = ui.add_enabled(can, egui::Button::new(text));
                self.places.insert(name, button.rect);
                if button.clicked() {
                    chosen = Some(trouble);
                }
            }
        });
        if let Some(trouble) = chosen {
            self.disturb(trouble);
            ui.ctx().request_repaint();
        }
    }

    pub fn scene(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        self.work(ctx);
        self.play(ctx);
        let space = ui.available_size();
        let wide = space.x > 620.0;
        let bar = 34.0;
        let (rect, _) = ui.allocate_exact_size(
            Vec2::new(
                space.x,
                (space.y - bar).max(if wide { 380.0 } else { 520.0 }),
            ),
            egui::Sense::hover(),
        );
        // The world, and beside or below it the four pictures.
        let gap = 6.0;
        let (world, others): (Rect, [Rect; 4]) = if wide {
            let side = (0.36 * rect.width()).min(0.62 * rect.height()).max(220.0);
            let world = rect.with_max_x(rect.right() - side - gap);
            let column = rect.with_min_x(rect.right() - side);
            let parts = [0.0, 0.25, 0.5, 0.75].map(|k| {
                let high = (column.height() + gap) / 4.0;
                let top = column.top() + 4.0 * k * high;
                Rect::from_min_size(egui::pos2(column.left(), top), Vec2::new(side, high - gap))
            });
            (world, parts)
        } else {
            let world = rect.with_max_y(rect.top() + 0.42 * rect.height());
            let below = rect.with_min_y(world.bottom() + gap);
            let half = Vec2::new(0.5 * (below.width() - gap), 0.5 * (below.height() - gap));
            let part = |i: usize, j: usize| {
                let x = below.left() + i as f32 * (half.x + gap);
                let y = below.top() + j as f32 * (half.y + gap);
                Rect::from_min_size(egui::pos2(x, y), half)
            };
            (world, [part(0, 0), part(1, 0), part(0, 1), part(1, 1)])
        };
        let last = self.moments().len().saturating_sub(1);
        self.at = self.at.min(last);
        // Its place is taken already: what comes next goes below all of them.
        let id = ui.id().with("fetch_world");
        let response = ui.interact(world, id, egui::Sense::click_and_drag());
        self.places.insert("world", world);
        let moment = self.moments().get(self.at).cloned();
        let Some(m) = moment.filter(|_| self.wanted.is_none()) else {
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, 6.0, view::BACKGROUND);
            let text = match (&self.error, &self.errand) {
                (Some(error), _) => error.clone(),
                (None, None) => {
                    let share = 100.0 * self.survey.share();
                    format!("Walking through the building with a scanner… {share:.0} %")
                }
                _ => "Working it out…".to_owned(),
            };
            ui_kit::overlay_text(ui, rect, &text);
            self.publish();
            return;
        };
        let scan = self.panels.scan(self.at, &m).clone();
        let shown = view::Shown {
            moment: &m,
            scan: if self.show_scan { &scan } else { &[] },
            plan: self.show_plan,
            follow: self.follow,
        };
        self.view
            .draw(ui, world, &response, &shown, &self.arm, &self.model);
        let mut said = format!("{:.1} s, {}", m.time, m.what);
        if let Some(error) = &self.error {
            said = format!("{said}\n{error}");
        }
        ui_kit::overlay_text(ui, world, &said);
        let hand = match self.eye {
            Eye::Best => m.by_hand,
            Eye::Head => false,
            Eye::Hand => true,
        };
        let pose = errand::cameras(&m, &self.arm)[usize::from(hand)];
        self.panels.camera(ui, others[0], self.at, &m, &pose, hand);
        self.panels.above(ui, others[1], &m, &scan);
        let moments = self.errand.as_ref().map_or(&[][..], |e| &e.moments);
        panels::speeds(ui, others[2], moments, self.at);
        panels::limbs(ui, others[3], moments, self.at, &self.arm);
        ui_kit::playback(ui, &mut self.playing, &mut self.at, last);
        // At last, as it may take back moments.
        self.trouble_buttons(ui, world);
        self.publish();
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
            let _ = canvas.set_attribute(&format!("data-fetch-{name}"), &value);
        };
        let m = self.moments().get(self.at);
        set("at", format!("{:.2}", self.at as f64 * DT));
        set(
            "ready",
            u8::from(m.is_some() && self.wanted.is_none()).to_string(),
        );
        set("done", u8::from(self.done).to_string());
        set("what", m.map_or(String::new(), |m| m.what.to_owned()));
        set("error", self.error.clone().unwrap_or_default());
        let rides = |stages: &[Stage]| stages.iter().any(|s| matches!(s, Stage::Ride { .. }));
        let routes = self.errand.iter().flat_map(|e| &e.routes);
        let routes: Vec<_> = routes
            .map(|r| if rides(&r.stages) { "lift" } else { "stairs" })
            .collect();
        set("routes", routes.join(","));
        set("found", m.map_or(0, |m| m.found.len()).to_string());
        set("points", self.panels.points().to_string());
        let end = self.moments().last().map(|m| m.thing.translation.vector);
        set(
            "box",
            end.map_or(String::new(), |p| {
                format!("[{:.2},{:.2},{:.2}]", p.x, p.y, p.z)
            }),
        );
        let places = self.places.iter().map(|(name, r)| {
            format!(
                "\"{name}\":[{},{},{},{}]",
                r.left(),
                r.top(),
                r.right(),
                r.bottom()
            )
        });
        let places: Vec<String> = places.collect();
        set("places", format!("{{{}}}", places.join(",")));
    }
}

fn point(p: Point3D) -> crate::plan_replay::solid::Point {
    crate::plan_replay::solid::Point::new(p.x as f32, p.y as f32, p.z as f32)
}

/// Lighter or darker.
fn shaded(color: Color32, bright: f32) -> Color32 {
    let [r, g, b, _] = color.to_array();
    let [r, g, b] = [r, g, b].map(|v| (f32::from(v) * bright).min(255.0) as u8);
    Color32::from_rgb(r, g, b)
}
