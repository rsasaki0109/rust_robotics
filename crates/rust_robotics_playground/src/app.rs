//! Top-level egui application shell.

use crate::admm_formation::AdmmFormationDemo;
use crate::arm::ArmDemo;
use crate::controller_arena::ControllerArenaDemo;
use crate::drive_replay::DriveReplayDemo;
use crate::drone_race::DroneRaceDemo;
use crate::engagement::Experiment;
use crate::explore::ExploreDemo;
use crate::fetch::FetchDemo;
use crate::grid_planners::GridPlannerDemo;
use crate::localization::LocalizationDemo;
use crate::mppi::MppiDemo;
use crate::parking::ParkingDemo;
use crate::plan_replay::PlanReplayDemo;
use crate::pushing::PushingDemo;
use crate::sampling::SamplingDemo;
use crate::slam::SlamDemo;
use crate::your_arm::YourArmDemo;
use crate::your_map::YourMapDemo;
use crate::your_robot::YourRobotDemo;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PlaygroundTab {
    GridPlanners,
    Sampling,
    Parking,
    Localization,
    Slam,
    AdmmFormation,
    ControllerArena,
    Mppi,
    Pushing,
    Arm,
    DroneRace,
    DriveReplay,
    PlanReplay,
    YourArm,
    YourRobot,
    YourMap,
    Explore,
    Fetch,
}

pub struct PlaygroundApp {
    tab: PlaygroundTab,
    grid_demo: GridPlannerDemo,
    sampling_demo: SamplingDemo,
    parking_demo: ParkingDemo,
    localization_demo: LocalizationDemo,
    slam_demo: SlamDemo,
    admm_demo: AdmmFormationDemo,
    controller_arena_demo: ControllerArenaDemo,
    mppi_demo: MppiDemo,
    pushing_demo: PushingDemo,
    arm_demo: ArmDemo,
    drone_race_demo: DroneRaceDemo,
    drive_replay_demo: DriveReplayDemo,
    plan_replay_demo: PlanReplayDemo,
    your_arm_demo: YourArmDemo,
    your_robot_demo: YourRobotDemo,
    your_map_demo: YourMapDemo,
    explore_demo: ExploreDemo,
    fetch_demo: FetchDemo,
    share_status: Option<&'static str>,
    onboarding_step: Option<u8>,
    recent_experiments: Vec<Experiment>,
    resume_query: Option<String>,
    /// Whether the touch-sized spacing is applied (phones).
    touch_sized: Option<bool>,
}

impl PlaygroundApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        crate::ui_kit::apply_style(&cc.egui_ctx);
        let query = crate::share::current_query();
        let tab = crate::share::value(&query, "tab")
            .and_then(PlaygroundTab::from_slug)
            .unwrap_or(PlaygroundTab::GridPlanners);
        let mut grid_demo = GridPlannerDemo::default();
        grid_demo.apply_share_query(&query);
        let mut sampling_demo = SamplingDemo::default();
        sampling_demo.apply_share_query(&query);
        let mut parking_demo = ParkingDemo::default();
        parking_demo.apply_share_query(&query);
        let mut controller_arena_demo = ControllerArenaDemo::default();
        controller_arena_demo.apply_share_query(&query);
        let mut localization_demo = LocalizationDemo::default();
        localization_demo.apply_share_query(&query);
        let mut slam_demo = SlamDemo::default();
        slam_demo.apply_share_query(&query);
        let mut admm_demo = AdmmFormationDemo::default();
        admm_demo.apply_share_query(&query);
        let mut mppi_demo = MppiDemo::default();
        mppi_demo.apply_share_query(&query);
        let mut pushing_demo = PushingDemo::default();
        if query.contains("tab=pushing") {
            pushing_demo.apply_share_query(&query);
        }
        let mut drone_race_demo = DroneRaceDemo::default();
        let mut arm_demo = ArmDemo::default();
        arm_demo.apply_share_query(&query);
        drone_race_demo.apply_share_query(&query);
        let mut drive_replay_demo = DriveReplayDemo::default();
        drive_replay_demo.apply_share_query(&query);
        let mut plan_replay_demo = PlanReplayDemo::default();
        plan_replay_demo.apply_share_query(&query);
        let mut your_arm_demo = YourArmDemo::default();
        your_arm_demo.apply_share_query(&query);
        let mut your_robot_demo = YourRobotDemo::default();
        your_robot_demo.apply_share_query(&query);
        let mut your_map_demo = YourMapDemo::default();
        your_map_demo.apply_share_query(&query);
        let mut explore_demo = ExploreDemo::default();
        explore_demo.apply_share_query(&query);
        let mut fetch_demo = FetchDemo::default();
        fetch_demo.apply_share_query(&query);
        #[cfg(target_arch = "wasm32")]
        crate::files::listen(&cc.egui_ctx);
        crate::engagement::track("playground_loaded");
        if !query.is_empty() {
            crate::engagement::track("shared_experiment_opened");
        }
        #[cfg_attr(target_arch = "wasm32", allow(unused_mut))]
        let mut app = Self {
            tab,
            grid_demo,
            sampling_demo,
            parking_demo,
            localization_demo,
            slam_demo,
            admm_demo,
            controller_arena_demo,
            mppi_demo,
            pushing_demo,
            arm_demo,
            drone_race_demo,
            drive_replay_demo,
            plan_replay_demo,
            your_arm_demo,
            your_robot_demo,
            your_map_demo,
            explore_demo,
            fetch_demo,
            share_status: None,
            onboarding_step: (!crate::engagement::onboarding_complete() && query.is_empty())
                .then_some(0),
            recent_experiments: crate::engagement::recent_experiments(),
            resume_query: query
                .is_empty()
                .then(crate::engagement::last_query)
                .flatten(),
            touch_sized: None,
        };
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = std::env::args_os().nth(1) {
            let path = std::path::Path::new(&path);
            match crate::files::around(path) {
                Some(folder) => app.open_robot(folder),
                None => app.open(crate::files::read(path)),
            }
        }
        app
    }

    /// Shows a recording in the tab it is for.
    fn open(&mut self, file: crate::files::Opened) {
        if matches!(&file, Ok((name, bytes)) if crate::your_map::is_for_it(name, bytes)) {
            self.your_map_demo.open(file);
            return self.select_tab(PlaygroundTab::YourMap);
        }
        let file = match file {
            Ok((name, bytes)) if crate::files::of_robot(&name) => {
                let drives = crate::your_robot::is_nav2(&bytes);
                let folder = vec![(name, crate::files::Handle::Bytes(bytes.into()))];
                return match drives {
                    true => self.open_drives(folder),
                    false => self.open_robot(folder),
                };
            }
            other => other,
        };
        let tab = match &file {
            Ok((_, bytes)) if crate::plan_replay::is_plan(bytes) => PlaygroundTab::PlanReplay,
            Ok((_, bytes)) if crate::drive_replay::is_drive(bytes) => PlaygroundTab::DriveReplay,
            // Whoever is asked says what is wrong with it.
            _ if self.tab == PlaygroundTab::PlanReplay => PlaygroundTab::PlanReplay,
            _ => PlaygroundTab::DriveReplay,
        };
        match tab {
            PlaygroundTab::PlanReplay => self.plan_replay_demo.open(file),
            _ => self.drive_replay_demo.open(file),
        }
        self.select_tab(tab);
    }

    /// Shows an arm from the files of its description.
    fn open_robot(&mut self, folder: crate::files::Folder) {
        // Settings of a base, unless there is an arm to go with them.
        let has = |ends: &[&str]| {
            let mut names = folder.iter().map(|(name, _)| crate::files::ending(name));
            names.any(|end| ends.contains(&&end[..]))
        };
        // Behavior trees too. Packages have an .xml of their own.
        let trees = folder
            .iter()
            .any(|(name, _)| crate::files::ending(name) == "xml" && !name.ends_with("package.xml"));
        let settings = has(&["yaml", "yml"]) || trees;
        let described = has(&["urdf", "xacro", "srdf", "zip"]);
        let base = match self.tab {
            PlaygroundTab::YourRobot => settings || !described,
            PlaygroundTab::YourArm => false,
            _ => settings && !described,
        };
        if base {
            return self.open_drives(folder);
        }
        self.your_arm_demo.open(folder);
        self.select_tab(PlaygroundTab::YourArm);
    }

    /// Shows a robot from its parameters for Nav2.
    fn open_drives(&mut self, folder: crate::files::Folder) {
        self.your_robot_demo.open(folder);
        self.select_tab(PlaygroundTab::YourRobot);
    }

    /// Files dropped anywhere on the page, or chosen.
    fn take_files(&mut self, ctx: &egui::Context) {
        if let Some(folder) = crate::files::folder(ctx) {
            return self.open_robot(folder);
        }
        let file = crate::files::dropped(ctx);
        #[cfg(target_arch = "wasm32")]
        let file = file
            .or_else(|| self.drive_replay_demo.picked())
            .or_else(|| self.plan_replay_demo.picked());
        #[cfg(target_arch = "wasm32")]
        if let Some(file) = self.your_map_demo.picked() {
            // Whatever its name is.
            return self.your_map_demo.open(file);
        }
        if let Some(file) = file {
            self.open(file);
        }
    }

    fn tab_label(tab: PlaygroundTab) -> &'static str {
        match tab {
            PlaygroundTab::GridPlanners => "Grid Planners",
            PlaygroundTab::Sampling => "Sampling Planners",
            PlaygroundTab::Parking => "Parking",
            PlaygroundTab::Localization => "Localization",
            PlaygroundTab::Slam => "SLAM",
            PlaygroundTab::AdmmFormation => "ADMM Formation",
            PlaygroundTab::ControllerArena => "Controller Arena",
            PlaygroundTab::Mppi => "MPPI",
            PlaygroundTab::Pushing => "Pushing",
            PlaygroundTab::Arm => "Arm Lab",
            PlaygroundTab::DroneRace => "Drone Race",
            PlaygroundTab::DriveReplay => "Drive Replay",
            PlaygroundTab::PlanReplay => "Plan Replay",
            PlaygroundTab::YourArm => "Your Arm",
            PlaygroundTab::YourRobot => "Your Robot",
            PlaygroundTab::YourMap => "Your 3D Map",
            PlaygroundTab::Explore => "Explore",
            PlaygroundTab::Fetch => "Fetch",
        }
    }

    fn share_query(&self) -> String {
        match self.tab {
            PlaygroundTab::GridPlanners => self.grid_demo.share_query(),
            PlaygroundTab::Sampling => self.sampling_demo.share_query(),
            PlaygroundTab::Parking => self.parking_demo.share_query(),
            PlaygroundTab::Localization => self.localization_demo.share_query(),
            PlaygroundTab::Slam => self.slam_demo.share_query(),
            PlaygroundTab::AdmmFormation => self.admm_demo.share_query(),
            PlaygroundTab::ControllerArena => self.controller_arena_demo.share_query(),
            PlaygroundTab::Mppi => self.mppi_demo.share_query(),
            PlaygroundTab::Pushing => self.pushing_demo.share_query(),
            PlaygroundTab::Arm => self.arm_demo.share_query(),
            PlaygroundTab::DroneRace => self.drone_race_demo.share_query(),
            PlaygroundTab::DriveReplay => self.drive_replay_demo.share_query(),
            PlaygroundTab::PlanReplay => self.plan_replay_demo.share_query(),
            PlaygroundTab::YourArm => self.your_arm_demo.share_query(),
            PlaygroundTab::YourRobot => self.your_robot_demo.share_query(),
            PlaygroundTab::YourMap => self.your_map_demo.share_query(),
            PlaygroundTab::Explore => self.explore_demo.share_query(),
            PlaygroundTab::Fetch => self.fetch_demo.share_query(),
        }
    }

    fn current_label(&self) -> String {
        format!("{} experiment", Self::tab_label(self.tab))
    }

    fn apply_query(&mut self, query: &str) {
        if let Some(tab) = crate::share::value(query, "tab").and_then(PlaygroundTab::from_slug) {
            self.tab = tab;
        }
        self.grid_demo.apply_share_query(query);
        self.sampling_demo.apply_share_query(query);
        self.parking_demo.apply_share_query(query);
        self.localization_demo.apply_share_query(query);
        self.slam_demo.apply_share_query(query);
        self.admm_demo.apply_share_query(query);
        self.controller_arena_demo.apply_share_query(query);
        self.mppi_demo.apply_share_query(query);
        if self.tab == PlaygroundTab::Pushing {
            self.pushing_demo.apply_share_query(query);
        }
        self.drone_race_demo.apply_share_query(query);
        self.arm_demo.apply_share_query(query);
        self.drive_replay_demo.apply_share_query(query);
        self.plan_replay_demo.apply_share_query(query);
        self.your_arm_demo.apply_share_query(query);
        self.your_robot_demo.apply_share_query(query);
        self.your_map_demo.apply_share_query(query);
        self.explore_demo.apply_share_query(query);
        self.fetch_demo.apply_share_query(query);
        self.share_status = None;
    }

    fn save_current_experiment(&mut self) {
        let query = self.share_query();
        self.recent_experiments = crate::engagement::save_experiment(&self.current_label(), &query);
        self.resume_query = Some(query);
    }

    fn onboarding_ui(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        let Some(step) = self.onboarding_step else {
            return;
        };
        if self.tab != PlaygroundTab::GridPlanners || self.grid_demo.time_active() {
            return;
        }
        egui::Frame::new()
            .fill(crate::ui_kit::ACCENT.gamma_multiply(0.12))
            .stroke(egui::Stroke::new(
                1.0_f32,
                crate::ui_kit::ACCENT.gamma_multiply(0.5),
            ))
            .corner_radius(8.0)
            .inner_margin(10.0)
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                match step {
                    0 => {
                        ui.strong("30-second mission");
                        ui.label("Race four planners on one map, then save the result.");
                        ui.horizontal(|ui| {
                            if ui.button("Start").clicked() {
                                self.onboarding_step = Some(1);
                                crate::engagement::track("preset_started");
                            }
                            if ui.small_button("Skip").clicked() {
                                self.onboarding_step = None;
                                crate::engagement::mark_onboarding_complete();
                                crate::engagement::track("onboarding_skipped");
                            }
                        });
                    }
                    1 => {
                        ui.strong("Step 1 of 2");
                        ui.label("Run A*, Dijkstra, JPS, and Theta* on the current map.");
                        if ui.button("Compare all planners").clicked() {
                            self.grid_demo.run_guided_comparison();
                            self.onboarding_step = Some(2);
                            crate::engagement::track("experiment_completed");
                        }
                    }
                    _ => {
                        ui.strong("Step 2 of 2");
                        ui.label("Save the map, endpoints, and planner as a link.");
                        if ui.button("Save and copy link").clicked() {
                            let url = crate::share::share_url(&self.share_query());
                            ctx.copy_text(url);
                            self.save_current_experiment();
                            self.share_status = Some("Link copied");
                            self.onboarding_step = None;
                            crate::engagement::mark_onboarding_complete();
                            crate::engagement::track("onboarding_completed");
                            crate::engagement::track("share_link_copied");
                        }
                    }
                }
            });
        ui.add_space(4.0);
    }

    fn resume_ui(&mut self, ui: &mut egui::Ui) {
        let Some(query) = self.resume_query.clone() else {
            return;
        };
        ui.horizontal_wrapped(|ui| {
            if ui.button("↺ Resume last experiment").clicked() {
                self.apply_query(&query);
                self.resume_query = None;
                crate::engagement::track("returning_experiment_resumed");
            }
            if ui.small_button("×").on_hover_text("Dismiss").clicked() {
                self.resume_query = None;
            }
        });
    }

    fn tab_hint(tab: PlaygroundTab) -> &'static str {
        match tab {
            PlaygroundTab::GridPlanners => "Draw walls, drag start and goal, race four planners.",
            PlaygroundTab::Sampling => {
                "Replay RRT* iterations, or explore completed sampling-planner trees."
            }
            PlaygroundTab::Parking => "Inspect real parking poses, gear changes and the car's full body, or run live driving.",
            PlaygroundTab::Localization => {
                "Pause noisy observations. Step through range sensing with PF or position fixes with EKF."
            }
            PlaygroundTab::Slam => {
                "Compare maps at loop closure, replay classic SLAM, or drive and map a world."
            }
            PlaygroundTab::AdmmFormation => {
                "Compare four robots' plans and next commands under the same noisy observations."
            }
            PlaygroundTab::ControllerArena => {
                "Pause three path trackers. Inspect their applied turns and errors at the same time."
            }
            PlaygroundTab::Mppi => {
                "Inspect candidate futures, their weights and the next MPPI command, or run live control."
            }
            PlaygroundTab::Pushing => "Explore sticking and sliding, or deliver a box with MPPI.",
            PlaygroundTab::Arm => "Explore arm poses, or compare joint and Cartesian tracking at the same time.",
            PlaygroundTab::DroneRace => {
                "Fly a 3D quadrotor race: five gates, three cameras, one autonomous pilot."
            }
            PlaygroundTab::DriveReplay => {
                "Why did the robot not arrive? Open a recorded drive, go back and forth, and ask."
            }
            PlaygroundTab::PlanReplay => {
                "Why does the arm find no path? Open a recorded plan, see what touches, try what helps."
            }
            PlaygroundTab::YourArm => {
                "Drop the folder with the URDF or xacro file of your robot: see what is wrong with it, and let the arm plan."
            }
            PlaygroundTab::YourRobot => {
                "Does your robot drive with Nav2? Drop its nav2_params.yaml or a behavior tree: see what Nav2 itself would refuse or ignore, save it corrected, and watch it drive."
            }
            PlaygroundTab::YourMap => {
                "Drop a 3D map of your site: see where your robot can drive, over ramps and between storeys, and what is in its way where it cannot."
            }
            PlaygroundTab::Explore => {
                "A robot in a building that it has no map of. It makes one, remembers what it sees, and finds the cup."
            }
            PlaygroundTab::Fetch => {
                "A robot on legs with an arm fetches a box: lift, door, stairs. See what its cameras and lidar see, what it plans, and what the controller does."
            }
        }
    }
}

impl PlaygroundTab {
    fn from_slug(value: &str) -> Option<Self> {
        match value {
            "grid" => Some(Self::GridPlanners),
            "sampling" => Some(Self::Sampling),
            "parking" => Some(Self::Parking),
            "localization" => Some(Self::Localization),
            "slam" => Some(Self::Slam),
            "admm" => Some(Self::AdmmFormation),
            "arena" => Some(Self::ControllerArena),
            "mppi" => Some(Self::Mppi),
            "pushing" => Some(Self::Pushing),
            "arm" => Some(Self::Arm),
            "drone" => Some(Self::DroneRace),
            "replay" => Some(Self::DriveReplay),
            "plan" => Some(Self::PlanReplay),
            "urdf" => Some(Self::YourArm),
            "nav2" => Some(Self::YourRobot),
            "map3d" => Some(Self::YourMap),
            "explore" => Some(Self::Explore),
            "fetch" => Some(Self::Fetch),
            _ => None,
        }
    }
}

const TABS: [PlaygroundTab; 18] = [
    PlaygroundTab::GridPlanners,
    PlaygroundTab::Sampling,
    PlaygroundTab::Parking,
    PlaygroundTab::Localization,
    PlaygroundTab::Slam,
    PlaygroundTab::AdmmFormation,
    PlaygroundTab::ControllerArena,
    PlaygroundTab::Mppi,
    PlaygroundTab::Pushing,
    PlaygroundTab::Arm,
    PlaygroundTab::DroneRace,
    PlaygroundTab::DriveReplay,
    PlaygroundTab::PlanReplay,
    PlaygroundTab::YourArm,
    PlaygroundTab::YourRobot,
    PlaygroundTab::YourMap,
    PlaygroundTab::Explore,
    PlaygroundTab::Fetch,
];

/// Below this width \[points\] the controls move below the scene (phones).
const NARROW_WIDTH: f32 = 700.0;
/// Below this width \[points\] the tab row no longer fits the header and
/// becomes a drop-down.
const TAB_ROW_WIDTH: f32 = 2100.0;

impl PlaygroundApp {
    fn controls_ui(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        match self.tab {
            PlaygroundTab::GridPlanners => self.grid_demo.controls(ctx, ui),
            PlaygroundTab::Sampling => self.sampling_demo.controls(ctx, ui),
            PlaygroundTab::Parking => self.parking_demo.controls(ctx, ui),
            PlaygroundTab::Localization => self.localization_demo.controls(ctx, ui),
            PlaygroundTab::Slam => self.slam_demo.controls(ctx, ui),
            PlaygroundTab::AdmmFormation => self.admm_demo.controls(ctx, ui),
            PlaygroundTab::ControllerArena => self.controller_arena_demo.controls(ctx, ui),
            PlaygroundTab::Mppi => self.mppi_demo.controls(ctx, ui),
            PlaygroundTab::Pushing => self.pushing_demo.controls(ctx, ui),
            PlaygroundTab::Arm => self.arm_demo.controls(ctx, ui),
            PlaygroundTab::DroneRace => self.drone_race_demo.controls(ctx, ui),
            PlaygroundTab::DriveReplay => self.drive_replay_demo.controls(ctx, ui),
            PlaygroundTab::PlanReplay => self.plan_replay_demo.controls(ctx, ui),
            PlaygroundTab::YourArm => self.your_arm_demo.controls(ctx, ui),
            PlaygroundTab::YourRobot => self.your_robot_demo.controls(ctx, ui),
            PlaygroundTab::YourMap => self.your_map_demo.controls(ctx, ui),
            PlaygroundTab::Explore => self.explore_demo.controls(ctx, ui),
            PlaygroundTab::Fetch => self.fetch_demo.controls(ctx, ui),
        }
    }

    fn scene_ui(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        match self.tab {
            PlaygroundTab::GridPlanners => self.grid_demo.scene(ctx, ui),
            PlaygroundTab::Sampling => self.sampling_demo.scene(ctx, ui),
            PlaygroundTab::Parking => self.parking_demo.scene(ctx, ui),
            PlaygroundTab::Localization => self.localization_demo.scene(ctx, ui),
            PlaygroundTab::Slam => self.slam_demo.scene(ctx, ui),
            PlaygroundTab::AdmmFormation => self.admm_demo.scene(ctx, ui),
            PlaygroundTab::ControllerArena => self.controller_arena_demo.scene(ctx, ui),
            PlaygroundTab::Mppi => self.mppi_demo.scene(ctx, ui),
            PlaygroundTab::Pushing => self.pushing_demo.scene(ctx, ui),
            PlaygroundTab::Arm => self.arm_demo.scene(ctx, ui),
            PlaygroundTab::DroneRace => self.drone_race_demo.scene(ctx, ui),
            PlaygroundTab::DriveReplay => self.drive_replay_demo.scene(ctx, ui),
            PlaygroundTab::PlanReplay => self.plan_replay_demo.scene(ctx, ui),
            PlaygroundTab::YourArm => self.your_arm_demo.scene_ui(ctx, ui),
            PlaygroundTab::YourRobot => self.your_robot_demo.scene(ctx, ui),
            PlaygroundTab::YourMap => self.your_map_demo.scene(ctx, ui),
            PlaygroundTab::Explore => self.explore_demo.scene(ctx, ui),
            PlaygroundTab::Fetch => self.fetch_demo.scene(ctx, ui),
        }
    }

    /// Title, one-line description, and the panel's extras above the controls.
    fn panel_intro(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        ui.add_space(4.0);
        ui.heading(Self::tab_label(self.tab));
        crate::ui_kit::hint(ui, Self::tab_hint(self.tab));
        ui.add_space(2.0);
        self.resume_ui(ui);
        self.onboarding_ui(ctx, ui);
    }

    fn select_tab(&mut self, tab: PlaygroundTab) {
        if self.tab != tab {
            self.save_current_experiment();
            crate::engagement::track("tab_changed");
        }
        self.tab = tab;
        self.share_status = None;
    }

    fn header_ui(&mut self, ctx: &egui::Context, ui: &mut egui::Ui, narrow: bool) {
        let tab_menu = ctx.screen_rect().width() < TAB_ROW_WIDTH;
        ui.horizontal(|ui| {
            ui.hyperlink_to(
                egui::RichText::new("RustRobotics")
                    .strong()
                    .color(egui::Color32::WHITE),
                "../",
            )
            .on_hover_text("Back to the project page");
            ui.add_space(6.0);
            if tab_menu {
                let mut selected = self.tab;
                egui::ComboBox::from_id_salt("tab_select")
                    .selected_text(Self::tab_label(self.tab))
                    .show_ui(ui, |ui| {
                        for tab in TABS {
                            ui.selectable_value(&mut selected, tab, Self::tab_label(tab));
                        }
                    });
                if selected != self.tab {
                    self.select_tab(selected);
                }
            } else {
                for tab in TABS {
                    if ui
                        .selectable_label(self.tab == tab, Self::tab_label(tab))
                        .clicked()
                    {
                        self.select_tab(tab);
                    }
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let recent = self.recent_experiments.clone();
                if !recent.is_empty() {
                    ui.menu_button("⏱", |ui| {
                        ui.label(egui::RichText::new("Recent experiments").small().weak());
                        for experiment in recent {
                            if ui.button(&experiment.label).clicked() {
                                self.apply_query(&experiment.query);
                                crate::engagement::track("returning_experiment_resumed");
                                ui.close_menu();
                            }
                        }
                    })
                    .response
                    .on_hover_text("Recent experiments");
                }
                let share = if narrow { "🔗" } else { "🔗 Share" };
                if ui
                    .button(share)
                    .on_hover_text("Copy a link to this exact experiment")
                    .clicked()
                {
                    let url = crate::share::share_url(&self.share_query());
                    ctx.copy_text(url);
                    self.save_current_experiment();
                    self.share_status = Some("Link copied");
                    crate::engagement::track("share_link_copied");
                }
                if let Some(status) = self.share_status {
                    ui.label(
                        egui::RichText::new(status)
                            .small()
                            .color(crate::ui_kit::ACCENT),
                    );
                }
            });
        });
    }
}

impl eframe::App for PlaygroundApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.grid_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::GridPlanners);
        self.controller_arena_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::ControllerArena);
        self.localization_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::Localization);
        self.parking_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::Parking);
        self.arm_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::Arm);
        self.slam_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::Slam);
        self.admm_demo
            .begin_frame(ctx, self.tab == PlaygroundTab::AdmmFormation);
        self.take_files(ctx);
        let screen = ctx.screen_rect();
        let narrow = screen.width() < NARROW_WIDTH
            || (self.tab == PlaygroundTab::DroneRace && screen.height() < 520.0);
        if self.touch_sized != Some(narrow) {
            crate::ui_kit::set_touch_sized(ctx, narrow);
            self.touch_sized = Some(narrow);
        }
        let bar = ctx.style().visuals.extreme_bg_color;
        egui::TopBottomPanel::top("header")
            .frame(
                egui::Frame::new()
                    .fill(bar)
                    .inner_margin(egui::Margin::symmetric(12, 8)),
            )
            .show(ctx, |ui| self.header_ui(ctx, ui, narrow));

        if self.tab == PlaygroundTab::DroneRace && self.drone_race_demo.cinema() {
            egui::CentralPanel::default()
                .frame(egui::Frame::new().fill(bar).inner_margin(0))
                .show(ctx, |ui| self.drone_race_demo.scene(ctx, ui));
        } else if narrow {
            // Phones: the scene first, the controls below it (scroll down).
            egui::CentralPanel::default().show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.scene_ui(ctx, ui);
                        ui.separator();
                        self.panel_intro(ctx, ui);
                        self.controls_ui(ctx, ui);
                        ui.add_space(24.0);
                    });
            });
        } else {
            egui::SidePanel::left("controls")
                .resizable(true)
                .default_width(320.0)
                .width_range(260.0..=440.0)
                .frame(
                    egui::Frame::new()
                        .fill(ctx.style().visuals.panel_fill)
                        .inner_margin(egui::Margin::symmetric(14, 10)),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            self.panel_intro(ctx, ui);
                            ui.separator();
                            self.controls_ui(ctx, ui);
                            ui.add_space(12.0);
                        });
                });
            egui::CentralPanel::default()
                .frame(
                    egui::Frame::new()
                        .fill(ctx.style().visuals.extreme_bg_color)
                        .inner_margin(16),
                )
                .show(ctx, |ui| self.scene_ui(ctx, ui));
        }
        self.controller_arena_demo
            .finish(ctx, self.tab == PlaygroundTab::ControllerArena);
        self.grid_demo
            .finish(ctx, self.tab == PlaygroundTab::GridPlanners);
        self.arm_demo.finish(ctx, self.tab == PlaygroundTab::Arm);
        self.slam_demo.finish(ctx, self.tab == PlaygroundTab::Slam);
        self.admm_demo
            .finish(ctx, self.tab == PlaygroundTab::AdmmFormation);
        self.mppi_demo.finish(ctx, self.tab == PlaygroundTab::Mppi);
        self.parking_demo
            .finish(ctx, self.tab == PlaygroundTab::Parking);
        self.localization_demo
            .finish(ctx, self.tab == PlaygroundTab::Localization);
    }
}
