# rust_robotics_playground

Interactive browser-ready demos for RustRobotics algorithms. This crate is
**not** published to crates.io; it ships with the repository for local debug
and GitHub Pages deployment.

## Run locally (native)

```bash
cargo run -p rust_robotics_playground
cargo run --release -p rust_robotics_playground -- drive.rrnav   # look at a recorded drive
cargo run --release -p rust_robotics_playground -- plan.rrarm    # or at a recorded plan of an arm
cargo run --release -p rust_robotics_playground -- task.rrtask   # or at a task of many steps
cargo run --release -p rust_robotics_playground -- map.pcd       # or where a robot can drive in a 3D map
```

## Run in the browser (WASM)

Install [Trunk](https://trunkrs.dev/) and serve from this directory:

```bash
rustup target add wasm32-unknown-unknown
cd crates/rust_robotics_playground
RUSTFLAGS='--cfg getrandom_backend="wasm_js"' trunk serve --public-url /
```

Release build (matches GitHub Pages; `index.html` selects the size-tuned
`wasm-release` cargo profile from the workspace `Cargo.toml`):

```bash
RUSTFLAGS='--cfg getrandom_backend="wasm_js"' trunk build --release --public-url /rust_robotics/playground/
```

Live demo: https://rsasaki0109.github.io/rust_robotics/playground/

## Choose an experiment

The [showcase](https://rsasaki0109.github.io/rust_robotics/) groups all fourteen
interactive demos by what a visitor wants to try:

| Topic | Experiments |
| --- | --- |
| Planning | Grid planners, sampling planners, parking, your 3D map (from a PCD, PLY or LAS file) |
| Localization & SLAM | Belief update lab, live PF/EKF, LiDAR SLAM and classical SLAM replays |
| Control | Controller arena, drive replay, MPPI, ADMM formation |
| Manipulation & flight | Arm lab, your arm (from its URDF or xacro file), plan replay, box pushing, drone race |

Selecting a topic changes the real screenshot preview, suggested experiment,
and demo list. Topic URLs such as `?topic=perception` reopen that selection;
All experiments restores the complete list. Demo links use the same Pages
project prefix as the deployed application. The gallery below links to the
corresponding native Rust implementations.

## Layout

Each demo splits into `controls()` (widgets in the left side panel, or below
the scene on screens narrower than 700 px) and `scene()` (simulation step,
drawing, and a one-line status). Per-frame logic lives in `scene()` so it
keeps running whatever the panel shows. Shared look and helpers (dark theme,
`fit_rect`, section headings, legends, the playback bar) are in `ui_kit.rs`.

The landing-page screenshots in `docs/assets/playground/` come from
`./scripts/capture_playground_thumbs.sh` (rebuild + headless Chromium).

## First visit and saved experiments

New browser visitors see a 30-second mission that runs all four grid planners
on the same map and saves the result as a reproducible URL. The playground
stores at most five recent experiments and the last saved configuration in the
browser's local storage; no account is required and this data is not sent by
the playground.

All tabs encode their important configuration in share links:

- Grid Planners: planner, endpoints, obstacle map, search visibility, expansion step,
  playback state, and viewing rate; the [time-aware route lab](../../docs/time_aware_route_lab.md)
  also shares gate timing, edited walls, selected cell, replay tick and future visibility
- Sampling Planners: planner, start, goal, and circular obstacles; RRT* also
  shares seed, iteration, pause/play state, and replay rate with full map precision
- Parking: the car's start pose and the goal pose
- Localization: live filter and measurement-noise scale; the [belief update lab](../../docs/localization_belief_lab.md) also restores seeded hypotheses, landmark evidence, phase and selected particle
- SLAM: algorithm, timeline frame, and playback state (LiDAR loop closure:
  map view and scenario; Drive: world, drawn walls, error sliders, people)
  The [occupancy evidence lab](../../docs/occupancy_evidence_lab.md) also shares
  exact sensor/return positions, evidence increments, cell selection and batch.
  The [frontier exploration lab](../../docs/frontier_exploration_lab.md) shares
  the exact world, endpoints, sensor range, decision weights and replay cursor.
- ADMM Formation: noise, visible runs, timeline frame, and playback state
- Controller Arena: path preset (or the course you drew), target speed, and
  turn response, exact replay frame, playback state, replay rate, and selected controller
- Drive Replay: which of the built-in drives, and the moment if paused. An opened
  recording is not shared, as it stays on the visitor's computer
- Plan Replay: which of the built-in plans and tasks. An opened one is not shared either
- Your Arm: which of the built-in arms, and whether there is a box in the way. Files that
  were opened are not shared either
- MPPI: sample count, horizon, temperature λ, noise σ, moving obstacles,
  start, goal, and obstacles
- Pushing: goal pose, pusher friction, run state, and obstacles; Contact lab:
  current pose, face, contact offset, commanded velocity, and friction
- Drone Race: pilot mode, course, camera, replay frame, playback state, slow motion,
  flight trail, prediction, cinema view, ghost visibility, manual input recording,
  custom gate layout, and editor state

## Engagement event hooks

The WASM app emits DOM events without making network requests. A Pages-level
analytics integration can subscribe to events prefixed with
`rust-robotics:`, including `playground_loaded`, `preset_started`,
`experiment_completed`, `onboarding_completed`, `share_link_copied`, and
`returning_experiment_resumed`. This keeps analytics optional and separates it
from the robotics code.

## Reproducible links

Use **Share** in the header to copy a URL for the active demo. Grid
planner links preserve the selected planner, start and goal cells, and the full
obstacle map. Controller Arena links preserve the path preset, target speed,
turn-response disturbance, replay frame, playback state, replay rate, and selected
controller. For example,
`?tab=arena&preset=hairpin&arena_frame=100&arena_playing=0&arena_focus=stanley`
opens the identical comparison paused at 10.0 seconds with Stanley selected.
Every other tab's link also preserves its
configuration (see the list above).

## Tabs

- **Drone Race** — fly against a seeded MPPI ghost, or watch the autonomous
  pilot, using the same 3-D quadrotor attitude model and five oriented gates.
  **Edit course:** drag numbered gates in Top view to change X/Y or Side view
  to change X/Z. The 3D preview highlights the selected gate. Undo/Reset review
  edits, Cancel returns to the paused original attempt, and Fly course starts
  a fresh attempt on the draft. Share in the editor opens the same draft;
  Share during flight includes the custom course and any recorded manual inputs.
  **You vs autopilot:** W/S forward/back, A/D left/right, E/Q climb/descend;
  arrow keys also steer. The screen pad supports simultaneous touches.
  Release to brake and stabilize. Space starts/pauses; R starts a new attempt.
  Replay and the timeline review your recorded commands; sharing includes
  those inputs and restores the same pose. A received recording is a replay;
  choose New attempt to fly yourself. Neon Slalom changes direction and altitude;
  Sky Climb adds a taller ascent. Chase follows the drone, Pilot rotates with
  its attitude, and Course shows the whole circuit. Pause, single-step, seek,
  or replay in slow motion; sharing restores the same flight frame and view.
  **Cinema view** fills the scene, with camera buttons and a way back to the
  controls. In Autopilot mode, Space pauses and R replays. Use 1/2/3 to switch cameras,
  Escape to leave cinema view. The cyan trail is flown history; the dotted
  amber line is the autonomous controller's warm-start prediction; the purple
  wireframe in manual mode is the opponent at your simulation time. Histories are computed
  incrementally so a shared mid-flight frame yields to the browser while it
  loads. A ground contact or time limit is displayed separately from finishing.
  [Design, model limits, and recording instructions](../../docs/drone_race_project.md).
- **Grid Planners** — A\*, Dijkstra, JPS, Theta\* with click-to-edit obstacles.
  **Time-aware routes** compares actual SIPP paths with and without a known
  gate reservation: wait, detour, or report no route within the horizon. Edit
  timing and walls, inspect a cell's safe intervals, and share the exact tick.
  Replay actual A\* and Dijkstra expansions, pause, single-step, or seek before
  revealing the final route. Detour and No route provide editable examples;
  sharing restores the same expanded cells and paused step. All four use the
  same grid, robot radius, and diagonal collision rules. [Search replay](../../docs/grid_search_replay.md).
- **Sampling Planners** — replay real RRT\* samples, insertions, rejections,
  and rewires. Jump to the first path, next shorter route, or next rewire; inspect
  the prefix-only path-length graph and share the exact seed, map, and iteration.
  RRT, Informed RRT\*, and PRM also reveal their completed trees or roadmaps.
  Drag the start/goal, edit circular obstacles, or compare completed runs.
  [Replay guide](../../docs/rrt_star_replay.md).
- **Parking** — Hybrid A\* with a rectangular car footprint and Reeds-Shepp
  shots: drag out a goal pose and the car drives the plan, reversing where it
  has to.
- **Localization** — Seeded belief update lab with inspectable prediction, weights and resampling parents, plus live PF / EKF driving.
- **SLAM** — EKF-SLAM, FastSLAM 1.0, ICP scan matching on a canned loop, and
  a **loop closure lab** with paired front-end/pose-graph maps at one recorded
  update. Step across accepted or false loops, inspect cumulative node shifts
  and position errors, compare ambiguity checking on identical observations,
  and share the exact paused state. [Loop lab guide](../../docs/slam_loop_lab.md).
  **Occupancy evidence lab** replays actual sparse-return map updates.
  Compare farther returns with absent observations, inspect a cell's log-odds
  history, and move known sensor/return positions. [Mapping guide](../../docs/occupancy_evidence_lab.md).
  **Frontier exploration lab** uncovers hidden rooms while showing actual
  candidate scores, known-free local plans and sensing boundaries. Change
  sensor range, discovery preference, walls and endpoints.
  [Exploration guide](../../docs/frontier_exploration_lab.md).
  Also includes
  **LiDAR loop closure** (scan-to-map + pose graph on a corridor loop; toggle the
  map between front-end and loop-closed poses) with a timeline scrubber, plus
  **Drive LiDAR SLAM**: arrow-key (or auto) driving with live scan-to-map and
  loop closure, and sliders for odometry scale error, yaw drift, and range noise.
  Pick a world preset (corridor loop / pillar hall / empty box) and drag on the
  map to add walls; presets and drawn walls round-trip through share links.
  The node scans feed a log-odds occupancy grid (toggle the overlay); click the
  map to set a goal and the robot plans with A\* on that grid and follows the
  path with Pure Pursuit from its SLAM estimate, replanning as the map grows.
  **Kidnap robot** freezes the map, teleports the robot to a random free spot,
  and localizes it with likelihood-field MCL (yellow particles; the gray robot
  is the ground truth) — kidnap it again to watch the filter recover. Drive
  with the arrow keys or the on-screen joystick (touch screens). **Explore
  (frontiers)** drives to the nearest reachable boundary between known free
  and unknown space (orange) until the map is complete. **Moving people**
  are seen by the LiDAR but not in the map; when the next second of the Pure
  Pursuit arc would hit something, DWA picks a collision-free arc (yellow).
  **Ignore moving objects** keeps their scan points (purple) out of scan
  matching and the map; untick it to watch them drag the SLAM estimate.
  Loop checks and re-optimization are spread over frames so driving stays
  smooth. On phones the header collapses to a tab menu and the page scrolls.
- **ADMM Formation** — receding-horizon consensus ADMM with four agents past an L-corner.
- **MPPI** — a point-mass robot drives to a goal you drag among static and
  moving obstacles, with every sampled rollout of every step drawn and shaded
  by its weight; samples, horizon, temperature λ, and noise σ are adjustable.
- **Arm Lab** — drag a target for a two-link arm, compare both analytic IK
  branches, or move the joints with FK sliders. Play, pause, step, and snap
  reveal tip error, reachable workspace, and singular poses. Shared links keep
  the exact pose and target, paused. [Arm guide](../../docs/arm_lab.md).
  **Compare tracking** records joint-target and Cartesian DLS controllers from
  identical initial conditions with the same joint-rate budget. Inspect both
  paths and error curves with one time cursor, change damping or analytic
  branch independently, and share the exact paused step. Straight and near
  straight presets expose local singularity behavior.
  [Tracking guide](../../docs/arm_tracking.md).
- **Pushing** — quasi-static pusher-slider with face-switching MPPI: drag or turn
  the goal pose, click obstacles in or out, change the pusher friction, and watch
  the contact stick (yellow) or slide (orange). Presets for translation, a pure
  90° turn, and sideways motion; goal, friction, and obstacles round-trip
  through share links. **Contact lab** adds single pushes with a draggable
  velocity arrow, four contact faces, adjustable offset and friction, a sampled
  velocity-mode fan, and the next-step pose preview. Share preserves the pose
  and settings and starts a new trail. [Contact guide](../../docs/pushing_contact_lab.md).
- **DWA velocity lab**, inside Controller Arena — inspect actual speed/turn
  samples, predicted arcs, collision rejections and weighted costs. Compare
  look-ahead, robot radius and preferences around point obstacles, including a
  crossing point observed at each decision. Replay actual applied motion, edit
  the goal or gold point, and share the exact paused experiment.
  [Velocity lab guide](../../docs/dwa_velocity_lab.md).
- **Controller Arena** — precomputed, deterministic Pure Pursuit / Stanley /
  LQR Steer traces under identical paths and dynamics. Inspect their applied
  turns, speed, and path error at the same time. Tap either graph to seek;
  pause, step back or forward, change replay rate, and share the exact moment.
  RMSE, maximum error, distance to the goal, and turn-change metrics use only
  samples up to the selected time. [Inspector guide](../../docs/controller_inspector.md).

Controller Arena does not declare a universal winner. Its three presets and
bounded speed/turn-response controls make differences visible while keeping
the state, clock, propagation model, and limits identical for every controller.

![Controller Arena inspector](../../docs/assets/playground/arena.png)

Regenerate the gallery comparison from the same headless engine:

```bash
cargo run -p rust_robotics --example render_controller_arena_svg \
  --no-default-features --features control
```
