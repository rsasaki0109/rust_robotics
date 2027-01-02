# CLAUDE.md

## プロジェクト概要

Rustで実装したロボティクスアルゴリズム集。PythonRoboticsのRust移植。
Cargo workspaceで複数crateに分割。

## ワークスペース構成

```
crates/
├── rust_robotics_core        # 共通型・トレイト (Point2D, Pose2D, Path2D, etc.)
├── rust_robotics_planning    # 経路計画 (A*, JPS, Theta*, RRT, DWA, etc.)
├── rust_robotics_localization # 自己位置推定 (EKF, UKF, PF, Histogram Filter)
├── rust_robotics_control     # 制御 (Pure Pursuit, Stanley, LQR, MPC, etc.)
├── rust_robotics_mapping     # 地図生成 (Gaussian Grid Map, Ray Casting)
├── rust_robotics_slam        # SLAM (ICP, EKF-SLAM, FastSLAM)
├── rust_robotics_optimization # 非線形最小二乗・ファクターグラフ最適化
├── rust_robotics_manipulation # マニピュレータ (URDF, IK, 衝突判定, RRT-Connect, TOPP-RA, Cartesian)
├── rust_robotics_viz         # 可視化 (gnuplot wrapper)
├── rust_robotics_playground  # egui/WASM インタラクティブデモ (GitHub Pages, 非公開)
└── rust_robotics             # Umbrella crate (feature-gated re-exports)
```

## ビルド・テスト

```bash
cargo build --workspace              # 全体ビルド
cargo test --workspace               # 全テスト実行
cargo clippy --workspace --all-features --all-targets -- -D warnings  # lint (CI は --all-targets -- -W clippy::all -D warnings)
cargo fmt --all -- --check           # フォーマットチェック
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps  # doc警告チェック
```

## Example実行

```bash
# Headless (GUIなし)
cargo run -p rust_robotics --example headless_grid_planners --features planning
cargo run -p rust_robotics --example headless_localizers --features localization
cargo run -p rust_robotics --example headless_navigation_loop --features "planning,localization,control"
cargo run -p rust_robotics --example headless_costmap_navigation --features "planning,control"   # Nav2 相当 (docs/nav2_parity.md)
cargo run --release -p rust_robotics --example headless_navigator --features "planning,control"  # 地図・スキャン・目的地を渡すと走る Navigator (`rust_robotics::navigation`)
cargo run --release -p rust_robotics --example headless_navigator_explain --features "planning,control"  # 走行が失敗した理由と、試して確かめた直し方、記録の再生
cargo run --release -p rust_robotics --example headless_terrain_navigator --features "planning,control"  # 3D の点群地図で坂・橋・2 階をまたいで走る (`navigation::terrain::TerrainNavigator`、面の抽出は `planning::surface_map`)。テストは `cargo test --release -p rust_robotics --test terrain` (遅い 2 件は release だけ)
cargo run --release -p rust_robotics --example headless_stairs --features "planning,control"  # 脚 (2・4・6 本) で階段を上る。足を置く場所は `planning::walker::Walker`、階段の面は `SurfaceMap` (max_step 0.06 以上・5 cm のマス)。関節と釣り合いはロボット側の歩行制御に任せる
cargo run --release -p rust_robotics --example headless_dog_errand --features "planning,control,manipulation"  # 腕つきの四脚がエレベーターを呼んで上がり、ドアを開け、箱を取り、階段で運び下ろす (`examples/support/errand.rs`、README 冒頭の動画と同じ動き)。体と腕をまとめて計画するのは `manipulation::mobile` (`on_moving_base`、ドアや引き出しは `open`)、階段かエレベーターかは `planning::storeys::route`。ボタン・ドア・箱の正確な場所は手のカメラの点群から `manipulation::find` で見つける (後ろに `-- 0.4 1.2 -0.1 0.15` のように付けると箱とボタンの場所が変わる)。途中の失敗は自分でやり直す (`-- moves@83 drops@100 sticks@0 no-lift@0` で、箱を動かす・落とさせる・ドアを引っかける・エレベーターを止める。Fetch タブではボタン。手順は `errand()` (`core::routine`)、箱がまだあるかは `find::still_there`)。playground の Fetch タブは同じ動きをブラウザで少しずつ計算し (`Errand::go_on`)、カメラ・スキャン・計画・制御を並べて見せる。テストは `cargo test --release -p rust_robotics --test errand` (release だけ)
cargo run --release -p rust_robotics --example headless_explore --features "planning,control,slam" -- MAP.yaml  # 地図のない建物を自分で回って地図を作る (アクティブ SLAM、`navigation::explore::Explorer`)。テストは `cargo test --release -p rust_robotics --test explore` (遅い 2 件は release だけ)
python3 scripts/parity/explore_bench.py nav2 ROOMS SEED OUT   # 同じ建物を SLAM Toolbox + Nav2 + explore_lite に回らせて比べる (`ours` で自分たち。ROS 2 Jazzy が要る。手順は scripts/parity/README.md)。記録した走行への自分たちの SLAM は `--example explore_bench -- replay LOG`
cargo run --release -p rust_robotics --example headless_spatial_memory --features "planning,control"  # 物の場所とふさがっていた道を日をまたいで覚える (`navigation::memory::SpatialMemory`、`Navigator::set_doubts`)。画面は playground の Explore タブ
cargo run --release -p rust_robotics --example headless_terrain_explain --features "planning,control"  # 3D で道がない理由を場所と数字で言い、足りる上限も試して示す (`TerrainNavigator::explain`、`SurfaceMap::why_not`)。地図の荒れや点の抜けが原因なら、それも直し方つきで言う (`SurfaceMap::faults`)
python scripts/recorded_maps/run.py fetch FOLDER   # 公開されている計測済みの 3D 地図 (街路・2 階建ての建物) で走行を試す。続けて drive / replay / kerbs。データはリポジトリに入れない (約 9 分・1 GB)
python3 ros2_nodes/launch/navigator_action_test.py   # `navigator_node` は Nav2 のアクション `NavigateToPose`・`NavigateThroughPoses`・`FollowWaypoints` でも目的地を受け、経路だけの計算・渡された経路の走行・後退や回転 (`ComputePathToPose`・`FollowPath`・`BackUp` など。Rust からは `navigation::orders`) も受け、地図から見て行けない場所は走り出す前に言い (`NAVIGATOR_UNREACHABLE`、Rust からは `Navigator::unreachable`、Nav2 との比較は `scripts/parity/round_bench.py`)、人の操縦もぶつからないように助け (`AssistedTeleop`、Rust からは `navigation::by_hand`、地図や自分の場所がなければ `Navigator::without_map`、探索の途中でも代われる、Nav2 との比較は `scripts/parity/teleop_bench.py`)、起動待ち (`get_state`、`lifecycle.rs`) にも答える (Nav2 付属の見本プログラムをそのまま動かす比較は `scripts/parity/nav2_programs.py`) (`action.rs`、`nav2_simple_commander` や `routine.py` がそのまま使える)。腕つきの用事を Nav2 と比べるのは `scripts/parity/routine_mobile_bench.py` の `--driver ours`
NAVIGATOR_EXPLORE=map.yaml ros2_nodes/navigator_node/target/release/navigator_node   # ROS 2 で起動するだけで地図を作って戻る (続けて AMCL なしで目的地へ走れる)。次の日は NAVIGATOR_LOCALIZE=true、物と閉まった道の記憶は NAVIGATOR_MEMORY=FILE (docs/ros2_integration.md)。テストは `python3 ros2_nodes/launch/navigator_explore_test.py`
ros2 launch ros2_nodes/launch/navigator.launch.py robot:=turtlebot3_burger map:=home.yaml check:=move   # 実機向け: 点検 → 地図がなければ作って戻る → 目的地へ (docs/ros2_integration.md)。テストは `python3 ros2_nodes/launch/navigator_launch_test.py`
python3 ros2_nodes/launch/robot_check.py --move   # 走る前の点検 (Nav2 を使い続ける人にも。ビルド不要)。通信・時刻・座標・センサーの取り付け・オドメトリの間違いと直し方を言う。テストは `python3 ros2_nodes/launch/robot_check_test.py` (ROS 不要。わざと間違えた仮想ロボット)
python3 ros2_nodes/launch/robot_check.py --bag PATH   # 同じ点検を `ros2 bag record` の記録に。テストは `python3 ros2_nodes/launch/robot_check_bag_test.py` (ROS が要る)。本物のロボットの公開記録での確認は `scripts/recorded_robots` (fetch.py → judge.py → truth.py。データはリポジトリに入れない)。同じ記録での地図作りと自己位置推定を SLAM Toolbox・AMCL と比べるのは `slam.py` (`map` → `localize`、`--ours` で自分たちだけやり直し)
python3 ros2_nodes/launch/why_stopped.py   # Nav2 を使い続ける人向け: 横で動かしておくと、止まった・失敗した理由をその場で言う (ビルド不要、聞くだけでロボットには何も送らない、`/why_stopped` にも出す)。判断は ROS を知らない `Watch`。テストは `python3 ros2_nodes/launch/why_stopped_test.py`、本物の Nav2 での比較は `scripts/parity/nav2_stranded.py --watch` → `watch_score.py`
python3 ros2_nodes/launch/why_failed.py   # MoveIt を使い続ける人向け: 横で動かしておくと、計画や動作が失敗した理由と直し方をその場で言う (ビルド不要、腕には何も命令しない、`/why_failed` にも出す)。`/pipeline_state` とログを聞き、`move_group` のサービスに確かめる。判断は `Why` (ROS を知らない)。MoveIt が「成功」と言う間違い (角度を度で渡すと限界まで動く、ない部品の名前) も言う。テストは `python3 ros2_nodes/launch/why_failed_test.py` (MoveIt は不要、`moveit_msgs` だけ)、本物の MoveIt での比較は `scripts/parity/arm_stranded.py`
python3 ros2_nodes/launch/round_check.py places.yaml --go   # Nav2 を使い続ける人向け: 回る場所の一覧を渡すと、行けない場所とその理由を走り出す前に言う (ビルド不要、`--go` なしは見るだけ、`--go-if-all` は全部行けるときだけ走る。`routine.py --look-ahead` も同じ確認)。テストは `python3 ros2_nodes/launch/round_check_test.py`、本物の Nav2 での比較は `scripts/parity/round_bench.py` の `checked`
python3 ros2_nodes/launch/routine.py ros2_nodes/launch/routine_example.yaml   # Nav2・MoveIt を使い続ける人向け: 手順のファイルを渡すと、失敗しても自分でやり直す (ビルド不要、`--check` はファイルの検査だけ)。規則は `core::routine` と同じで、`core` の `tests/routine_cases.json` で照合する (規則を変えたら両方直して `UPDATE=1 cargo test -p rust_robotics_core --test routine_cases`)。テストは `python3 ros2_nodes/launch/routine_test.py`、本物の Nav2 での比較は `scripts/parity/routine_bench.py`。腕は `move_arm` で MoveIt に頼む (`routine_arm_example.yaml`、比較は `scripts/parity/routine_arm_bench.py`)。台車と腕を 1 つのファイルで動かすのは `routine_mobile_example.yaml` (比較は `scripts/parity/routine_mobile_bench.py`)
ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml   # Nav2 を使い続ける人向け: AMCL と SLAM Toolbox の代わり (`locator_node`、`navigation::locate::Locator`)。地図がなければ走らせている間に作り、あれば最初の位置を教えなくても見つける。`nav2:=params.yaml` で Nav2 も起動。`new_map:=home2.yaml` を足すと、前の地図の続きを作り、変わった所を直して別のファイルに書く (`Explorer::going_on`、比較は `scripts/parity/go_on_bench.py`、テストは `cargo test -p rust_robotics --test go_on`)。テストは `python3 ros2_nodes/launch/locator_test.py`、比較は `scripts/parity/locate_bench.py`
# 進入禁止・速度制限の区域: `rust_robotics::navigation::zones::Zones` (Nav2 の keepout / speed filter の設定ファイルも読める。navigator_node では NAVIGATOR_ZONES)
# 円でないロボット: `NavigatorConfig::footprint` (Nav2 の footprint の書き方は `Footprint::from_nav2`、navigator_node では NAVIGATOR_FOOTPRINT)。向きも考えて計画し、狭い所では後退や切り返しをする。比較は parity_benchmark の `--long`
cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml --map MAP.yaml --from 0,0 --to 5,2   # Nav2 の設定ファイルを引き継いで走る (`navigation::nav2::Nav2Params`、navigator_node では NAVIGATOR_NAV2_PARAMS)。引き継いだもの・挙動が変わるもの・使わないもの・つづり間違いを報告
cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml --check   # Nav2 を使い続ける人向けの設定ファイル検査 (`navigation::nav2::check::Check`): 起動しない値・黙って無視される名前・効かない設定を行番号つきで指摘。`--fix OUT.yaml` で、疑いのない間違いだけを直したファイルを書く (コメントは残る。playground の Your Robot タブのボタンも同じ)。終了コード 0/1/2、`--strict` で無視される名前も 1 (GitHub Action `actions/check-nav2` が使う)。`--nav2 humble|jazzy|kilted|lyrical` で版を選び、`--upgrade-from jazzy --nav2 lyrical` で版を上げると変わることだけを出す (`Check::upgrade`)。起動はするが走ると困る設定 (`check/advice.rs`、`Check::advice`) は測った数字つきで別に言い、`--tune OUT.yaml` を選んだときだけ直す (`--fix` と終了コードには影響しない)。載せるのは `scripts/parity/settings_bench.py` で本物の Nav2 を走らせ、別の建物でも差が出たものだけ。設定名の一覧 `navigation/nav2/parameters/*.tsv` は `scripts/parity/nav2_parameters.py` が 版ごとに Nav2 自身から作る (手で直さない。Humble・Lyrical は Docker で、通信が混ざらないよう 1 つずつ)
cargo run --release -p rust_robotics --bin rr-nav -- tree.xml --check   # Nav2 のビヘイビアツリーも同じ検査・`--fix`・`--upgrade-from` (`check/trees.rs`)。部品と項目の一覧 `navigation/nav2/trees/*.tsv` は `scripts/parity/nav2_trees.py` が版ごとに Nav2 自身から作る (手で直さない)。照合は `scripts/parity/nav2_tree_check.py`
cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml tree.xml --check   # 設定ファイルとツリーの組み合わせ検査 (`check/names.rs`、`Known::with_parameters`): ツリーが呼ぶ計画・制御・回復動作の名前が設定にあるか。ツリーだけ見るなら `tree.xml --with nav2_params.yaml`。照合は `scripts/parity/nav2_pair_check.py`
cargo run --release -p rust_robotics --example replay_drive -- FILE   # 記録した走行 (navigator_node の NAVIGATOR_RECORD) をそのまま再現。3D の走行 (`navigation::terrain::record::TerrainRecorder`、`headless_terrain_navigator -- FILE` や `headless_recorded_map` の RECORD=FILE で録る) も同じ
cargo run --release -p rust_robotics_playground -- FILE   # 記録した走行を画面で見返す (ブラウザ版は playground の Drive Replay タブ。腕の計画 .rrarm と作業 .rrtask は Plan Replay タブ、URDF・xacro とそのフォルダ・.zip は Your Arm タブ、nav2_params.yaml は Your Robot タブ、3D 地図の点群 .pcd / .ply / .las と 3D の走行の記録は Your 3D Map タブ。読み取りは `core::point_cloud_file`)
cargo run --release -p rust_robotics --example tile_map -- MAP.yaml FOLDER   # 大きな地図をタイルに分割 (Navigator::with_tiles)
cargo run --release -p rust_robotics --bin rr-arm -- robot.urdf --to 0.4,0.2,0.4              # 自分の腕の URDF を渡すだけで設定・問題の指摘・計画まで (xacro も ROS・Python なしでそのまま読める: `robot.urdf.xacro 名前:=値`、`--urdf OUT` で変換だけ。MoveIt の `*_moveit_config` フォルダも渡せて、グループ・姿勢・上限を引き継ぎ、SRDF の見落としを指摘。`--fix-srdf FOLDER` で、当たるのに Never とされた行を外した SRDF を書き出し、MoveIt でそのまま使える。`--from 場所 --upright 5` で工具を傾けずに運ぶ計画。`--check` は問題の指摘だけで終了コード 0/1/2 (GitHub Action `actions/check-moveit` が使う)。`--save FOLDER` でプログラムと SRDF も書く。MoveIt Setup Assistant 相当)
cargo run --release -p rust_robotics --bin rr-arm -- my_moveit_config --check --fix FOLDER   # MoveIt を使い続ける人向けの YAML 検査 (`manipulation::moveit_check::Config`): kinematics / joint_limits / ompl_planning / moveit_controllers / ros2_controllers を行番号つきで指摘し、疑いのない間違いだけを直したファイルを書く (Your Arm タブのボタンと actions/check-moveit も同じ)。`--ros humble|jazzy|kilted|lyrical` で版を選び (既定は Jazzy)、`--upgrade-from humble --ros lyrical` で版を上げると変わることだけを出す (`Config::upgrade`、`Config::correct_from`)。設定名の一覧 `moveit_check/names/*.tsv` は `scripts/parity/moveit_parameters.py` が版ごとに MoveIt と ros2_control から作る (手で直さない。Humble・Lyrical は Docker で)。照合は `scripts/parity/moveit_config_check.py` と `moveit_check_compare.py`。起動はするが動かすと困る設定 (`moveit_check/advice.rs`、`Check::advice`) は測った数字つきで別に言い、`--tune FOLDER` を選んだときだけ直す (`--fix` と終了コードには影響しない)。載せるのは `scripts/parity/arm_settings_bench.py` で本物の MoveIt に計画させ、別の腕でも差が出たものだけ
cargo run -p rust_robotics --example headless_arm_motion_planning --features manipulation        # MoveIt 相当 (docs/moveit_parity.md)
cargo run --release -p rust_robotics --example headless_arm_constraints --features manipulation  # 工具を傾けずに運ぶ (拘束つき計画)
cargo run --release -p rust_robotics --example headless_pick_and_place --features manipulation   # つかむ・運ぶ・置く
cargo run --release -p rust_robotics --example headless_arm_task --features manipulation         # 指の開閉と自由に組める作業手順 (MoveIt Task Constructor 相当)
cargo run --release -p rust_robotics --example headless_arm_retry --features manipulation        # 部品を動かされたり落としたりしても自分でやり直す。手順ごとに必要なこと・終わったら成り立つことを書くと、戻る所を自動で決める (`core::routine::Routine`、no_std 可。犬のお使いも同じ部品)。テストは `cargo test --release -p rust_robotics --test table` (`COUNT=600` で通り数を増やす)
cargo run --release -p rust_robotics --example headless_arm_meshes --features manipulation       # メッシュの腕・物の衝突判定 (引数に URDF を渡せる)
cargo run --release -p rust_robotics --example headless_arm_point_cloud --features manipulation  # カメラの点群を障害物として避ける (OctoMap 相当)
cargo run --release -p rust_robotics --example headless_arm_load --features manipulation         # トレイの部品が滑らず、コップの水がこぼれない速さで運ぶ (荷物が感じる加速度の上限)
cargo run --release -p rust_robotics --example headless_arm_servo --features manipulation        # 操縦桿やカメラの指示をその場で追い、障害物に沿って滑り、行き詰まったら回り道を計画、工具を傾けない指定も可 (MoveIt Servo 相当)
cargo run --release -p rust_robotics --example headless_arm_explain --features manipulation      # 計画 (工具を傾けない指定つきも) が失敗した理由と、試して確かめた直し方 (`-- FOLDER` でファイルに残す)
cargo run --release -p rust_robotics --example headless_arm_task_explain --features manipulation # つかむ・運ぶ作業が失敗した手順と理由、試して確かめた直し方 (`-- FOLDER` で .rrtask に残す)
cargo run --release -p rust_robotics --example parity_benchmark -- export target/parity       # Nav2/MoveIt 同一問題ベンチ (scripts/parity/README.md)

# Visualization (gnuplot必要)
cargo run -p rust_robotics --example a_star --features "planning,viz"
cargo run -p rust_robotics --example rear_wheel_feedback --features "control,viz"
```

## Feature flags (umbrella crate)

- `planning`, `localization`, `control`, `mapping`, `slam`, `manipulation` — 各ドメインcrate
- `viz` — 可視化 (gnuplot依存)
- `gif` — アニメGIF出力 (純Rust、gnuplot不要。`render_gif_*` exampleで使用)
- `full` — 全feature有効
- デフォルト: `planning`, `localization`, `control`, `mapping`, `slam`, `manipulation`

## ギャラリーGIF再生成

```bash
./scripts/generate_gallery_gifs.sh   # media/gallery/*.gif を全再生成
```

README 冒頭の動画 `docs/assets/intro.webp` は `python scripts/readme_film/make.py FOLDER` で作り直す (要る物は `make.py` の先頭を参照。GPU なしだと約 2 時間)。動きと建物は `scripts/readme_film/motion` がこのライブラリで計算し (`headless_dog_errand` と同じ)、`scene.py` が Blender (Cycles) で描く

## no_std (組み込み)

- `rust_robotics_core` / `rust_robotics_localization` / `rust_robotics_control` は `--no-default-features` で no_std (+alloc) ビルド可能
- 確認: `cargo build -p rust_robotics_core -p rust_robotics_localization -p rust_robotics_control --no-default-features --target thumbv7em-none-eabihf`
- 実行デモ: `crates/rust_robotics_embedded_demo/`(workspace除外)。`./scripts/run_embedded_demo.sh` で QEMU (netduinoplus2, semihosting) 上に EKF + Pure Pursuit/PID を走らせる。詳細は `docs/embedded_demo.md`
- localization: PF/MCL/EnKF と experiments はエントロピー源が必要なため `std` feature 限定
- control: Tier 1 コントローラ(PID / Pure Pursuit / Regulated Pure Pursuit / Stanley / LQR Steer)と `collision_monitor` / `velocity_smoother` / `recovery` / `command_delay` のみ no_std。MPPI (コストマップ版は `diff_drive_mppi`、動く障害物の追跡は `moving_obstacle_tracker`) / MPC / cgmres / pusher-slider / racing / consensus ADMM は `rand` / `clarabel` が必要なため `std` feature 限定
- no_std での f64 数学は `#[cfg(not(feature = "std"))] use num_traits::Float;`(libm経由)。新モジュール追加時も同パターンを使う
- no_std モジュールで `Vec` / `vec!` を使う場合は `use alloc::vec::Vec;` をモジュール先頭に追加(`#[macro_use] extern crate alloc;` は lib.rs に既にあるので `vec!` は全体で使える)
- workspace の nalgebra / rust_robotics_core は default-features = false。std が必要なクレートは `features = ["std"]` を明示する

## CI

- GitHub Actions: `.github/workflows/ci.yml`
- 同じブランチ・PR に新しい push が来ると古い CI / ROS2 Smoke は取り消される。`main` では始まったものは最後まで走り、待ちは最新の1件だけ残る (Pages も同じ)。続けてマージすると途中のコミットの結果は残らないことがある
- build-test: build → test → test (no-default-features) → headless examples
- lint: clippy → rustdoc → fmt / deny: cargo-deny
- `.github/workflows/check-moveit.yml`: `actions/check-moveit` を例 (わざと誤った SRDF と YAML) で実際に動かす (全ブランチ)。`check-nav2.yml` は `actions/check-nav2` を同様に
- `.github/workflows/binaries.yml`: `rr-nav` / `rr-arm` の実行ファイルを Linux (x86_64・ARM)・Mac・Windows で組み立てて試す (`scripts/release/`)。手動で `publish` を付けて `main` から動かしたときだけ、タグと GitHub Release に載せる。Action は同じソースから作られた公開版があればそれを使い、なければビルドする
- 別ジョブ: package-check, wasm-check, web-smoke (Playwright で playground 全タブ, `scripts/web_smoke/`), embedded-check (thumbv7em no_std), embedded-demo (QEMU), benchmark-gate (代表 benchmark 12本の回帰ゲート), coverage (cargo-tarpaulin → Codecov), semver
- Clippy/doc/fmtは `-D warnings` でエラー扱い

## 注意事項

- docコメントで `[m]`, `[rad]` 等を書く場合は `\[m\]` とエスケープ（rustdocがリンクと誤認するため）
- bare URLは `<https://...>` で囲む（rustdoc警告回避）
