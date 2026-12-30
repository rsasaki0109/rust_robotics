use super::*;

/// Runs what is to do, without a screen.
fn settled(demo: &mut YourMapDemo) {
    let ctx = egui::Context::default();
    for _ in 0..10 {
        if demo.asks_why && demo.work.is_none() {
            demo.asks_why = false;
            demo.work = Some(Work::Why);
        }
        demo.go_on(&ctx);
    }
    assert!(demo.work.is_none());
}

fn sample(query: &str) -> YourMapDemo {
    let mut demo = YourMapDemo::default();
    demo.apply_share_query(query);
    settled(&mut demo);
    demo
}

#[test]
fn goes_upstairs_and_says_why_not() {
    let mut demo = sample("map3d_sample=storeys");
    let way = demo.map.as_ref().unwrap().way().unwrap();
    assert!(
        way.length() > 35.0 && way.says().contains("2.5 m up"),
        "{}",
        way.says()
    );
    assert!((way.at(way.length()).z - 2.5).abs() < 0.05 && way.at(0.0).z.abs() < 0.05);

    // A robot that does not climb the ramps, and the limits that would do.
    demo.limits.max_slope = 7f64.to_radians();
    demo.changed(false);
    settled(&mut demo);
    let [NoWay::Limits { short: all, config }] = &demo.why[..] else {
        panic!("{:?}", demo.why);
    };
    assert_eq!(all.len(), 1);
    assert!(short(&all[0]).contains("° steep"), "{}", short(&all[0]));
    demo.limits = *config;
    demo.changed(false);
    settled(&mut demo);
    assert!(demo.why.is_empty() && demo.map.as_ref().unwrap().way().is_some());

    // The link brings the same.
    let shared = sample(&demo.share_query());
    assert!(shared.map.as_ref().unwrap().way().is_some());
    assert!((shared.limits.max_slope - demo.limits.max_slope).abs() < 1e-3);
}

/// The sliders round what they show. That must not start the work again.
#[test]
fn comes_to_rest() {
    let mut demo = YourMapDemo::default();
    demo.apply_share_query("map3d_sample=storeys&map3d_slope=13.37&map3d_step=0.0333");
    let ctx = egui::Context::default();
    let frame = |demo: &mut YourMapDemo| {
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::SidePanel::left("controls").show(ctx, |ui| demo.controls(ctx, ui));
            egui::CentralPanel::default().show(ctx, |ui| demo.scene(ctx, ui));
        });
    };
    for _ in 0..5 {
        frame(&mut demo);
    }
    let map = demo.map.as_ref().unwrap();
    let (version, limits) = (map.version, demo.limits);
    for _ in 0..5 {
        frame(&mut demo);
        assert!(demo.work.is_none());
    }
    assert_eq!(demo.map.as_ref().unwrap().version, version);
    assert_eq!(demo.limits, limits);
}

#[test]
fn counts_ups_and_downs() {
    let heights = [0.0, 0.05, 0.0, 1.0, 0.95, 2.0, 1.0, 1.05, 0.5, 0.7];
    let points = heights.iter().enumerate();
    let points: Vec<_> = points
        .map(|(x, z)| Point3D::new(x as f64, 0.0, *z))
        .collect();
    let says = map::Way::new(points, 0.0).says();
    assert!(says.contains("2.2 m up and 1.5 m down"), "{says}");
}

#[test]
fn a_tall_robot_does_not_fit_below_the_signs() {
    let demo = sample("map3d_sample=signs&map3d_height=0.9");
    let why = demo.why[0].to_string();
    assert!(why.contains("of room above"), "{why}");
}

#[test]
fn clicks_on_the_storey_that_is_seen() {
    let mut demo = sample("map3d_sample=storeys");
    let above = Point3D::new(3.0, 6.0, building::STOREY);
    let hit = demo.click(above).unwrap();
    assert!(hit.distance(&above) < 0.15, "{hit}");
    // Without the upper storey, the lower one is there.
    demo.view.cut = Some(2.0);
    assert!(demo.click(above).unwrap().z < 0.1);
}

#[test]
fn opens_files_and_says_what_is_wrong_with_them() {
    // y up, far from the origin, two rooms that are not joined.
    let mut file = String::from("x y z\n");
    for i in 0..200 {
        for j in 0..60 {
            let (x, y) = (0.05 * f64::from(i), 0.05 * f64::from(j));
            if !(4.0..6.0).contains(&x) {
                file += &format!("{} 0.0 {}\n", 400_000.0 + x, -y);
            }
        }
    }
    let mut demo = YourMapDemo::default();
    demo.open(Ok(("room.xyz".into(), file.into_bytes())));
    demo.y_up = true;
    demo.begin(Work::Cells(None));
    settled(&mut demo);
    assert_eq!(demo.error, None);
    let map = demo.map.as_ref().unwrap();
    assert_eq!(map.corner, Some([400_000.0, 0.0]));
    assert!(map.way().is_some_and(|w| w.length() > 2.0));
    demo.start = Some(Point3D::new(1.0, 1.0, 0.0));
    demo.goal = Some(Point3D::new(8.0, 1.0, 0.0));
    demo.plan();
    settled(&mut demo);
    assert!(
        matches!(demo.why[..], [NoWay::GroundEnds { .. }]),
        "{:?}",
        demo.why
    );

    // Rough ground: said, with what helps, and that can be taken.
    let mut file = String::from("x y z\n");
    for i in 0..160 {
        for j in 0..40 {
            let (x, y) = (0.05 * f64::from(i) + 0.02, 0.05 * f64::from(j) + 0.02);
            let twice = (3.0..5.0).contains(&x) && ((x + y) / 0.1) as i64 % 2 == 0;
            file += &format!("{x} {y} {}\n", if twice { 0.09 } else { 0.0 });
        }
    }
    demo.open(Ok(("rough.xyz".into(), file.into_bytes())));
    settled(&mut demo);
    demo.start = Some(Point3D::new(1.0, 1.0, 0.0));
    demo.goal = Some(Point3D::new(7.0, 1.0, 0.0));
    demo.plan();
    settled(&mut demo);
    assert!(!demo.why.is_empty());
    let Some(fault @ MapFault::Rough { .. }) = demo.faults.first().copied() else {
        panic!("{:?}", demo.faults);
    };
    demo.limits = *fault.config();
    demo.changed(false);
    settled(&mut demo);
    assert!(demo.why.is_empty() && demo.faults.is_empty());
    assert!(demo.map.as_ref().unwrap().way().is_some());

    demo.open(Ok(("photo.ply".into(), vec![0x89, 0, 1, 2])));
    let error = demo.error.unwrap();
    assert!(error.starts_with("photo.ply: "), "{error}");
}

/// All of a drive, and what is asked in it.
fn gone_through(demo: &mut YourMapDemo) {
    let ctx = egui::Context::default();
    demo.playing = false;
    for _ in 0..100_000 {
        demo.go_on(&ctx);
        if demo.work.is_none() {
            demo.go_through(&ctx);
        }
        if demo.work.is_none() && demo.drive.as_ref().unwrap().complete() {
            return;
        }
    }
    panic!("it does not end");
}

/// A drive as a file: a short one, or that of the example.
fn recording(shut: bool) -> Vec<u8> {
    use rust_robotics::navigation::terrain::{record::TerrainRecorder, *};
    let points = Sample::Storeys.points();
    let navigator = TerrainNavigator::new(TerrainConfig::default(), points).unwrap();
    let mut file = Vec::new();
    let mut navigator = TerrainRecorder::new(navigator, &mut file).unwrap();
    let (from, goal, things) = match shut {
        true => (recorded::FROM, recorded::TO, recorded::boards()),
        false => ([8.5, 6.0, 0.0], [11.0, 6.0, 0.0], vec![]),
    };
    let goal = TerrainGoal::position(goal[0], goal[1], goal[2]);
    navigator.set_goal(goal).unwrap();
    let from = Point3D::new(from[0], from[1], from[2]);
    building::drive(&mut navigator, from, |_| things.clone(), 300.0).unwrap();
    drop(navigator);
    file
}

#[test]
fn shows_a_recorded_drive_and_plans_on_from_it() {
    let mut demo = YourMapDemo::default();
    let file = recording(false);
    assert!(is_for_it("anything", &file));
    demo.open(Ok(("drive.rrnav".into(), file.clone())));
    gone_through(&mut demo);
    let drive = demo.drive.as_mut().unwrap();
    assert_eq!((drive.differ, &drive.error), (0, &None));
    assert!(drive.answers.is_empty());
    let last = drive.last();
    assert_eq!(drive.frames[last].status, NavigationStatus::Reached);
    // In the middle, and as time goes.
    drive.cursor = last / 2;
    let p = drive.frame().unwrap().state.position;
    assert!(p.x > 8.6 && p.x < 10.9, "{p}");
    let time = drive.time(last / 2);
    assert_eq!(drive.frame_at(time), last / 2);
    (drive.clock, drive.speed) = (time, 1.0);
    assert!(drive.play(0.1) && drive.cursor > last / 2);
    assert!(!drive.play(1000.0) && drive.cursor == last);
    drive.cursor = last / 2;
    demo.leave_drive();
    settled(&mut demo);
    assert_eq!(demo.start, Some(p));
    assert_eq!(demo.goal, Some(Point3D::new(11.0, 6.0, 0.0)));
    assert!(demo.map.as_ref().unwrap().way().is_some());

    // Broken files say so, and leave nothing behind.
    demo.open(Ok(("cut.rrnav".into(), file[..5000].to_vec())));
    settled(&mut demo);
    assert!(demo.drive.is_none() && demo.error.unwrap().starts_with("cut.rrnav: "));
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn says_why_the_recorded_robot_gave_up() {
    let mut demo = YourMapDemo::default();
    demo.open(Ok(("drive.rrnav".into(), recording(true))));
    gone_through(&mut demo);
    let drive = demo.drive.as_mut().unwrap();
    assert_eq!(drive.differ, 0);
    drive.cursor = drive.last();
    assert_eq!(drive.frame().unwrap().status, NavigationStatus::Failed);
    let why = drive.answer().unwrap().to_string();
    println!("{why}");
    assert!(why.contains("not on the map"), "{why}");
    assert!(!drive.seen[drive.frame().unwrap().seen].is_empty());
    // Not before that.
    drive.cursor = 10;
    assert!(drive.answer().is_none());
}

/// `MAP=file.pcd OUT=picture.ppm cargo test ... -- --ignored writes_a_picture`
#[test]
#[ignore = "only to look at"]
fn writes_a_picture() {
    let mut demo = YourMapDemo::default();
    if let Some(path) = std::env::var_os("MAP") {
        demo.open(files::read(std::path::Path::new(&path)));
    }
    if let Ok(query) = std::env::var("QUERY") {
        demo.apply_share_query(&query);
    }
    settled(&mut demo);
    let map = demo.map.as_ref().unwrap();
    println!(
        "{} {:?} {:?}",
        map.area(),
        map.config(),
        map.way().map(|w| w.says())
    );
    println!("{:?} took {:.2}", demo.why, map.took());
    demo.along = map.way().map_or(0.0, |w| 0.6 * w.length());
    let clock = std::time::Instant::now();
    let image = demo.picture([1200, 860]);
    println!("drawn in {:?}", clock.elapsed());
    let mut out = format!("P6 {} {} 255\n", image.size[0], image.size[1]).into_bytes();
    out.extend(image.pixels.iter().flat_map(|p| [p.r(), p.g(), p.b()]));
    std::fs::write(std::env::var_os("OUT").unwrap(), out).unwrap();
}
