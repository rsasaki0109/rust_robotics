//! What the robot remembers from one drive to the next, in a file.

use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use crate::localizer::{compose, yaw_of};
use crate::time_of_day;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{
    memory::{MemoryConfig, Place, Sighting, SpatialMemory, View},
    Doubt, Navigator, Scan,
};
use safe_drive::{
    error::DynError,
    msg::{builtin_interfaces::UnsafeTime, common_interfaces::visualization_msgs},
};

/// It is written this often if there is something new \[s\].
const SAVE: f64 = 10.0;
/// `TEXT_VIEW_FACING` of `visualization_msgs/Marker`.
const TEXT: i32 = 9;

pub struct Recall {
    memory: SpatialMemory,
    file: PathBuf,
    /// Angle of view \[rad\] and range \[m\] of the camera, if known.
    camera: Option<(f64, f64)>,
    /// What is in the file, and when that was looked at.
    saved: (String, Instant),
}

impl Recall {
    pub fn open(file: &str, camera: Option<(f64, f64)>) -> Result<Self, DynError> {
        let file = PathBuf::from(file);
        let config = MemoryConfig::default();
        let memory = match file.exists() {
            true => SpatialMemory::load(config, &file)?,
            false => SpatialMemory::new(config)?,
        };
        let mut recall = Self {
            saved: (String::new(), Instant::now()),
            memory,
            file,
            camera,
        };
        // Told now instead of after the first drive.
        recall.save(true)?;
        Ok(recall)
    }

    pub fn len(&self) -> usize {
        self.memory.things().len()
    }

    /// Ways that were shut. The clock is that on the wall, as that of a simulation
    /// begins anew with each.
    pub fn observe(&mut self, navigator: &Navigator) -> Result<(), DynError> {
        self.memory.observe(navigator, time_of_day()?);
        self.save(false)
    }

    pub fn doubts(&self) -> Result<Vec<Doubt>, DynError> {
        Ok(self.memory.doubts(time_of_day()?))
    }

    /// All that was recognized in a picture; `robot` is where it was then, and `scan`
    /// on the map at about that time. Says how many could not be used.
    pub fn see(
        &mut self,
        msg: &visualization_msgs::msg::MarkerArray,
        (map_frame, base_frame): (&str, &str),
        robot: Pose2D,
        scan: Option<&Scan>,
    ) -> Result<usize, DynError> {
        let mut seen = Vec::new();
        for m in msg.markers.iter() {
            let (p, q) = (&m.pose.position, &m.pose.orientation);
            let here = Pose2D::new(p.x, p.y, yaw_of(q.x, q.y, q.z, q.w).unwrap_or(0.0));
            let at = match m.header.frame_id.get_string() {
                f if f == map_frame => here,
                f if f == base_frame => compose(robot, here),
                _ => continue,
            };
            let name = match m.text.get_string() {
                text if text.trim().is_empty() => m.ns.get_string(),
                text => text,
            };
            if !name.trim().is_empty() && at.x.is_finite() && at.y.is_finite() {
                seen.push(Sighting::new(name.trim(), Point2D::new(at.x, at.y)));
            }
        }
        let now = time_of_day()?;
        match self.camera {
            Some((angle, range)) => {
                let view = View::new(robot, angle, range);
                let view = match scan {
                    Some(scan) => view.behind(scan),
                    None => view,
                };
                self.memory.look(&view, &seen, now);
            }
            None => seen.iter().for_each(|s| self.memory.see(s, now)),
        }
        self.save(false)?;
        Ok(msg.markers.len() - seen.len())
    }

    /// Where it may be, in the order in which to look.
    pub fn find(&self, name: &str, from: Point2D) -> Result<Vec<Place>, DynError> {
        let places = self.memory.find(name.trim(), time_of_day()?);
        let crow = |a: Point2D, b: Point2D| (a.x - b.x).hypot(a.y - b.y);
        Ok(self.memory.search(&places, from, crow))
    }

    /// Never leaves half a file.
    pub fn save(&mut self, now: bool) -> Result<(), DynError> {
        if !now && self.saved.1.elapsed().as_secs_f64() < SAVE {
            return Ok(());
        }
        self.saved.1 = Instant::now();
        let text = self.memory.to_text();
        if text != self.saved.0 {
            let mut half = self.file.clone().into_os_string();
            half.push(".part");
            let failed = |e| format!("NAVIGATOR_MEMORY {}: {e}", self.file.display());
            fs::write(&half, &text).map_err(failed)?;
            fs::rename(&half, &self.file).map_err(failed)?;
            self.saved.0 = text;
        }
        Ok(())
    }
}

/// Each place as a text that RViz shows, "cup 72 %"; `scale.x` is the chance.
pub fn markers(
    places: &[Place],
    frame: &str,
    stamp: impl Fn() -> UnsafeTime,
) -> Result<visualization_msgs::msg::MarkerArray, DynError> {
    let mut msg =
        visualization_msgs::msg::MarkerArray::new().ok_or("cannot allocate a MarkerArray")?;
    msg.markers = visualization_msgs::msg::MarkerSeq::new(places.len())
        .ok_or("cannot allocate the markers")?;
    for (k, (m, place)) in msg.markers.iter_mut().zip(places).enumerate() {
        m.header.stamp = stamp();
        m.header.frame_id.assign(frame);
        m.ns.assign(&place.name);
        m.id = k as i32;
        m.type_ = TEXT;
        (m.pose.position.x, m.pose.position.y, m.pose.position.z) = (place.at.x, place.at.y, 0.5);
        m.pose.orientation.w = 1.0;
        (m.scale.x, m.scale.z) = (place.chance, 0.3);
        (m.color.r, m.color.g, m.color.a) = (1.0, 0.6, 1.0);
        m.text
            .assign(&format!("{} {:.0} %", place.name, 100.0 * place.chance));
    }
    Ok(msg)
}
