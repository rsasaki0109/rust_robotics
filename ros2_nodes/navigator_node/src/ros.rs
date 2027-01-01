//! What the nodes have in common: settings from the environment, times, messages.

// Each node uses a part of it.
#![allow(dead_code)]

use std::{env, time::SystemTime};

use crate::localizer::yaw_of;
use rust_robotics::core::Pose2D;
use rust_robotics::navigation::MapFile;
use safe_drive::{
    error::DynError,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::{geometry_msgs, nav_msgs, std_msgs},
        I8Seq,
    },
    qos::{
        policy::{DurabilityPolicy, ReliabilityPolicy},
        Profile,
    },
    topic::publisher::Publisher,
};

/// `map -> odom` is good for this long, as from AMCL \[s\].
pub const TF_AHEAD: f64 = 0.1;

pub fn text(name: &str, default: &str) -> String {
    env::var(name).unwrap_or_else(|_| default.to_string())
}

pub fn number(name: &str, default: f64) -> Result<f64, DynError> {
    match env::var(name) {
        Ok(raw) => raw
            .trim()
            .parse()
            .map_err(|_| format!("{name} is not a number: '{raw}'").into()),
        Err(_) => Ok(default),
    }
}

/// Numbers with commas between them, `None` if it is not set.
pub fn numbers<const N: usize>(name: &str) -> Result<Option<[f64; N]>, DynError> {
    let raw = text(name, "");
    if raw.trim().is_empty() {
        return Ok(None);
    }
    let all: Result<Vec<f64>, _> = raw.split(',').map(|v| v.trim().parse()).collect();
    match all.ok().and_then(|v| v.try_into().ok()) {
        Some(v) => Ok(Some(v)),
        None => Err(format!("{name} is not {N} numbers with commas between: '{raw}'").into()),
    }
}

pub fn seconds(t: &UnsafeTime) -> f64 {
    f64::from(t.sec) + 1e-9 * f64::from(t.nanosec)
}

pub fn stamp(t: f64) -> UnsafeTime {
    UnsafeTime {
        sec: t.floor() as i32,
        nanosec: ((t - t.floor()) * 1e9) as u32,
    }
}

pub fn planar(pose: &geometry_msgs::msg::Pose) -> Option<Pose2D> {
    let (p, q) = (&pose.position, &pose.orientation);
    let yaw = yaw_of(q.x, q.y, q.z, q.w)?;
    (p.x.is_finite() && p.y.is_finite()).then(|| Pose2D::new(p.x, p.y, yaw))
}

pub fn path_message(frame: &str, path: &[Pose2D]) -> Result<nav_msgs::msg::Path, DynError> {
    let mut msg = nav_msgs::msg::Path::new().ok_or("cannot allocate a Path")?;
    msg.header.frame_id.assign(frame);
    msg.poses =
        geometry_msgs::msg::PoseStampedSeq::<0>::new(path.len()).ok_or("cannot allocate poses")?;
    for (to, p) in msg.poses.as_slice_mut().iter_mut().zip(path) {
        to.header.frame_id.assign(frame);
        (to.pose.position.x, to.pose.position.y) = (p.x, p.y);
        (to.pose.orientation.z, to.pose.orientation.w) = (0.5 * p.yaw).sin_cos();
    }
    Ok(msg)
}

/// Standard deviations that `/amcl_pose` claims \[m\], \[rad\]: about what it is off by on
/// records of real robots.
const SPREAD: (f64, f64) = (0.05, 0.02);

/// Where the robot is, as AMCL says it.
pub fn amcl_pose(
    pose: Pose2D,
    frame: &str,
    time: f64,
) -> Result<geometry_msgs::msg::PoseWithCovarianceStamped, DynError> {
    let mut msg =
        geometry_msgs::msg::PoseWithCovarianceStamped::new().ok_or("cannot allocate a pose")?;
    msg.header.stamp = stamp(time);
    msg.header.frame_id.assign(frame);
    let to = &mut msg.pose.pose;
    (to.position.x, to.position.y) = (pose.x, pose.y);
    (to.orientation.z, to.orientation.w) = (0.5 * pose.yaw).sin_cos();
    let c = &mut msg.pose.covariance;
    let (place, turn) = (SPREAD.0 * SPREAD.0, SPREAD.1 * SPREAD.1);
    (c[0], c[7], c[35]) = (place, place, turn);
    Ok(msg)
}

/// For what is sent once and is to be had later, too.
pub fn latched() -> Profile {
    Profile {
        durability: DurabilityPolicy::TransientLocal,
        reliability: ReliabilityPolicy::Reliable,
        depth: 1,
        ..Default::default()
    }
}

pub fn sensor() -> Profile {
    Profile {
        reliability: ReliabilityPolicy::BestEffort,
        ..Default::default()
    }
}

pub fn send_text(publisher: &Publisher<std_msgs::msg::String>, text: &str) -> Result<(), DynError> {
    let mut msg = std_msgs::msg::String::new().ok_or("cannot allocate a String")?;
    msg.data.assign(text);
    publisher.send(&msg)
}

pub fn time_of_day() -> Result<f64, DynError> {
    let since = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH)?;
    Ok(since.as_secs_f64())
}

pub fn map_message(
    map: &MapFile,
    frame: &str,
    time: f64,
) -> Result<nav_msgs::msg::OccupancyGrid, DynError> {
    let mut msg = nav_msgs::msg::OccupancyGrid::new().ok_or("cannot allocate a map")?;
    msg.header.stamp = stamp(time);
    msg.header.frame_id.assign(frame);
    msg.info.map_load_time = stamp(time);
    msg.info.resolution = map.resolution as f32;
    (msg.info.width, msg.info.height) = (map.width as u32, map.height as u32);
    (msg.info.origin.position.x, msg.info.origin.position.y) = (map.origin.x, map.origin.y);
    msg.info.origin.orientation.w = 1.0;
    msg.data = I8Seq::<0>::new(map.cells.len()).ok_or("cannot allocate the cells")?;
    msg.data.as_slice_mut().copy_from_slice(&map.cells);
    Ok(msg)
}
