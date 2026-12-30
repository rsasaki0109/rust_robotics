//! `tf2_msgs/TFMessage`, which safe_drive does not have.

// Each node uses a part of it.
#![allow(dead_code)]

use crate::localizer::yaw_of;
use crate::mount::Frames;
use crate::ros::seconds;
use rust_robotics::core::Pose2D;
use safe_drive::{
    error::DynError,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::geometry_msgs::{self, msg::TransformStampedSeq},
        TypeSupport,
    },
    rcl,
};

extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__tf2_msgs__msg__TFMessage(
    ) -> *const rcl::rosidl_message_type_support_t;
}

/// As `tf2_msgs__msg__TFMessage` in C. Its only field frees itself.
#[repr(C)]
#[derive(Debug)]
pub struct TFMessage {
    transforms: TransformStampedSeq<0>,
}

impl TypeSupport for TFMessage {
    fn type_support() -> *const rcl::rosidl_message_type_support_t {
        unsafe { rosidl_typesupport_c__get_message_type_support_handle__tf2_msgs__msg__TFMessage() }
    }
}

impl TFMessage {
    /// Take these into account.
    pub fn read_into(&self, frames: &mut Frames) {
        for t in self.transforms.iter() {
            let (q, p) = (&t.transform.rotation, &t.transform.translation);
            frames.add(
                &t.header.frame_id.get_string(),
                &t.child_frame_id.get_string(),
                [q.x, q.y, q.z, q.w],
                [p.x, p.y, p.z],
            );
        }
    }

    /// What is moving in this frame: its name, when, and where.
    pub fn poses_in(&self, frame: &str) -> Vec<(String, f64, Pose2D)> {
        let plain = |s: &str| s.trim_start_matches('/').to_string();
        let mine = |t: &&geometry_msgs::msg::TransformStamped| {
            plain(&t.header.frame_id.get_string()) == plain(frame)
        };
        let all = self.transforms.iter().filter(mine);
        all.filter_map(|t| {
            let (q, p) = (&t.transform.rotation, &t.transform.translation);
            let yaw = yaw_of(q.x, q.y, q.z, q.w)?;
            (p.x.is_finite() && p.y.is_finite()).then(|| {
                let child = plain(&t.child_frame_id.get_string());
                (child, seconds(&t.header.stamp), Pose2D::new(p.x, p.y, yaw))
            })
        })
        .collect()
    }

    pub fn of(frame: &str, child: &str, pose: Pose2D, stamp: UnsafeTime) -> Result<Self, DynError> {
        let mut transforms = TransformStampedSeq::new(1).ok_or("cannot allocate a transform")?;
        let t = &mut transforms.as_slice_mut()[0];
        t.header.stamp = stamp;
        t.header.frame_id.assign(frame);
        t.child_frame_id.assign(child);
        (t.transform.translation.x, t.transform.translation.y) = (pose.x, pose.y);
        (t.transform.rotation.z, t.transform.rotation.w) = (0.5 * pose.yaw).sin_cos();
        Ok(Self { transforms })
    }
}
