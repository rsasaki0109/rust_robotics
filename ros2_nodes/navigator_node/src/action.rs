//! The actions of Nav2, so that what was written for Nav2 works with this node: those that send a
//! robot somewhere (`navigate_to_pose`, `navigate_through_poses`, `follow_waypoints`, `follow_path`),
//! those that move it a little (`spin`, `backup`, `drive_on_heading`), the one that lets somebody
//! steer (`assisted_teleop`), and those that only ask (`compute_path_to_pose`, `compute_path_through_poses`, `smooth_path`). The messages are found when
//! the node starts, as `nav2_msgs` need not be there.

use rust_robotics::control::recovery::Movement;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::orders::NoWayKind;
use rust_robotics::navigation::Goal;
use safe_drive::{
    action::{handle::GoalHandle, server::Server, GoalStatus, SendGoalServiceRequest},
    error::DynError,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::{
            geometry_msgs::msg::{Point, PoseStamped, PoseStampedSeq},
            nav_msgs::msg::Path,
        },
        ActionGoal, ActionMsg, ActionResult, GetUUID, GoalResponse, ResultResponse, RosString,
        TypeSupport,
    },
    node::Node,
    rcl,
    selector::Selector,
};
use std::{
    cell::RefCell,
    collections::BTreeMap,
    ffi::{c_void, CStr},
    ptr,
    rc::Rc,
    sync::{Arc, OnceLock},
};

use crate::ros::{path_message, planar, seconds, stamp};

/// What went wrong. Each action of Nav2 has numbers of its own for that.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// It is in another frame, or it is not known where the robot is.
    Frame,
    StartOffMap,
    OffMap,
    StartBlocked,
    GoalBlocked,
    NoWay,
    /// Nothing that could be done.
    Invalid,
    /// Something is in the way.
    Blocked,
    /// The robot gets no farther on its path.
    Stuck,
    TimedOut,
}

impl From<NoWayKind> for Fault {
    fn from(kind: NoWayKind) -> Self {
        match kind {
            NoWayKind::NoPose => Self::Frame,
            NoWayKind::NoGoals => Self::Invalid,
            NoWayKind::StartOffMap => Self::StartOffMap,
            NoWayKind::GoalOffMap => Self::OffMap,
            NoWayKind::StartBlocked => Self::StartBlocked,
            NoWayKind::GoalBlocked => Self::GoalBlocked,
            _ => Self::NoWay,
        }
    }
}

/// What to do about places that the robot cannot get to, by the map and the zones, and that is
/// known before it sets off.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Unreachable {
    /// Waypoints are left out, unless the robot is to stop at the first that fails. Through poses it
    /// does not set off.
    #[default]
    LikeNav2,
    /// It does not set off.
    Refuse,
    /// It goes to the others.
    Skip,
    /// Nobody asks before. It sets off and finds out.
    Try,
}

impl Unreachable {
    pub fn named(name: &str) -> Option<Self> {
        Some(match name {
            "" => Self::LikeNav2,
            "refuse" => Self::Refuse,
            "skip" => Self::Skip,
            "try" => Self::Try,
            _ => return None,
        })
    }
}

/// Feedback is sent this often \[s\].
const FEEDBACK: f64 = 0.25;

/// What `get` of `nav2_msgs` gives, which is how ROS 2 handles the messages of an action, if it is
/// installed.
fn type_support(get: &CStr) -> Option<usize> {
    let file = c"libnav2_msgs__rosidl_typesupport_c.so";
    // SAFETY: the library is that of ROS 2, and stays open. By its header the function takes
    // nothing and gives a pointer to something that is there as long as the library.
    unsafe {
        let library = libc::dlopen(file.as_ptr(), libc::RTLD_NOW);
        if library.is_null() {
            return None;
        }
        let function = libc::dlsym(library, get.as_ptr());
        if function.is_null() {
            return None;
        }
        type Get = unsafe extern "C" fn() -> *const rcl::rosidl_action_type_support_t;
        let handle = std::mem::transmute::<*mut c_void, Get>(function)();
        (!handle.is_null()).then_some(handle as usize)
    }
}

/// Where somebody wants the robot to be.
#[derive(Debug, Clone)]
pub struct Place {
    pub frame: String,
    pub goal: Goal,
}

impl Place {
    pub fn of(msg: &PoseStamped) -> Self {
        Self {
            frame: msg.header.frame_id.get_string(),
            goal: Goal {
                position: Point2D::new(msg.pose.position.x, msg.pose.position.y),
                // Without a valid orientation any heading will do.
                yaw: planar(&msg.pose).map(|p| p.yaw),
            },
        }
    }

    /// Writes it to `msg`, which is new.
    fn write(&self, msg: &mut PoseStamped) {
        msg.header.frame_id.assign(&self.frame);
        let (to, p) = (&mut msg.pose, self.goal.position);
        (to.position.x, to.position.y) = (p.x, p.y);
        let half = 0.5 * self.goal.yaw.unwrap_or(0.0);
        (to.orientation.z, to.orientation.w) = half.sin_cos();
    }
}

/// How a goal ended. safe_drive says of all that they succeeded, so this carries the truth.
#[derive(Clone)]
pub struct Ending {
    status: GoalStatus,
    code: u16,
    why: String,
    /// Waypoints that were not reached, and the number for why.
    missed: Vec<(u32, Place, u16)>,
    /// The answer to a question, and its frame.
    path: (String, Vec<Pose2D>),
    /// How long it took \[s\].
    took: f64,
}

impl Ending {
    fn why(&self) -> RosString<0> {
        // It cannot hold a zero byte.
        RosString::new(&self.why.replace('\0', " ")).unwrap_or(RosString::null())
    }

    fn path(&self) -> Path {
        path_message(&self.path.0, &self.path.1).expect("cannot allocate a path")
    }

    fn took(&self) -> UnsafeTime {
        stamp(self.took.max(0.0))
    }
}

impl TypeSupport for Ending {
    fn type_support() -> *const rcl::rosidl_message_type_support_t {
        ptr::null()
    }
}

/// As `nav2_msgs/msg/detail/missed_waypoint__struct.h`.
#[repr(C)]
#[allow(dead_code)]
pub struct MissedWaypoint {
    index: u32,
    goal: PoseStamped,
    error_code: u16,
}

/// A sequence as ROS 2 has it, which it only reads.
#[repr(C)]
pub struct MissedWaypoints {
    data: *mut MissedWaypoint,
    size: usize,
    capacity: usize,
}

impl MissedWaypoints {
    fn of(missed: &[(u32, Place, u16)]) -> Self {
        let all = missed.iter().filter_map(|(index, place, error_code)| {
            let mut goal = PoseStamped::new()?;
            place.write(&mut goal);
            Some(MissedWaypoint {
                index: *index,
                goal,
                error_code: *error_code,
            })
        });
        let all: Box<[MissedWaypoint]> = all.collect();
        let size = all.len();
        let data = match size {
            0 => ptr::null_mut(),
            _ => Box::into_raw(all).cast(),
        };
        Self {
            data,
            size,
            capacity: size,
        }
    }
}

impl Drop for MissedWaypoints {
    fn drop(&mut self) {
        if !self.data.is_null() {
            let all = ptr::slice_from_raw_parts_mut(self.data, self.size);
            // SAFETY: these are from `into_raw` of a box of just as many.
            drop(unsafe { Box::from_raw(all) });
        }
    }
}

// The messages as in nav2_msgs/action/detail/*__struct.h of Jazzy. Their fields free themselves.
// An action server only needs the type of the action as a whole.
macro_rules! message {
    ($name:ident { $($field:ident: $type:ty),* $(,)? }) => {
        #[repr(C)]
        #[allow(dead_code)]
        pub struct $name { $(pub $field: $type),* }

        impl TypeSupport for $name {
            fn type_support() -> *const rcl::rosidl_message_type_support_t {
                ptr::null()
            }
        }
    };
}

/// An action of Nav2 by its name there, in a module of its own.
macro_rules! action {
    ($module:ident, $name:ident,
     goal $goal:tt,
     result $result:tt of |$ending:ident| $make:tt,
     feedback $feedback:tt) => {
        pub mod $module {
            use super::*;

            message!(GoalContent $goal);
            message!(ResultMessage $result);
            message!(FeedbackContent $feedback);
            message!(SendGoalRequest {
                goal_id: [u8; 16],
                goal: GoalContent,
            });
            message!(SendGoalResponse {
                accepted: bool,
                stamp: UnsafeTime,
            });
            message!(GetResultRequest { goal_id: [u8; 16] });
            message!(GetResultResponse {
                status: i8,
                result: ResultMessage,
            });
            message!(FeedbackMessage {
                goal_id: [u8; 16],
                feedback: FeedbackContent,
            });

            impl GetUUID for SendGoalRequest {
                fn get_uuid(&self) -> &[u8; 16] {
                    &self.goal_id
                }
            }

            impl GetUUID for GetResultRequest {
                fn get_uuid(&self) -> &[u8; 16] {
                    &self.goal_id
                }
            }

            impl GetUUID for FeedbackMessage {
                fn get_uuid(&self) -> &[u8; 16] {
                    &self.goal_id
                }
            }

            impl GoalResponse for SendGoalResponse {
                fn is_accepted(&self) -> bool {
                    self.accepted
                }

                fn get_time_stamp(&self) -> UnsafeTime {
                    UnsafeTime {
                        sec: self.stamp.sec,
                        nanosec: self.stamp.nanosec,
                    }
                }

                fn new(accepted: bool, stamp: UnsafeTime) -> Self {
                    Self { accepted, stamp }
                }
            }

            impl ResultResponse for GetResultResponse {
                fn get_status(&self) -> u8 {
                    self.status as u8
                }
            }

            pub struct SendGoal;

            impl ActionGoal for SendGoal {
                type Request = SendGoalRequest;
                type Response = SendGoalResponse;

                fn type_support() -> *const rcl::rosidl_service_type_support_t {
                    ptr::null()
                }
            }

            pub struct GetResult;

            impl ActionResult for GetResult {
                type Request = GetResultRequest;
                type Response = GetResultResponse;

                fn type_support() -> *const rcl::rosidl_service_type_support_t {
                    ptr::null()
                }
            }

            pub struct $name;

            impl ActionMsg for $name {
                type Goal = SendGoal;
                type Result = GetResult;
                type Feedback = FeedbackMessage;
                type GoalContent = GoalContent;
                type ResultContent = Ending;
                type FeedbackContent = FeedbackContent;

                fn type_support() -> *const rcl::rosidl_action_type_support_t {
                    static FOUND: OnceLock<Option<usize>> = OnceLock::new();
                    let get = concat!(
                        "rosidl_typesupport_c__get_action_type_support_handle__nav2_msgs__action__",
                        stringify!($name),
                        "\0"
                    );
                    let found = FOUND.get_or_init(|| {
                        let get = CStr::from_bytes_with_nul(get.as_bytes()).ok()?;
                        super::type_support(get)
                    });
                    found.map_or(ptr::null(), |handle| handle as *const _)
                }

                fn new_goal_request(goal: GoalContent, goal_id: [u8; 16]) -> SendGoalRequest {
                    SendGoalRequest { goal_id, goal }
                }

                fn new_result_response(_: u8, $ending: Ending) -> GetResultResponse {
                    GetResultResponse {
                        status: $ending.status as i8,
                        result: ResultMessage $make,
                    }
                }

                fn new_feedback_message(
                    feedback: FeedbackContent,
                    goal_id: [u8; 16],
                ) -> FeedbackMessage {
                    FeedbackMessage { goal_id, feedback }
                }
            }
        }
    };
}

// `Duration` looks like `Time`.
action!(to_pose, NavigateToPose,
goal { pose: PoseStamped, behavior_tree: RosString<0> },
result { error_code: u16, error_msg: RosString<0> }
    of |ending| { error_code: ending.code, error_msg: ending.why() },
feedback {
    current_pose: PoseStamped,
    navigation_time: UnsafeTime,
    estimated_time_remaining: UnsafeTime,
    number_of_recoveries: i16,
    distance_remaining: f32,
});
action!(through_poses, NavigateThroughPoses,
goal { poses: PoseStampedSeq<0>, behavior_tree: RosString<0> },
result { error_code: u16, error_msg: RosString<0> }
    of |ending| { error_code: ending.code, error_msg: ending.why() },
feedback {
    current_pose: PoseStamped,
    navigation_time: UnsafeTime,
    estimated_time_remaining: UnsafeTime,
    number_of_recoveries: i16,
    distance_remaining: f32,
    number_of_poses_remaining: i16,
});
action!(waypoints, FollowWaypoints,
    goal { number_of_loops: u32, goal_index: u32, poses: PoseStampedSeq<0> },
    result { missed_waypoints: MissedWaypoints, error_code: u16, error_msg: RosString<0> }
        of |ending| {
            missed_waypoints: MissedWaypoints::of(&ending.missed),
            error_code: ending.code,
            error_msg: ending.why(),
        },
    feedback { current_waypoint: u32 });
action!(along_path, FollowPath,
goal {
    path: Path,
    controller_id: RosString<0>,
    goal_checker_id: RosString<0>,
    progress_checker_id: RosString<0>,
},
result { result: u8, error_code: u16, error_msg: RosString<0> }
    of |ending| { result: 0, error_code: ending.code, error_msg: ending.why() },
feedback { distance_to_goal: f32, speed: f32 });
action!(spin, Spin,
goal { target_yaw: f32, time_allowance: UnsafeTime },
result { total_elapsed_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        total_elapsed_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { done: f32 });
action!(back_up, BackUp,
goal { target: Point, speed: f32, time_allowance: UnsafeTime },
result { total_elapsed_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        total_elapsed_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { done: f32 });
action!(straight_on, DriveOnHeading,
goal { target: Point, speed: f32, time_allowance: UnsafeTime },
result { total_elapsed_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        total_elapsed_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { done: f32 });
action!(by_hand, AssistedTeleop,
goal { time_allowance: UnsafeTime },
result { total_elapsed_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        total_elapsed_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { current_teleop_duration: UnsafeTime });
action!(way_to, ComputePathToPose,
goal { goal: PoseStamped, start: PoseStamped, planner_id: RosString<0>, use_start: bool },
result { path: Path, planning_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        path: ending.path(),
        planning_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { nothing: u8 });
action!(way_through, ComputePathThroughPoses,
goal { goals: PoseStampedSeq<0>, start: PoseStamped, planner_id: RosString<0>, use_start: bool },
result { path: Path, planning_time: UnsafeTime, error_code: u16, error_msg: RosString<0> }
    of |ending| {
        path: ending.path(),
        planning_time: ending.took(),
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { nothing: u8 });
action!(smooth, SmoothPath,
goal {
    path: Path,
    smoother_id: RosString<0>,
    max_smoothing_duration: UnsafeTime,
    check_for_collisions: bool,
},
result {
    path: Path,
    smoothing_duration: UnsafeTime,
    was_completed: bool,
    error_code: u16,
    error_msg: RosString<0>,
}
    of |ending| {
        path: ending.path(),
        smoothing_duration: ending.took(),
        was_completed: ending.code == 0,
        error_code: ending.code,
        error_msg: ending.why(),
    },
feedback { nothing: u8 });

/// A path in a frame.
pub type Way = (String, Vec<Pose2D>);

/// What somebody asked for.
#[derive(Debug, Clone)]
pub enum Errand {
    Places(Vec<Place>),
    /// Which one to begin with, and how often to go round again.
    Waypoints(Vec<Place>, u32, u32),
    Path(Way),
    /// Its speed \[m/s\] and the time that it may take \[s\], or what is wrong with it.
    Movement(Result<(Movement, Option<f64>, Option<f64>), &'static str>),
    /// Somebody steers, for this long at most \[s\].
    ByHand(Option<f64>),
    /// From where, if not from where the robot is, and through what.
    FindWay(Option<Place>, Vec<Place>),
    Smooth(Way),
}

impl Errand {
    fn is_question(&self) -> bool {
        matches!(self, Self::FindWay(..) | Self::Smooth(_))
    }

    fn places(poses: &PoseStampedSeq<0>) -> Vec<Place> {
        poses.iter().map(Place::of).collect()
    }

    fn way(msg: &Path) -> Way {
        // Without a valid orientation it says nothing, as one that was left as it is.
        let poses = msg.poses.iter().map(|p| {
            let at = &p.pose.position;
            planar(&p.pose).unwrap_or(Pose2D::new(at.x, at.y, 0.0))
        });
        let frame = msg.header.frame_id.get_string();
        let first = msg.poses.iter().next().filter(|_| frame.is_empty());
        let frame = first.map_or(frame, |p| p.header.frame_id.get_string());
        (frame, poses.collect())
    }

    /// Nav2 takes none for as long as it likes.
    fn time(t: &UnsafeTime) -> Option<f64> {
        Some(seconds(t)).filter(|t| *t > 0.0)
    }

    fn straight(target: &Point, speed: f32, time: &UnsafeTime, back: bool) -> Self {
        let (way, speed) = (target.x, f64::from(speed));
        let length = if back { -way.abs() } else { way };
        Self::Movement(if target.y != 0.0 || target.z != 0.0 {
            Err("it can only go straight: y and z of the target have to be 0")
        } else if !back && way * speed < 0.0 {
            Err("target and speed have to have the same sign")
        } else if speed == 0.0 || !speed.is_finite() || !way.is_finite() {
            Err("it needs a speed and a target")
        } else {
            let time = Self::time(time);
            Ok((Movement::Drive(length), Some(speed.abs()), time))
        })
    }
}

/// How far the robot is.
pub struct Progress<'a> {
    pub pose: Pose2D,
    pub frame: &'a str,
    /// Left of the way \[m\], and how fast it may drive and does \[m/s\].
    pub left: f64,
    pub speed: f64,
    pub drives: f64,
    /// Of a movement \[m\] or \[rad\].
    pub done: f64,
    /// Goals that are left, with the one it is on its way to.
    pub goals: usize,
    pub recovering: bool,
    /// By the clock of the robot \[s\].
    pub time: f64,
}

/// Whoever asked, by the action that they did it with.
enum Asker {
    ToPose(GoalHandle<to_pose::NavigateToPose>),
    ThroughPoses(GoalHandle<through_poses::NavigateThroughPoses>),
    Waypoints(GoalHandle<waypoints::FollowWaypoints>),
    Path(GoalHandle<along_path::FollowPath>),
    Spin(GoalHandle<spin::Spin>),
    BackUp(GoalHandle<back_up::BackUp>),
    StraightOn(GoalHandle<straight_on::DriveOnHeading>),
    ByHand(GoalHandle<by_hand::AssistedTeleop>),
    WayTo(GoalHandle<way_to::ComputePathToPose>),
    WayThrough(GoalHandle<way_through::ComputePathThroughPoses>),
    Smooth(GoalHandle<smooth::SmoothPath>),
}

macro_rules! each {
    ($asker:expr, $handle:ident => $do:expr) => {
        match $asker {
            Asker::ToPose($handle) => $do,
            Asker::ThroughPoses($handle) => $do,
            Asker::Waypoints($handle) => $do,
            Asker::Path($handle) => $do,
            Asker::Spin($handle) => $do,
            Asker::BackUp($handle) => $do,
            Asker::StraightOn($handle) => $do,
            Asker::ByHand($handle) => $do,
            Asker::WayTo($handle) => $do,
            Asker::WayThrough($handle) => $do,
            Asker::Smooth($handle) => $do,
        }
    };
}

impl Asker {
    fn end(&self, ending: Ending) -> Result<(), DynError> {
        each!(self, handle => match ending.status {
            GoalStatus::Succeeded => handle.finish(ending),
            GoalStatus::Canceled => handle.canceled(ending),
            _ => {
                handle.abort()?;
                // This is what sends the result. It cannot succeed any more, so the error is due.
                let _ = handle.finish(ending);
                Ok(())
            }
        })
    }

    /// As it is numbered in the action.
    fn code(&self, fault: Fault) -> u16 {
        use Fault::*;
        let planning = match fault {
            Frame => 2,
            StartOffMap => 3,
            OffMap | Invalid => 4,
            StartBlocked => 5,
            GoalBlocked => 6,
            _ => 8,
        };
        match self {
            Self::ToPose(_) | Self::ThroughPoses(_) | Self::Waypoints(_) => 200 + planning,
            Self::WayTo(_) => 200 + planning,
            Self::WayThrough(_) if fault == Invalid => 309,
            Self::WayThrough(_) => 300 + planning,
            Self::Path(_) => match fault {
                Frame => 102,
                Invalid | OffMap => 103,
                Stuck => 105,
                _ => 100,
            },
            Self::Smooth(_) => match fault {
                Blocked => 503,
                _ => 505,
            },
            Self::Spin(_) => match fault {
                TimedOut => 701,
                Frame => 702,
                Blocked => 703,
                _ => 700,
            },
            Self::BackUp(_) => match fault {
                TimedOut => 711,
                Frame => 712,
                Invalid => 713,
                Blocked => 714,
                _ => 710,
            },
            Self::StraightOn(_) => match fault {
                TimedOut => 721,
                Frame => 722,
                Blocked => 723,
                Invalid => 724,
                _ => 720,
            },
            Self::ByHand(_) => match fault {
                TimedOut => 731,
                Frame => 732,
                _ => 730,
            },
        }
    }

    fn is_canceling(&self) -> Result<bool, DynError> {
        each!(self, handle => handle.is_canceling())
    }
}

/// Something that the robot was asked to do.
struct Job {
    asker: Asker,
    /// Nothing for a path, a movement and somebody who steers.
    places: Vec<Place>,
    other: Option<Errand>,
    /// Which of the waypoints is next, and how often to go round again.
    index: usize,
    rounds: u32,
    missed: Vec<(u32, Place, u16)>,
    /// Which places are still to be looked at before it sets off, the next one last, and where the
    /// way to the one before ended.
    unseen: Vec<usize>,
    from: Option<Pose2D>,
    judged: bool,
    /// Those that cannot be reached, and why.
    shut: BTreeMap<usize, (Fault, String)>,
    /// For those who read: why each was missed.
    why: Vec<String>,
    /// How many it still had to go to.
    left: usize,
    /// The robot is to set off at this time by its clock, \[s\], if it is not on its way.
    due: Option<f64>,
    /// When it began by the robot's clock, once that is known, how long that is ago, and when
    /// feedback was sent last.
    began: Option<f64>,
    took: f64,
    told: f64,
    recovering: bool,
    recoveries: i16,
}

impl Job {
    fn new(asker: Asker, errand: Errand) -> Self {
        let (places, index, rounds, other) = match errand {
            Errand::Places(places) => (places, 0, 0, None),
            Errand::Waypoints(places, index, rounds) => (places, index, rounds, None),
            other => (Vec::new(), 0, 0, Some(other)),
        };
        Self {
            asker,
            places,
            other,
            index: index as usize,
            rounds,
            missed: Vec::new(),
            unseen: Vec::new(),
            from: None,
            judged: true,
            shut: BTreeMap::new(),
            why: Vec::new(),
            left: 0,
            due: Some(f64::NEG_INFINITY),
            began: None,
            took: 0.0,
            told: f64::NEG_INFINITY,
            recovering: false,
            recoveries: 0,
        }
    }

    fn is_waypoints(&self) -> bool {
        matches!(self.asker, Asker::Waypoints(_))
    }

    /// All places are to be looked at, as from where the robot is, in the order that it goes.
    fn look_again(&mut self) {
        let (first, all) = match self.is_waypoints() {
            true => (self.index, self.places.len()),
            false => (0, self.places.len()),
        };
        let again = 0..if self.rounds > 0 { first.min(all) } else { 0 };
        self.unseen = (first..all).chain(again).rev().collect();
        self.from = None;
        self.judged = false;
        self.shut.clear();
    }

    /// A waypoint is given up.
    fn miss(&mut self, fault: Fault, why: &str) {
        let Some(place) = self.places.get(self.index).cloned() else {
            return;
        };
        let code = self.asker.code(fault);
        self.missed.push((self.index as u32, place, code));
        let first = why.lines().next().unwrap_or("");
        let said = format!("waypoint {} was not reached: {first}", self.index + 1);
        // Going round for ever it may fail for ever.
        if self.why.len() < 20 {
            self.why.push(said);
        }
    }
}

/// What was asked for by the actions, one at a time.
#[derive(Default)]
pub struct Actions {
    /// Taken, but not begun, as the answer has to go out first.
    waiting: Vec<Job>,
    /// To be answered, whatever the robot does.
    questions: Vec<(Asker, Errand)>,
    active: Option<Job>,
    /// At waypoints: how long to stand there \[s\], and whether to leave out the others if one
    /// cannot be reached.
    pause: f64,
    stop_on_failure: bool,
    unreachable: Unreachable,
}

impl Actions {
    pub fn new(pause: f64, stop_on_failure: bool, unreachable: Unreachable) -> Self {
        Self {
            pause,
            stop_on_failure,
            unreachable,
            ..Self::default()
        }
    }

    /// Turns to what was asked for last. All but that are replaced already. Says whether there was
    /// something new.
    pub fn take(&mut self) -> Result<bool, DynError> {
        let Some(last) = self.waiting.pop() else {
            return Ok(false);
        };
        self.replaced()?;
        for job in std::mem::take(&mut self.waiting) {
            self.active = Some(job);
            self.replaced()?;
        }
        self.active = Some(last);
        self.map_changed();
        Ok(true)
    }

    /// What was said about the places holds no longer.
    pub fn map_changed(&mut self) {
        if let Some(job) = self.active.as_mut() {
            // Through poses the robot is not stopped once it is on its way.
            if self.unreachable != Unreachable::Try && (job.is_waypoints() || job.due.is_some()) {
                job.look_again();
            }
        }
    }

    /// Whether nobody asks before the robot sets off.
    pub fn just_tries(&self) -> bool {
        self.unreachable == Unreachable::Try
    }

    /// Before the robot sets off: whether this can be reached from there, or from where it is.
    pub fn to_look_at(&self) -> Option<(Option<Pose2D>, Place)> {
        let job = self.active.as_ref().filter(|job| job.due.is_some())?;
        let next = *job.unseen.last()?;
        let mut place = job.places.get(next)?.clone();
        if !job.is_waypoints() && next + 1 < job.places.len() {
            // It only passes.
            place.goal.yaw = None;
        }
        Some((job.from, place))
    }

    /// What it is called, for those who read.
    pub fn looks_at(&self) -> String {
        let job = self.active.as_ref();
        let next = job.and_then(|job| Some((job, job.unseen.last()? + 1)));
        next.map_or(String::new(), |(job, k)| match job.places.len() {
            1 => "the goal".to_string(),
            all if job.is_waypoints() => format!("waypoint {k} of {all}"),
            all => format!("pose {k} of {all}"),
        })
    }

    /// The answer to that: where the way ends, nothing if that is not sure, or why there is none.
    pub fn looked(&mut self, found: Result<Option<Pose2D>, (Fault, String)>) {
        let Some(job) = &mut self.active else {
            return;
        };
        let Some(place) = job.unseen.pop() else {
            return;
        };
        match found {
            Ok(end) => job.from = end.or(job.from),
            Err(no) => {
                job.shut.insert(place, no);
            }
        }
    }

    /// Nothing can be said about any, as if the robot itself is stuck.
    pub fn cannot_look(&mut self) {
        if let Some(job) = &mut self.active {
            job.unseen.clear();
        }
    }

    /// Once all were looked at: what follows from it, for those who read.
    pub fn judge(&mut self) -> Result<Option<String>, DynError> {
        let Some(job) = &mut self.active else {
            return Ok(None);
        };
        if job.due.is_none() || !job.unseen.is_empty() || job.judged {
            return Ok(None);
        }
        job.judged = true;
        if job.shut.is_empty() {
            job.why
                .truncate(if job.is_waypoints() { usize::MAX } else { 0 });
            return Ok(None);
        }
        let (waypoints, all) = (job.is_waypoints(), job.places.len());
        let what = if waypoints { "waypoint" } else { "pose" };
        let said = job.shut.iter().map(|(k, (_, why))| match all {
            1 => why.clone(),
            _ => format!("{what} {} of {all} cannot be reached: {why}", k + 1),
        });
        let said = said.collect::<Vec<_>>().join("\n");
        let refuse = match self.unreachable {
            Unreachable::Skip => false,
            Unreachable::LikeNav2 => !waypoints || self.stop_on_failure,
            _ => true,
        };
        if refuse || (!waypoints && job.shut.len() == all) {
            let first = job.shut.values().next();
            let code = first.map_or(0, |(fault, _)| job.asker.code(*fault));
            if waypoints {
                let places = &job.places;
                let missed = job.shut.iter().filter_map(|(&k, (fault, _))| {
                    let place = places.get(k)?.clone();
                    Some((k as u32, place, job.asker.code(*fault)))
                });
                job.missed.extend(missed);
            }
            self.end(GoalStatus::Aborted, code, &said)?;
            return Ok(Some(format!("The robot does not set off.\n{said}")));
        }
        if waypoints {
            if job.shut.contains_key(&job.index) {
                self.pass_over()?;
            }
        } else {
            let left_out = job.shut.iter().map(|(k, (_, why))| {
                let first = why.lines().next().unwrap_or("");
                format!("pose {} was left out: {first}", k + 1)
            });
            job.why = left_out.collect();
        }
        Ok(Some(format!("The robot goes to the others.\n{said}")))
    }

    /// What somebody wants to know.
    pub fn question(&mut self) -> Option<Errand> {
        self.questions.first().map(|(_, what)| what.clone())
    }

    /// The answer to that, or why there is none. It took so long \[s\].
    pub fn answer(
        &mut self,
        answer: Result<Way, (Fault, String)>,
        took: f64,
    ) -> Result<(), DynError> {
        if self.questions.is_empty() {
            return Ok(());
        }
        let (asker, _) = self.questions.remove(0);
        let status = match (asker.is_canceling()?, &answer) {
            (true, _) => GoalStatus::Canceled,
            (_, Ok(_)) => GoalStatus::Succeeded,
            _ => GoalStatus::Aborted,
        };
        let (path, code, why) = match answer {
            Ok(path) => (path, 0, String::new()),
            Err((fault, why)) => (Default::default(), asker.code(fault), why),
        };
        asker.end(Ending {
            status,
            code,
            why,
            missed: Vec::new(),
            path,
            took,
        })
    }

    /// Whether the robot is on a path that somebody gave.
    pub fn is_on_path(&self) -> bool {
        let job = self.active.as_ref();
        job.is_some_and(|job| matches!(job.asker, Asker::Path(_)))
    }

    /// Whether somebody steers.
    pub fn is_by_hand(&self) -> bool {
        let job = self.active.as_ref();
        job.is_some_and(|job| matches!(job.asker, Asker::ByHand(_)))
    }

    /// What to do now, if the robot is to set off.
    pub fn set_off(&mut self, time: f64) -> Option<Errand> {
        let job = self.active.as_mut()?;
        // The clock may have been set back.
        let soon = |due: f64| due <= time || due > time + self.pause;
        job.due.take_if(|due| soon(*due))?;
        if let Some(other) = &job.other {
            return Some(other.clone());
        }
        let all = job.places.iter().enumerate();
        Some(Errand::Places(match job.is_waypoints() {
            true => job.places.get(job.index).cloned().into_iter().collect(),
            false => all
                .filter(|(k, _)| !job.shut.contains_key(k))
                .map(|(_, p)| p.clone())
                .collect(),
        }))
    }

    /// Somebody has given the robot another goal.
    pub fn replaced(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Aborted, 0, "another goal came")
    }

    /// Whether somebody waits for an end.
    pub fn is_active(&self) -> bool {
        self.active.is_some()
    }

    /// Whether the robot is on its way for somebody.
    pub fn is_driving(&self) -> bool {
        self.active.as_ref().is_some_and(|job| job.due.is_none())
    }

    /// Whether it is to stop on the way to its goal.
    pub fn is_cancelled(&self) -> Result<bool, DynError> {
        let active = self.active.as_ref();
        active.map_or(Ok(false), |job| job.asker.is_canceling())
    }

    pub fn cancelled(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Canceled, 0, "")
    }

    pub fn reached(&mut self, time: f64) -> Result<(), DynError> {
        match &self.active {
            Some(job) if job.is_waypoints() => self.next(time + self.pause),
            job => {
                let why = job.as_ref().map(|job| job.why.join("\n"));
                self.end(GoalStatus::Succeeded, 0, &why.unwrap_or_default())
            }
        }
    }

    /// Goes on with the other waypoints, if it was one.
    pub fn failed(&mut self, fault: Fault, why: &str, time: f64) -> Result<(), DynError> {
        let Some(job) = &mut self.active else {
            return Ok(());
        };
        let code = job.asker.code(fault);
        if !job.is_waypoints() || job.index >= job.places.len() {
            let (all, left) = (job.places.len(), job.left);
            let open = (0..all).rev().filter(|k| !job.shut.contains_key(k));
            let on_way_to = open.take(left).last().filter(|_| all > 1);
            let which = on_way_to.map_or(String::new(), |k| {
                format!("on the way to pose {} of {all}: ", k + 1)
            });
            return self.end(GoalStatus::Aborted, code, &(which + why));
        }
        job.miss(fault, why);
        if self.stop_on_failure {
            let why = job.why.join("\n");
            return self.end(GoalStatus::Aborted, code, &why);
        }
        self.next(time)
    }

    /// On to the next waypoint at the time `due`.
    fn next(&mut self, due: f64) -> Result<(), DynError> {
        let Some(job) = &mut self.active else {
            return Ok(());
        };
        job.index += 1;
        if job.index >= job.places.len() {
            // Nor does anything come of going round if there is nowhere to go.
            if job.rounds == 0 || job.shut.len() == job.places.len() {
                // As with Nav2, it succeeds also if some were missed.
                let why = job.why.join("\n");
                return self.end(GoalStatus::Succeeded, 0, &why);
            }
            job.rounds -= 1;
            job.index = 0;
        }
        job.due = Some(due);
        if job.shut.contains_key(&job.index) {
            return self.pass_over();
        }
        Ok(())
    }

    /// Leaves out a waypoint that cannot be reached.
    fn pass_over(&mut self) -> Result<(), DynError> {
        let Some(job) = &mut self.active else {
            return Ok(());
        };
        let due = job.due.unwrap_or(f64::NEG_INFINITY);
        if let Some((fault, why)) = job.shut.get(&job.index).cloned() {
            job.miss(fault, &why);
        }
        self.next(due)
    }

    /// Ends also those that were taken, but not begun.
    pub fn stopped(&mut self) -> Result<(), DynError> {
        while !self.questions.is_empty() {
            self.answer(Err((Fault::NoWay, "the node was stopped".into())), 0.0)?;
        }
        self.take()?;
        self.end(GoalStatus::Aborted, 0, "the node was stopped")
    }

    fn end(&mut self, status: GoalStatus, code: u16, why: &str) -> Result<(), DynError> {
        let Some(job) = self.active.take() else {
            return Ok(());
        };
        // Whoever asked for it to stop is to hear that it did, however it ended.
        let status = match job.asker.is_canceling()? {
            true => GoalStatus::Canceled,
            false => status,
        };
        job.asker.end(Ending {
            status,
            code,
            why: why.to_string(),
            missed: job.missed,
            path: Default::default(),
            took: job.took,
        })
    }

    pub fn tell(&mut self, now: &Progress) -> Result<(), DynError> {
        let Some(job) = &mut self.active else {
            return Ok(());
        };
        if now.recovering && !job.recovering {
            job.recoveries = job.recoveries.saturating_add(1);
        }
        job.recovering = now.recovering;
        job.left = now.goals;
        let began = *job.began.get_or_insert(now.time);
        job.took = now.time - began;
        let known = now.pose.x.is_finite() && now.pose.y.is_finite() && now.pose.yaw.is_finite();
        if !known || (now.time - job.told).abs() < FEEDBACK {
            return Ok(());
        }
        job.told = now.time;
        let mut current_pose = PoseStamped::new().ok_or("cannot allocate a pose")?;
        let here = Place {
            frame: now.frame.to_string(),
            goal: Goal::pose(now.pose),
        };
        here.write(&mut current_pose);
        current_pose.header.stamp = crate::ros::stamp(now.time);
        let navigation_time = crate::ros::stamp((now.time - began).max(0.0));
        let estimated_time_remaining = crate::ros::stamp(now.left / now.speed.max(1e-3));
        let (number_of_recoveries, distance_remaining) = (job.recoveries, now.left as f32);
        match &job.asker {
            Asker::ToPose(handle) => handle.feedback(to_pose::FeedbackContent {
                current_pose,
                navigation_time,
                estimated_time_remaining,
                number_of_recoveries,
                distance_remaining,
            }),
            Asker::ThroughPoses(handle) => handle.feedback(through_poses::FeedbackContent {
                current_pose,
                navigation_time,
                estimated_time_remaining,
                number_of_recoveries,
                distance_remaining,
                number_of_poses_remaining: i16::try_from(now.goals).unwrap_or(i16::MAX),
            }),
            Asker::Waypoints(handle) => handle.feedback(waypoints::FeedbackContent {
                current_waypoint: job.index as u32,
            }),
            Asker::Path(handle) => handle.feedback(along_path::FeedbackContent {
                distance_to_goal: distance_remaining,
                speed: now.drives as f32,
            }),
            Asker::Spin(handle) => handle.feedback(spin::FeedbackContent {
                done: now.done as f32,
            }),
            Asker::BackUp(handle) => handle.feedback(back_up::FeedbackContent {
                done: now.done as f32,
            }),
            Asker::StraightOn(handle) => handle.feedback(straight_on::FeedbackContent {
                done: now.done as f32,
            }),
            Asker::ByHand(handle) => handle.feedback(by_hand::FeedbackContent {
                current_teleop_duration: navigation_time,
            }),
            // These are not under way for long.
            Asker::WayTo(_) | Asker::WayThrough(_) | Asker::Smooth(_) => Ok(()),
        }
    }
}

/// Takes what is asked for by one action, if `ready`.
fn serve<T: ActionMsg + 'static>(
    node: &Arc<Node>,
    selector: &mut Selector,
    name: &str,
    actions: &Rc<RefCell<Actions>>,
    ready: impl Fn() -> bool + 'static,
    read: impl Fn(&SendGoalServiceRequest<T>) -> Errand + 'static,
    asker: impl Fn(GoalHandle<T>) -> Asker + 'static,
) -> Result<bool, DynError> {
    if T::type_support().is_null() {
        return Ok(false);
    }
    let server = Server::<T>::new(node.clone(), name, None)?;
    // The goal and its handle come one after the other.
    let asked = Rc::new(RefCell::new(None));
    let taken = asked.clone();
    let goal = move |request: SendGoalServiceRequest<T>| {
        let yes = ready();
        if yes {
            *asked.borrow_mut() = Some(read(&request));
        }
        yes
    };
    let actions = actions.clone();
    let accept = move |handle| {
        if let Some(errand) = taken.borrow_mut().take() {
            let (mut actions, asker) = (actions.borrow_mut(), asker(handle));
            match errand.is_question() {
                true => actions.questions.push((asker, errand)),
                false => actions.waiting.push(Job::new(asker, errand)),
            }
        }
    };
    Ok(selector.add_action_server(server, goal, accept, |_| true))
}

/// Takes goals by the action `name` if `ready`, which is told whether that needs a map, and by the others of Nav2 if it has the name that
/// it has there. `false` if `nav2_msgs` is not installed.
pub fn serve_all(
    node: &Arc<Node>,
    selector: &mut Selector,
    name: &str,
    actions: &Rc<RefCell<Actions>>,
    ready: impl Fn(bool) -> bool + Clone + 'static,
) -> Result<bool, DynError> {
    let with_map = |needed: bool| {
        let ready = ready.clone();
        move || ready(needed)
    };
    let to_pose = serve::<to_pose::NavigateToPose>(
        node,
        selector,
        name,
        actions,
        with_map(true),
        |r| Errand::Places(vec![Place::of(&r.goal.pose)]),
        Asker::ToPose,
    )?;
    let Some(before) = name.strip_suffix("navigate_to_pose").filter(|_| to_pose) else {
        return Ok(to_pose);
    };
    macro_rules! also {
        ($($name:literal by $asker:ident: $type:ty => |$r:ident| $read:expr;)*) => {
            true $(&& serve::<$type>(
                node,
                selector,
                &format!("{before}{}", $name),
                actions,
                with_map(!matches!($name, "spin" | "backup" | "drive_on_heading" | "assisted_teleop")),
                |$r| $read,
                Asker::$asker,
            )?)*
        };
    }
    Ok(also! {
        "navigate_through_poses" by ThroughPoses: through_poses::NavigateThroughPoses =>
            |r| Errand::Places(Errand::places(&r.goal.poses));
        "follow_waypoints" by Waypoints: waypoints::FollowWaypoints => |r| Errand::Waypoints(
            Errand::places(&r.goal.poses),
            r.goal.goal_index,
            r.goal.number_of_loops,
        );
        "follow_path" by Path: along_path::FollowPath =>
            |r| Errand::Path(Errand::way(&r.goal.path));
        "spin" by Spin: spin::Spin => |r| Errand::Movement(Ok((
            Movement::Spin(f64::from(r.goal.target_yaw)),
            None,
            Errand::time(&r.goal.time_allowance),
        )));
        "backup" by BackUp: back_up::BackUp =>
            |r| Errand::straight(&r.goal.target, r.goal.speed, &r.goal.time_allowance, true);
        "drive_on_heading" by StraightOn: straight_on::DriveOnHeading =>
            |r| Errand::straight(&r.goal.target, r.goal.speed, &r.goal.time_allowance, false);
        "assisted_teleop" by ByHand: by_hand::AssistedTeleop =>
            |r| Errand::ByHand(Errand::time(&r.goal.time_allowance));
        "compute_path_to_pose" by WayTo: way_to::ComputePathToPose => |r| Errand::FindWay(
            r.goal.use_start.then(|| Place::of(&r.goal.start)),
            vec![Place::of(&r.goal.goal)],
        );
        "compute_path_through_poses" by WayThrough: way_through::ComputePathThroughPoses =>
            |r| Errand::FindWay(
                r.goal.use_start.then(|| Place::of(&r.goal.start)),
                Errand::places(&r.goal.goals),
            );
        "smooth_path" by Smooth: smooth::SmoothPath =>
            |r| Errand::Smooth(Errand::way(&r.goal.path));
    })
}

/// How far it is still along the way, or straight to the goal while there is none \[m\].
pub fn left_of(way: &[Point2D], goal: Option<&Goal>, pose: Pose2D) -> f64 {
    let off = |p: &Point2D| (p.x - pose.x).hypot(p.y - pose.y);
    let nearest = (0..way.len()).min_by(|&a, &b| off(&way[a]).total_cmp(&off(&way[b])));
    let Some(k) = nearest else {
        return goal.map_or(0.0, |g| off(&g.position));
    };
    let rest = way[k..].windows(2);
    off(&way[k])
        + rest
            .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
            .sum::<f64>()
}
