//! The actions of Nav2 that send a robot somewhere, so that what was written for Nav2 can send
//! this node goals: `navigate_to_pose`, `navigate_through_poses` and `follow_waypoints`. The
//! messages are found when the node starts, as `nav2_msgs` need not be there.

use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::Goal;
use safe_drive::{
    action::{handle::GoalHandle, server::Server, GoalStatus, SendGoalServiceRequest},
    error::DynError,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::geometry_msgs::msg::{PoseStamped, PoseStampedSeq},
        ActionGoal, ActionMsg, ActionResult, GetUUID, GoalResponse, ResultResponse, RosString,
        TypeSupport,
    },
    node::Node,
    rcl,
    selector::Selector,
};
use std::{
    cell::RefCell,
    ffi::{c_void, CStr},
    ptr,
    rc::Rc,
    sync::{Arc, OnceLock},
};

use crate::ros::planar;

/// Of Nav2, for those who look at the number.
pub const OUTSIDE_MAP: u16 = 204;
pub const NO_VALID_PATH: u16 = 208;
pub const WRONG_FRAME: u16 = 202;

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
}

impl Ending {
    fn why(&self) -> RosString<0> {
        // It cannot hold a zero byte.
        RosString::new(&self.why.replace('\0', " ")).unwrap_or(RosString::null())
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

/// How far the robot is.
pub struct Progress<'a> {
    pub pose: Pose2D,
    pub frame: &'a str,
    /// Left of the way \[m\], and how fast it may drive \[m/s\].
    pub left: f64,
    pub speed: f64,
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
}

macro_rules! each {
    ($asker:expr, $handle:ident => $do:expr) => {
        match $asker {
            Asker::ToPose($handle) => $do,
            Asker::ThroughPoses($handle) => $do,
            Asker::Waypoints($handle) => $do,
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

    fn is_canceling(&self) -> Result<bool, DynError> {
        each!(self, handle => handle.is_canceling())
    }
}

/// Something that the robot was asked to do.
struct Job {
    asker: Asker,
    places: Vec<Place>,
    /// Which of the waypoints is next, and how often to go round again.
    index: usize,
    rounds: u32,
    missed: Vec<(u32, Place, u16)>,
    /// For those who read: why each was missed.
    why: Vec<String>,
    /// How many it still had to go to.
    left: usize,
    /// The robot is to set off at this time by its clock, \[s\], if it is not on its way.
    due: Option<f64>,
    /// When it began by the robot's clock, once that is known, and when feedback was sent last.
    began: Option<f64>,
    told: f64,
    recovering: bool,
    recoveries: i16,
}

impl Job {
    fn new(asker: Asker, places: Vec<Place>, index: u32, rounds: u32) -> Self {
        Self {
            asker,
            places,
            index: index as usize,
            rounds,
            missed: Vec::new(),
            why: Vec::new(),
            left: 0,
            due: Some(f64::NEG_INFINITY),
            began: None,
            told: f64::NEG_INFINITY,
            recovering: false,
            recoveries: 0,
        }
    }

    fn is_waypoints(&self) -> bool {
        matches!(self.asker, Asker::Waypoints(_))
    }
}

/// What was asked for by the actions, one at a time.
#[derive(Default)]
pub struct Actions {
    /// Taken, but not begun, as the answer has to go out first.
    waiting: Vec<Job>,
    active: Option<Job>,
    /// At waypoints: how long to stand there \[s\], and whether to leave out the others if one
    /// cannot be reached.
    pause: f64,
    stop_on_failure: bool,
}

impl Actions {
    pub fn new(pause: f64, stop_on_failure: bool) -> Self {
        Self {
            pause,
            stop_on_failure,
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
        Ok(true)
    }

    /// Where to go now, if the robot is to set off.
    pub fn set_off(&mut self, time: f64) -> Option<Vec<Place>> {
        let job = self.active.as_mut()?;
        // The clock may have been set back.
        let soon = |due: f64| due <= time || due > time + self.pause;
        job.due.take_if(|due| soon(*due))?;
        Some(match job.is_waypoints() {
            true => job.places.get(job.index).cloned().into_iter().collect(),
            false => job.places.clone(),
        })
    }

    /// Somebody has given the robot another goal.
    pub fn replaced(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Aborted, 0, "another goal came")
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
            _ => self.end(GoalStatus::Succeeded, 0, ""),
        }
    }

    /// Goes on with the other waypoints, if it was one.
    pub fn failed(&mut self, code: u16, why: &str, time: f64) -> Result<(), DynError> {
        let Some(job) = &mut self.active else {
            return Ok(());
        };
        let place = job.places.get(job.index);
        let Some(place) = place.filter(|_| job.is_waypoints()) else {
            let (all, left) = (job.places.len(), job.left);
            let which = match left > 0 && all > 1 {
                true => format!("on the way to pose {} of {all}: ", all + 1 - left.min(all)),
                false => String::new(),
            };
            return self.end(GoalStatus::Aborted, code, &(which + why));
        };
        job.missed.push((job.index as u32, place.clone(), code));
        let first = why.lines().next().unwrap_or("");
        let said = format!("waypoint {} was not reached: {first}", job.index + 1);
        // Going round for ever it may fail for ever.
        if job.why.len() < 20 {
            job.why.push(said);
        }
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
            if job.rounds == 0 {
                // As with Nav2, it succeeds also if some were missed.
                let why = job.why.join("\n");
                return self.end(GoalStatus::Succeeded, 0, &why);
            }
            job.rounds -= 1;
            job.index = 0;
        }
        job.due = Some(due);
        Ok(())
    }

    /// Ends also those that were taken, but not begun.
    pub fn stopped(&mut self) -> Result<(), DynError> {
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
    read: impl Fn(&SendGoalServiceRequest<T>) -> (Vec<Place>, u32, u32) + 'static,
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
        if let Some((places, index, rounds)) = taken.borrow_mut().take() {
            let job = Job::new(asker(handle), places, index, rounds);
            actions.borrow_mut().waiting.push(job);
        }
    };
    Ok(selector.add_action_server(server, goal, accept, |_| true))
}

/// Takes goals by the action `name` if `ready`, and by the others of Nav2 if it has the name that
/// it has there. `false` if `nav2_msgs` is not installed.
pub fn serve_all(
    node: &Arc<Node>,
    selector: &mut Selector,
    name: &str,
    actions: &Rc<RefCell<Actions>>,
    ready: impl Fn() -> bool + Clone + 'static,
) -> Result<bool, DynError> {
    let to_pose = serve::<to_pose::NavigateToPose>(
        node,
        selector,
        name,
        actions,
        ready.clone(),
        |r| (vec![Place::of(&r.goal.pose)], 0, 0),
        Asker::ToPose,
    )?;
    let Some(before) = name.strip_suffix("navigate_to_pose").filter(|_| to_pose) else {
        return Ok(to_pose);
    };
    let all = |poses: &PoseStampedSeq<0>| poses.iter().map(Place::of).collect();
    let through = serve::<through_poses::NavigateThroughPoses>(
        node,
        selector,
        &format!("{before}navigate_through_poses"),
        actions,
        ready.clone(),
        move |r| (all(&r.goal.poses), 0, 0),
        Asker::ThroughPoses,
    )?;
    let waypoints = serve::<waypoints::FollowWaypoints>(
        node,
        selector,
        &format!("{before}follow_waypoints"),
        actions,
        ready,
        move |r| {
            (
                all(&r.goal.poses),
                r.goal.goal_index,
                r.goal.number_of_loops,
            )
        },
        Asker::Waypoints,
    )?;
    Ok(through && waypoints)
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
