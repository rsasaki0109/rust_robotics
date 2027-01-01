//! `navigate_to_pose`, the action of Nav2, so that what was written for Nav2 can send this
//! node goals. The messages are found when the node starts, as `nav2_msgs` need not be there.

use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::Goal;
use safe_drive::{
    action::{handle::GoalHandle, server::Server, GoalStatus, SendGoalServiceRequest},
    error::DynError,
    msg::{
        builtin_interfaces::UnsafeTime, common_interfaces::geometry_msgs::msg::PoseStamped,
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

/// Of Nav2, for those who look at the number.
pub const OUTSIDE_MAP: u16 = 204;
pub const NO_VALID_PATH: u16 = 208;
pub const WRONG_FRAME: u16 = 202;

/// Feedback is sent this often \[s\].
const FEEDBACK: f64 = 0.25;

/// How ROS 2 handles the messages of the action, if `nav2_msgs` is installed.
fn type_support() -> Option<*const rcl::rosidl_action_type_support_t> {
    static FOUND: OnceLock<Option<usize>> = OnceLock::new();
    let found = FOUND.get_or_init(|| {
        let file = c"libnav2_msgs__rosidl_typesupport_c.so";
        let name: &CStr =
            c"rosidl_typesupport_c__get_action_type_support_handle__nav2_msgs__action__NavigateToPose";
        // SAFETY: the library is that of ROS 2, and stays open. By its header the function takes
        // nothing and gives a pointer to something that is there as long as the library.
        unsafe {
            let library = libc::dlopen(file.as_ptr(), libc::RTLD_NOW);
            if library.is_null() {
                return None;
            }
            let function = libc::dlsym(library, name.as_ptr());
            if function.is_null() {
                return None;
            }
            type Get = unsafe extern "C" fn() -> *const rcl::rosidl_action_type_support_t;
            let handle = std::mem::transmute::<*mut c_void, Get>(function)();
            (!handle.is_null()).then_some(handle as usize)
        }
    });
    found.map(|handle| handle as *const _)
}

// The messages as in nav2_msgs/action/detail/navigate_to_pose__struct.h of Jazzy. Their fields
// free themselves. An action server only needs the type of the action as a whole.
macro_rules! message {
    ($name:ident { $($field:ident: $type:ty),* }) => {
        #[repr(C)]
        #[allow(dead_code)]
        pub struct $name { $($field: $type),* }

        impl TypeSupport for $name {
            fn type_support() -> *const rcl::rosidl_message_type_support_t {
                ptr::null()
            }
        }
    };
}
macro_rules! has_uuid {
    ($($name:ident),*) => { $(impl GetUUID for $name {
        fn get_uuid(&self) -> &[u8; 16] {
            &self.goal_id
        }
    })* };
}

message!(GoalContent {
    pose: PoseStamped,
    behavior_tree: RosString<0>
});
message!(SendGoalRequest {
    goal_id: [u8; 16],
    goal: GoalContent
});
message!(SendGoalResponse {
    accepted: bool,
    stamp: UnsafeTime
});
message!(GetResultRequest { goal_id: [u8; 16] });
message!(ResultMessage {
    error_code: u16,
    error_msg: RosString<0>
});
message!(GetResultResponse {
    status: i8,
    result: ResultMessage
});
message!(FeedbackContent {
    current_pose: PoseStamped,
    // `Duration` looks like `Time`.
    navigation_time: UnsafeTime,
    estimated_time_remaining: UnsafeTime,
    number_of_recoveries: i16,
    distance_remaining: f32
});
message!(FeedbackMessage {
    goal_id: [u8; 16],
    feedback: FeedbackContent
});
has_uuid!(SendGoalRequest, GetResultRequest, FeedbackMessage);

/// How a goal ended. safe_drive says of all that they succeeded, so this carries the truth.
#[derive(Clone)]
pub struct Ending {
    status: GoalStatus,
    code: u16,
    why: String,
}

impl TypeSupport for Ending {
    fn type_support() -> *const rcl::rosidl_message_type_support_t {
        ptr::null()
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

pub struct NavigateToPose;

impl ActionMsg for NavigateToPose {
    type Goal = SendGoal;
    type Result = GetResult;
    type Feedback = FeedbackMessage;
    type GoalContent = GoalContent;
    type ResultContent = Ending;
    type FeedbackContent = FeedbackContent;

    fn type_support() -> *const rcl::rosidl_action_type_support_t {
        type_support().unwrap_or(ptr::null())
    }

    fn new_goal_request(goal: GoalContent, goal_id: [u8; 16]) -> SendGoalRequest {
        SendGoalRequest { goal_id, goal }
    }

    fn new_result_response(_: u8, ending: Ending) -> GetResultResponse {
        // It cannot hold a zero byte.
        let why = ending.why.replace('\0', " ");
        GetResultResponse {
            status: ending.status as i8,
            result: ResultMessage {
                error_code: ending.code,
                error_msg: RosString::new(&why).unwrap_or(RosString::null()),
            },
        }
    }

    fn new_feedback_message(feedback: FeedbackContent, goal_id: [u8; 16]) -> FeedbackMessage {
        FeedbackMessage { goal_id, feedback }
    }
}

/// How far the robot is.
pub struct Progress<'a> {
    pub pose: Pose2D,
    pub frame: &'a str,
    /// Left of the way \[m\], and how fast it may drive \[m/s\].
    pub left: f64,
    pub speed: f64,
    pub recovering: bool,
    /// By the clock of the robot \[s\].
    pub time: f64,
}

/// The goal that the robot is on its way to.
struct Active {
    handle: GoalHandle<NavigateToPose>,
    /// When it began by the robot's clock, once that is known, and when feedback was sent last.
    began: Option<f64>,
    told: f64,
    recovering: bool,
    recoveries: i16,
}

impl Active {
    fn end(&self, status: GoalStatus, code: u16, why: &str) -> Result<(), DynError> {
        let ending = Ending {
            status,
            code,
            why: why.to_string(),
        };
        match status {
            GoalStatus::Succeeded => self.handle.finish(ending),
            GoalStatus::Canceled => self.handle.canceled(ending),
            _ => {
                self.handle.abort()?;
                // This is what sends the result. It cannot succeed any more, so the error is due.
                let _ = self.handle.finish(ending);
                Ok(())
            }
        }
    }
}

/// Goals by the action, one at a time.
#[derive(Default)]
pub struct Actions {
    /// Taken, but not begun, as the answer has to go out first.
    waiting: Vec<(PoseStamped, GoalHandle<NavigateToPose>)>,
    active: Option<Active>,
}

impl Actions {
    /// The next goal to begin. All but the last of those waiting are replaced already.
    pub fn take(&mut self) -> Result<Option<PoseStamped>, DynError> {
        let Some((pose, handle)) = self.waiting.pop() else {
            return Ok(None);
        };
        self.replaced()?;
        let active = |handle| Active {
            handle,
            began: None,
            told: f64::NEG_INFINITY,
            recovering: false,
            recoveries: 0,
        };
        for (_, handle) in std::mem::take(&mut self.waiting) {
            self.active = Some(active(handle));
            self.replaced()?;
        }
        self.active = Some(active(handle));
        Ok(Some(pose))
    }

    /// Somebody has given the robot another goal.
    pub fn replaced(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Aborted, 0, "another goal came")
    }

    pub fn is_active(&self) -> bool {
        self.active.is_some()
    }

    /// Whether it is to stop on the way to its goal.
    pub fn is_cancelled(&self) -> Result<bool, DynError> {
        let active = self.active.as_ref();
        active.map_or(Ok(false), |a| a.handle.is_canceling())
    }

    pub fn cancelled(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Canceled, 0, "")
    }

    pub fn reached(&mut self) -> Result<(), DynError> {
        self.end(GoalStatus::Succeeded, 0, "")
    }

    pub fn failed(&mut self, code: u16, why: &str) -> Result<(), DynError> {
        self.end(GoalStatus::Aborted, code, why)
    }

    /// Ends also those that were taken, but not begun.
    pub fn stopped(&mut self) -> Result<(), DynError> {
        self.take()?;
        self.failed(0, "the node was stopped")
    }

    fn end(&mut self, status: GoalStatus, code: u16, why: &str) -> Result<(), DynError> {
        let Some(active) = self.active.take() else {
            return Ok(());
        };
        // Whoever asked for it to stop is to hear that it did, however it ended.
        match active.handle.is_canceling()? {
            true => active.end(GoalStatus::Canceled, code, why),
            false => active.end(status, code, why),
        }
    }

    pub fn tell(&mut self, now: &Progress) -> Result<(), DynError> {
        let Some(active) = &mut self.active else {
            return Ok(());
        };
        if now.recovering && !active.recovering {
            active.recoveries = active.recoveries.saturating_add(1);
        }
        active.recovering = now.recovering;
        let began = *active.began.get_or_insert(now.time);
        let known = now.pose.x.is_finite() && now.pose.y.is_finite() && now.pose.yaw.is_finite();
        if !known || (now.time - active.told).abs() < FEEDBACK {
            return Ok(());
        }
        active.told = now.time;
        let mut at = PoseStamped::new().ok_or("cannot allocate a pose")?;
        at.header.stamp = crate::ros::stamp(now.time);
        at.header.frame_id.assign(now.frame);
        (at.pose.position.x, at.pose.position.y) = (now.pose.x, now.pose.y);
        let half = 0.5 * now.pose.yaw;
        (at.pose.orientation.z, at.pose.orientation.w) = half.sin_cos();
        active.handle.feedback(FeedbackContent {
            current_pose: at,
            navigation_time: crate::ros::stamp((now.time - began).max(0.0)),
            estimated_time_remaining: crate::ros::stamp(now.left / now.speed.max(1e-3)),
            number_of_recoveries: active.recoveries,
            distance_remaining: now.left as f32,
        })
    }
}

/// Take goals under this name from now on. `ready` says whether the robot can take any, or why
/// not. Gives false if `nav2_msgs` is not installed.
pub fn serve(
    node: Arc<Node>,
    selector: &mut Selector,
    name: &str,
    actions: Rc<RefCell<Actions>>,
    ready: impl Fn() -> bool + 'static,
) -> Result<bool, DynError> {
    if type_support().is_none() {
        return Ok(false);
    }
    let server = Server::<NavigateToPose>::new(node, name, None)?;
    // The goal and its handle come one after the other.
    let asked = Rc::new(RefCell::new(None));
    let taken = asked.clone();
    let goal = move |request: SendGoalServiceRequest<NavigateToPose>| {
        let yes = ready();
        if yes {
            *asked.borrow_mut() = Some(request.goal.pose);
        }
        yes
    };
    let accept = move |handle| {
        if let Some(pose) = taken.borrow_mut().take() {
            actions.borrow_mut().waiting.push((pose, handle));
        }
    };
    Ok(selector.add_action_server(server, goal, accept, |_| true))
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
