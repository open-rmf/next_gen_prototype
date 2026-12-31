use crate::{
    agent::AmclPose,
    navigation_server::AgentPose,
    safe_zone::{
        build_progress_status, LatestProgress, PlanErrorPublisher, ProgressPublisher,
        ProgressTracker,
    },
    state::AgentNavState,
    Nav2Agent,
};
use bevy::prelude::*;
use bevy_ros2::{RclrsExecutorCommands, RclrsNode, RosActionClient};
use crossbeam::channel::{unbounded, Receiver, Sender};
use crossflow::prelude::Blocking;
use futures::{FutureExt, Stream, StreamExt};
use nalgebra::UnitQuaternion;
use rclrs::*;
use ros_env::{
    builtin_interfaces::msg::Time as RosTime,
    geometry_msgs::msg::{Point, Pose, PoseStamped, Quaternion},
    nav2_msgs::action::{
        DockRobot, DockRobot_Goal, NavigateToPose, NavigateToPose_Feedback, NavigateToPose_Goal,
        UndockRobot, UndockRobot_Goal,
    },
    rmf_prototype_msgs::msg::{Error as RmfError, PlanError, SafeZoneId},
    std_msgs::msg::Header,
};
use std::{
    future::Future,
    ops::DerefMut,
    pin::Pin,
    sync::{Arc, Condvar, Mutex},
    time::Duration,
};
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};

const MAX_TARGET_POSE_RETRIES: u8 = 3;
const INNER_CANCEL_TIMEOUT: Duration = Duration::from_secs(5);
const SEND_GOAL_RECOVERY_GRACE_DELAY: Duration = Duration::from_millis(200);
const RESULT_AFTER_TERMINAL_STATUS_RETRY_DELAY: Duration = Duration::from_secs(1);
const RESULT_AFTER_TERMINAL_STATUS_FALLBACK_DELAY: Duration = Duration::from_secs(2);

struct TimeoutWakeGuard(Arc<(Mutex<bool>, Condvar)>);

impl Drop for TimeoutWakeGuard {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.0;
        let mut finished = lock.lock().unwrap_or_else(|e| e.into_inner());
        *finished = true;
        cvar.notify_one();
    }
}

/// Executor-agnostic timeout wrapper (safe on both `rclrs::BasicExecutor` and `tokio::runtime`).
///
/// Uses a `Condvar`-cancellable timer thread with a `Drop` guard so both fast
/// completions and dropped futures wake and exit the timer thread immediately.
async fn with_timeout<F, T>(duration: Duration, fut: F) -> Option<T>
where
    F: Future<Output = T>,
{
    let done = Arc::new((Mutex::new(false), Condvar::new()));
    let _wake_guard = TimeoutWakeGuard(Arc::clone(&done));
    let done_timer = Arc::clone(&done);
    let (tx, rx) = tokio::sync::oneshot::channel::<()>();

    std::thread::spawn(move || {
        let (lock, cvar) = &*done_timer;
        let guard = lock.lock().unwrap_or_else(|e| e.into_inner());
        let (guard, _) = cvar
            .wait_timeout_while(guard, duration, |&mut finished| !finished)
            .unwrap_or_else(|e| e.into_inner());
        if !*guard {
            let _ = tx.send(());
        }
    });

    tokio::select! {
        biased;
        val = fut => Some(val),
        _ = rx => None,
    }
}

/// Action-agnostic cancellation strategy for any active ROS 2 inner goal handle.
pub trait NavActionStrategy: Send + Sync {
    fn cancel_and_wait<'a>(&'a self) -> Pin<Box<dyn Future<Output = bool> + Send + 'a>>;
}

impl<A: ActionIDL> NavActionStrategy for GoalClient<A> {
    fn cancel_and_wait<'a>(&'a self) -> Pin<Box<dyn Future<Output = bool> + Send + 'a>> {
        Box::pin(async move {
            let accepted = self.cancellation.cancel().await.is_accepted();
            if accepted {
                let result_fut = self.result.clone();
                let status_fut = wait_for_terminal_status(self.status.clone());
                tokio::select! {
                    biased;
                    _ = result_fut => {}
                    maybe_status = status_fut => {
                        if maybe_status.is_none() {
                            let _ = self.result.clone().await;
                        }
                    }
                }
            }
            accepted
        })
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum InnerNavigationAction {
    #[default]
    NavigateToPose,
    DockRobot {
        navigate_to_staging_pose: bool,
    },
    UndockRobot,
}

impl InnerNavigationAction {
    pub fn holds_pre_waypoint_progress(&self) -> bool {
        matches!(self, Self::DockRobot { .. } | Self::UndockRobot)
    }
}

#[derive(Clone, Debug, Event)]
pub struct InnerNavigationTarget {
    pub agent: Entity,
    pub safe_zone_id: SafeZoneId,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub action: InnerNavigationAction,
    pub retry_count: u8,
}

impl InnerNavigationTarget {
    pub fn new(agent: Entity, safe_zone_id: SafeZoneId, x: f64, y: f64, yaw: f64) -> Self {
        Self {
            agent,
            safe_zone_id,
            x,
            y,
            yaw,
            action: InnerNavigationAction::NavigateToPose,
            retry_count: 0,
        }
    }

    pub fn with_action(
        agent: Entity,
        safe_zone_id: SafeZoneId,
        x: f64,
        y: f64,
        yaw: f64,
        action: InnerNavigationAction,
    ) -> Self {
        Self {
            agent,
            safe_zone_id,
            x,
            y,
            yaw,
            action,
            retry_count: 0,
        }
    }
}

#[derive(Clone, Debug, Event)]
pub struct CancelInnerForAgent {
    pub agent: Entity,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GoalOutcomeStatus {
    Succeeded,
    Cancelled,
    Aborted,
    DockingFailed { error_code: u16, msg: String },
    UndockingFailed { error_code: u16, msg: String },
}

/// Commands sent from Bevy's deterministic tick pipeline to an agent's serialized
/// inner-navigation actor.
#[derive(Clone, Debug)]
pub enum InnerNavCommand {
    Dispatch(InnerNavigationTarget),
    Cancel,
}

/// Events emitted by an agent's serialized inner-navigation actor back to Bevy.
#[derive(Clone)]
pub enum InnerNavEvent {
    Feedback {
        safe_zone_id: SafeZoneId,
        feedback: NavigateToPose_Feedback,
    },
    Finished {
        target: InnerNavigationTarget,
        status: GoalOutcomeStatus,
        /// `true` when this cancellation was requested by us (explicit `Cancel` or
        /// preemption); `false` when inner Nav2 terminated or cancelled the goal on its own.
        requested_by_us: bool,
    },
}

/// Per-agent handle to its single serialized inner-navigation actor.
///
/// All inner Nav2 RPCs (`NavigateToPose`, `DockRobot`, `UndockRobot`) for a robot
/// are serialized inside that robot's actor task, eliminating concurrent goal
/// dispatches, handle-registration races, and `cancel_all_goals()` TOCTOU windows.
#[derive(Component, Clone)]
pub struct InnerNavigationClient {
    cmd_tx: UnboundedSender<InnerNavCommand>,
    event_rx: Receiver<InnerNavEvent>,
}

impl InnerNavigationClient {
    pub fn from_channels(
        cmd_tx: UnboundedSender<InnerNavCommand>,
        event_rx: Receiver<InnerNavEvent>,
    ) -> Self {
        Self { cmd_tx, event_rx }
    }

    pub fn dispatch(&self, target: InnerNavigationTarget) {
        if self.cmd_tx.send(InnerNavCommand::Dispatch(target)).is_err() {
            error!("Inner navigation actor channel closed; failed to send Dispatch command.");
        }
    }

    pub fn cancel(&self) {
        if self.cmd_tx.send(InnerNavCommand::Cancel).is_err() {
            error!("Inner navigation actor channel closed; failed to send Cancel command.");
        }
    }

    pub fn try_recv_event(&self) -> Option<InnerNavEvent> {
        self.event_rx.try_recv().ok()
    }
}

#[derive(Component, Clone, Default)]
pub struct LatestInnerFeedbackPose(pub Option<PoseStamped>);

/// Stream item yielded by a running inner Nav2 goal inside [`run_inner_nav_actor`].
pub enum InnerGoalStreamEvent {
    Feedback(NavigateToPose_Feedback),
    Finished(GoalOutcomeStatus),
}

/// An accepted inner Nav2 goal with its exact cancellation handle and event stream.
pub struct RunningInnerGoal {
    pub cancel_handle: Arc<dyn NavActionStrategy>,
    pub events: Pin<Box<dyn Stream<Item = InnerGoalStreamEvent> + Send>>,
}

/// Async transport abstraction used by [`run_inner_nav_actor`] so the actor loop is
/// action-type-agnostic and unit-testable without a live ROS 2 DDS graph.
pub trait InnerNavBackend: Send + Sync + 'static {
    fn start_goal<'a>(
        &'a self,
        target: &'a InnerNavigationTarget,
    ) -> Pin<Box<dyn Future<Output = Result<RunningInnerGoal, GoalOutcomeStatus>> + Send + 'a>>;
}

struct RosInnerNavBackend {
    nav_client: Arc<RosActionClient<NavigateToPose>>,
    dock_client: Arc<RosActionClient<DockRobot>>,
    undock_client: Arc<RosActionClient<UndockRobot>>,
}

async fn wait_for_terminal_status(
    mut status: impl DerefMut<Target = tokio::sync::watch::Receiver<GoalStatus>>,
) -> Option<GoalStatus> {
    loop {
        {
            let current = status.borrow_and_update();
            if current.code.is_terminated() {
                return Some(current.clone());
            }
        }
        if status.changed().await.is_err() {
            return None;
        }
    }
}

/// Awaits a goal's `GetResult` response while also watching `/_action/status`.
///
/// `rclrs` sends `GetResult` once upon goal acceptance; if the RMW (e.g. CycloneDDS
/// during initial endpoint matching) drops that service call or response, `result`
/// would hang forever even after the action server publishes a terminal `GoalStatus`.
/// When a terminal status arrives first:
/// 1. Give the initial `GetResult` response `retry_delay` to arrive normally.
/// 2. Re-issue `GetResult` once via `retry_result(goal_id)` and race both for `fallback_delay`.
/// 3. Fall back to `fallback_from_status(code)` if neither response arrives.
#[derive(Clone, Copy, Debug)]
struct ResultFallbackConfig {
    action_label: &'static str,
    retry_delay: Duration,
    fallback_delay: Duration,
}

impl ResultFallbackConfig {
    const fn default_for(action_label: &'static str) -> Self {
        Self {
            action_label,
            retry_delay: RESULT_AFTER_TERMINAL_STATUS_RETRY_DELAY,
            fallback_delay: RESULT_AFTER_TERMINAL_STATUS_FALLBACK_DELAY,
        }
    }
}

fn map_nav_status(code: GoalStatusCode) -> GoalOutcomeStatus {
    match code {
        GoalStatusCode::Succeeded => GoalOutcomeStatus::Succeeded,
        GoalStatusCode::Cancelled => GoalOutcomeStatus::Cancelled,
        _ => GoalOutcomeStatus::Aborted,
    }
}

fn map_dock_result(
    (status, response): (GoalStatusCode, ros_env::nav2_msgs::action::DockRobot_Result),
) -> GoalOutcomeStatus {
    match status {
        GoalStatusCode::Succeeded if response.success => GoalOutcomeStatus::Succeeded,
        GoalStatusCode::Cancelled => GoalOutcomeStatus::Cancelled,
        _ => GoalOutcomeStatus::DockingFailed {
            error_code: response.error_code,
            msg: response.error_msg,
        },
    }
}

fn map_dock_fallback(code: GoalStatusCode) -> GoalOutcomeStatus {
    match code {
        GoalStatusCode::Succeeded => GoalOutcomeStatus::Succeeded,
        GoalStatusCode::Cancelled => GoalOutcomeStatus::Cancelled,
        _ => GoalOutcomeStatus::DockingFailed {
            error_code: 0,
            msg: format!(
                "DockRobot terminated with status {:?} (GetResult timed out)",
                code
            ),
        },
    }
}

fn map_undock_result(
    (status, response): (
        GoalStatusCode,
        ros_env::nav2_msgs::action::UndockRobot_Result,
    ),
) -> GoalOutcomeStatus {
    match status {
        GoalStatusCode::Succeeded if response.success => GoalOutcomeStatus::Succeeded,
        GoalStatusCode::Cancelled => GoalOutcomeStatus::Cancelled,
        _ => GoalOutcomeStatus::UndockingFailed {
            error_code: response.error_code,
            msg: response.error_msg,
        },
    }
}

fn map_undock_fallback(code: GoalStatusCode) -> GoalOutcomeStatus {
    match code {
        GoalStatusCode::Succeeded => GoalOutcomeStatus::Succeeded,
        GoalStatusCode::Cancelled => GoalOutcomeStatus::Cancelled,
        _ => GoalOutcomeStatus::UndockingFailed {
            error_code: 0,
            msg: format!(
                "UndockRobot terminated with status {:?} (GetResult timed out)",
                code
            ),
        },
    }
}

fn map_nav_result(
    (code, _): (
        GoalStatusCode,
        ros_env::nav2_msgs::action::NavigateToPose_Result,
    ),
) -> GoalOutcomeStatus {
    map_nav_status(code)
}

fn make_retry_result<A: ActionIDL>(
    action_label: &'static str,
    client: Arc<RosActionClient<A>>,
    map_res: fn((GoalStatusCode, A::Result)) -> GoalOutcomeStatus,
) -> impl FnOnce(GoalUuid) -> Option<Pin<Box<dyn Future<Output = GoalOutcomeStatus> + Send>>> {
    move |goal_id| match client.try_receive_result(goal_id) {
        Ok(res) => Some(Box::pin(res.map(map_res))),
        Err(err) => {
            warn!(
                "{} try_receive_result failed for {:?}: {}",
                action_label, goal_id, err
            );
            None
        }
    }
}

async fn resolve_goal_outcome_with_status_fallback<FRes, FRetry, FFb>(
    config: ResultFallbackConfig,
    initial_result: FRes,
    status_watcher: impl DerefMut<Target = tokio::sync::watch::Receiver<GoalStatus>>,
    retry_result: FRetry,
    fallback_from_status: FFb,
) -> GoalOutcomeStatus
where
    FRes: Future<Output = GoalOutcomeStatus>,
    FRetry: FnOnce(GoalUuid) -> Option<Pin<Box<dyn Future<Output = GoalOutcomeStatus> + Send>>>,
    FFb: FnOnce(GoalStatusCode) -> GoalOutcomeStatus,
{
    tokio::pin!(initial_result);
    let status_fut = wait_for_terminal_status(status_watcher);
    tokio::pin!(status_fut);

    let terminal_status = tokio::select! {
        biased;
        outcome = &mut initial_result => return outcome,
        maybe_status = &mut status_fut => match maybe_status {
            Some(status) => status,
            // Status channel closed without a terminal status; keep awaiting GetResult.
            None => {
                warn!(
                    "{} status channel closed without terminal status; continuing to await GetResult.",
                    config.action_label
                );
                return initial_result.await;
            }
        },
    };

    if let Some(outcome) = with_timeout(config.retry_delay, &mut initial_result).await {
        return outcome;
    }

    warn!(
        "{} goal {:?} reached terminal status {:?} without GetResult response after {:?}; retrying GetResult.",
        config.action_label, terminal_status.goal_id, terminal_status.code, config.retry_delay
    );

    if let Some(mut retried_fut) = retry_result(terminal_status.goal_id) {
        let raced = async {
            tokio::select! {
                biased;
                outcome = &mut initial_result => outcome,
                outcome = &mut retried_fut => outcome,
            }
        };
        if let Some(outcome) = with_timeout(config.fallback_delay, raced).await {
            return outcome;
        }
    } else if let Some(outcome) = with_timeout(config.fallback_delay, &mut initial_result).await {
        return outcome;
    }

    warn!(
        "{} goal {:?} GetResult still unanswered after retry ({:?}); falling back to /_action/status ({:?}).",
        config.action_label, terminal_status.goal_id, config.fallback_delay, terminal_status.code
    );
    fallback_from_status(terminal_status.code)
}

async fn wait_for_accepted_or_later_status(
    mut status: impl DerefMut<Target = tokio::sync::watch::Receiver<GoalStatus>>,
) -> Option<GoalStatus> {
    loop {
        {
            let current = status.borrow_and_update();
            if current.code != GoalStatusCode::Unknown {
                return Some(current.clone());
            }
        }
        if status.changed().await.is_err() {
            return None;
        }
    }
}

#[derive(Debug, PartialEq)]
enum GoalAcceptance<G> {
    Accepted(G),
    Rejected,
    RecoveredFromStatus(GoalStatus),
}

/// Awaits `RequestedGoalClient` while watching `/_action/status` for `goal_id`.
///
/// Works around an `rclrs` 0.8.0 TOCTOU race in `ActionClientGoalBoard::request_goal`,
/// where `rcl_action_send_goal_request` runs before `pending_goal_clients.insert(seq, ...)`,
/// causing fast loopback `SendGoal` responses to be discarded and `.await` to hang forever.
/// If `/_action/status` reports a non-`Unknown` status for `goal_id` and `requested` still
/// has not resolved after `grace_delay`, returns `RecoveredFromStatus`.
async fn await_goal_acceptance_with_status_recovery<G, FReq>(
    action_label: &'static str,
    goal_id: GoalUuid,
    requested: FReq,
    status_watcher: impl DerefMut<Target = tokio::sync::watch::Receiver<GoalStatus>>,
    grace_delay: Duration,
) -> GoalAcceptance<G>
where
    FReq: Future<Output = Option<G>>,
{
    tokio::pin!(requested);
    let status_fut = wait_for_accepted_or_later_status(status_watcher);
    tokio::pin!(status_fut);

    let observed_status = tokio::select! {
        biased;
        res = &mut requested => {
            return match res {
                Some(goal_client) => GoalAcceptance::Accepted(goal_client),
                None => GoalAcceptance::Rejected,
            };
        }
        maybe_status = &mut status_fut => match maybe_status {
            Some(status) => status,
            None => {
                return match requested.await {
                    Some(goal_client) => GoalAcceptance::Accepted(goal_client),
                    None => GoalAcceptance::Rejected,
                };
            }
        },
    };

    match with_timeout(grace_delay, &mut requested).await {
        Some(Some(goal_client)) => GoalAcceptance::Accepted(goal_client),
        Some(None) => GoalAcceptance::Rejected,
        None => {
            warn!(
                "{} SendGoal response lost for {:?} (rclrs TOCTOU race); recovering via /_action/status ({:?}).",
                action_label, goal_id, observed_status.code
            );
            GoalAcceptance::RecoveredFromStatus(observed_status)
        }
    }
}

struct RecoveredGoalCancelHandle<A: ActionIDL> {
    client: Arc<RosActionClient<A>>,
    goal_id: GoalUuid,
    status: StatusWatcher<A>,
}

impl<A: ActionIDL> NavActionStrategy for RecoveredGoalCancelHandle<A> {
    fn cancel_and_wait<'a>(&'a self) -> Pin<Box<dyn Future<Output = bool> + Send + 'a>> {
        Box::pin(async move {
            let accepted = self.client.cancel_goal(self.goal_id).await.is_accepted();
            if accepted {
                let _ = wait_for_terminal_status(self.status.clone()).await;
            }
            accepted
        })
    }
}

struct AcceptedActionGoal<A: ActionIDL> {
    goal_id: GoalUuid,
    cancel_handle: Arc<dyn NavActionStrategy>,
    feedback: FeedbackClient<A>,
    status: StatusWatcher<A>,
    initial_result: Pin<Box<dyn Future<Output = GoalOutcomeStatus> + Send>>,
}

async fn request_goal_with_recovery<A: ActionIDL>(
    action_label: &'static str,
    client: &Arc<RosActionClient<A>>,
    goal: A::Goal,
    map_res: fn((GoalStatusCode, A::Result)) -> GoalOutcomeStatus,
) -> Option<AcceptedActionGoal<A>> {
    let requested = client.request_goal(goal);
    let goal_id = *requested.goal_id();
    let mut status_watcher = client.watch_status(goal_id);

    match await_goal_acceptance_with_status_recovery(
        action_label,
        goal_id,
        requested,
        &mut *status_watcher,
        SEND_GOAL_RECOVERY_GRACE_DELAY,
    )
    .await
    {
        GoalAcceptance::Accepted(goal_client) => {
            let cancel_handle: Arc<dyn NavActionStrategy> = Arc::new(goal_client.clone());
            let GoalClient {
                feedback,
                status,
                result,
                ..
            } = goal_client;
            Some(AcceptedActionGoal {
                goal_id,
                cancel_handle,
                feedback,
                status,
                initial_result: Box::pin(result.map(map_res)),
            })
        }
        GoalAcceptance::Rejected => None,
        GoalAcceptance::RecoveredFromStatus(_) => {
            let cancel_handle: Arc<dyn NavActionStrategy> = Arc::new(RecoveredGoalCancelHandle {
                client: Arc::clone(client),
                goal_id,
                status: status_watcher.clone(),
            });
            let feedback = client.receive_feedback(goal_id);
            let initial_result: Pin<Box<dyn Future<Output = GoalOutcomeStatus> + Send>> =
                match client.try_receive_result(goal_id) {
                    Ok(res) => Box::pin(res.map(map_res)),
                    Err(err) => {
                        warn!(
                            "{} try_receive_result during SendGoal recovery failed for {:?}: {}",
                            action_label, goal_id, err
                        );
                        Box::pin(std::future::pending())
                    }
                };
            Some(AcceptedActionGoal {
                goal_id,
                cancel_handle,
                feedback,
                status: status_watcher,
                initial_result,
            })
        }
    }
}

impl InnerNavBackend for RosInnerNavBackend {
    fn start_goal<'a>(
        &'a self,
        target: &'a InnerNavigationTarget,
    ) -> Pin<Box<dyn Future<Output = Result<RunningInnerGoal, GoalOutcomeStatus>> + Send + 'a>>
    {
        let pose = target_to_pose_stamped(target.x, target.y, target.yaw);
        let action = target.action.clone();
        Box::pin(async move {
            match action {
                InnerNavigationAction::DockRobot {
                    navigate_to_staging_pose,
                } => {
                    let goal = DockRobot_Goal {
                        use_dock_id: false,
                        dock_id: String::new(),
                        dock_pose: pose,
                        dock_type: String::new(),
                        max_staging_time: 1000.0,
                        navigate_to_staging_pose,
                    };
                    info!(
                        "Requesting DockRobot goal for SafeZone {:?}...",
                        target.safe_zone_id
                    );
                    let Some(accepted) = request_goal_with_recovery(
                        "DockRobot",
                        &self.dock_client,
                        goal,
                        map_dock_result,
                    )
                    .await
                    else {
                        warn!(
                            "DockRobot goal rejected/failed to send for SafeZone {:?}.",
                            target.safe_zone_id
                        );
                        return Err(GoalOutcomeStatus::DockingFailed {
                            error_code: 0,
                            msg: "Failed to request DockRobot goal".to_string(),
                        });
                    };
                    info!(
                        "DockRobot goal accepted (goal_id={:?}) for SafeZone {:?}; awaiting result.",
                        accepted.goal_id, target.safe_zone_id
                    );
                    let retry = make_retry_result(
                        "DockRobot",
                        Arc::clone(&self.dock_client),
                        map_dock_result,
                    );
                    let AcceptedActionGoal {
                        cancel_handle,
                        status,
                        initial_result,
                        ..
                    } = accepted;
                    let events = futures::stream::once(async move {
                        let outcome = resolve_goal_outcome_with_status_fallback(
                            ResultFallbackConfig::default_for("DockRobot"),
                            initial_result,
                            status,
                            retry,
                            map_dock_fallback,
                        )
                        .await;
                        InnerGoalStreamEvent::Finished(outcome)
                    });
                    Ok(RunningInnerGoal {
                        cancel_handle,
                        events: Box::pin(events),
                    })
                }
                InnerNavigationAction::UndockRobot => {
                    let goal = UndockRobot_Goal {
                        dock_type: String::new(),
                        max_undocking_time: 30.0,
                    };
                    info!(
                        "Requesting UndockRobot goal for SafeZone {:?}...",
                        target.safe_zone_id
                    );
                    let Some(accepted) = request_goal_with_recovery(
                        "UndockRobot",
                        &self.undock_client,
                        goal,
                        map_undock_result,
                    )
                    .await
                    else {
                        warn!(
                            "UndockRobot goal rejected/failed to send for SafeZone {:?}.",
                            target.safe_zone_id
                        );
                        return Err(GoalOutcomeStatus::UndockingFailed {
                            error_code: 0,
                            msg: "Failed to request UndockRobot goal".to_string(),
                        });
                    };
                    info!(
                        "UndockRobot goal accepted (goal_id={:?}) for SafeZone {:?}; awaiting result.",
                        accepted.goal_id, target.safe_zone_id
                    );
                    let retry = make_retry_result(
                        "UndockRobot",
                        Arc::clone(&self.undock_client),
                        map_undock_result,
                    );
                    let AcceptedActionGoal {
                        cancel_handle,
                        status,
                        initial_result,
                        ..
                    } = accepted;
                    let events = futures::stream::once(async move {
                        let outcome = resolve_goal_outcome_with_status_fallback(
                            ResultFallbackConfig::default_for("UndockRobot"),
                            initial_result,
                            status,
                            retry,
                            map_undock_fallback,
                        )
                        .await;
                        InnerGoalStreamEvent::Finished(outcome)
                    });
                    Ok(RunningInnerGoal {
                        cancel_handle,
                        events: Box::pin(events),
                    })
                }
                InnerNavigationAction::NavigateToPose => {
                    let goal = NavigateToPose_Goal {
                        pose,
                        behavior_tree: String::new(),
                    };
                    let Some(accepted) = request_goal_with_recovery(
                        "NavigateToPose",
                        &self.nav_client,
                        goal,
                        map_nav_result,
                    )
                    .await
                    else {
                        return Err(GoalOutcomeStatus::Aborted);
                    };
                    let retry = make_retry_result(
                        "NavigateToPose",
                        Arc::clone(&self.nav_client),
                        map_nav_result,
                    );
                    let AcceptedActionGoal {
                        cancel_handle,
                        feedback,
                        status,
                        initial_result,
                        ..
                    } = accepted;
                    let feedback_stream = futures::stream::unfold(feedback, |mut fb| async move {
                        fb.recv()
                            .await
                            .map(|msg| (InnerGoalStreamEvent::Feedback(msg), fb))
                    });
                    let result_stream = futures::stream::once(async move {
                        let outcome = resolve_goal_outcome_with_status_fallback(
                            ResultFallbackConfig::default_for("NavigateToPose"),
                            initial_result,
                            status,
                            retry,
                            map_nav_status,
                        )
                        .await;
                        InnerGoalStreamEvent::Finished(outcome)
                    });
                    let events =
                        futures::stream::select(Box::pin(feedback_stream), Box::pin(result_stream));
                    Ok(RunningInnerGoal {
                        cancel_handle,
                        events: Box::pin(events),
                    })
                }
            }
        })
    }
}

pub fn is_safe_zone_newer(candidate: &SafeZoneId, current: &SafeZoneId) -> bool {
    if candidate.plan_id.destination_session.uuid != current.plan_id.destination_session.uuid {
        return true;
    }
    if candidate.plan_id.plan_version != current.plan_id.plan_version {
        return candidate.plan_id.plan_version > current.plan_id.plan_version;
    }
    candidate.safe_zone_version > current.safe_zone_version
}

pub fn should_preempt_goal(
    candidate_id: &SafeZoneId,
    candidate_action: &InnerNavigationAction,
    current_id: &SafeZoneId,
    current_action: &InnerNavigationAction,
) -> bool {
    is_safe_zone_newer(candidate_id, current_id)
        || (candidate_id == current_id
            && matches!(current_action, InnerNavigationAction::NavigateToPose)
            && !matches!(candidate_action, InnerNavigationAction::NavigateToPose))
}

fn target_to_pose_stamped(x: f64, y: f64, yaw: f64) -> PoseStamped {
    let quat = UnitQuaternion::from_euler_angles(0.0, 0.0, yaw);
    let [qx, qy, qz, qw] = quat.coords.into();
    PoseStamped {
        header: Header {
            stamp: RosTime { sec: 0, nanosec: 0 },
            frame_id: "map".to_string(),
        },
        pose: Pose {
            position: Point { x, y, z: 0.0 },
            orientation: Quaternion {
                x: qx,
                y: qy,
                z: qz,
                w: qw,
            },
        },
    }
}

#[derive(Clone, Debug)]
struct CoalescedCommands {
    /// `true` if any `InnerNavCommand::Cancel` appeared in the drained batch.
    cancelled: bool,
    /// Highest-priority `Dispatch` that arrived after the last `Cancel` (if any).
    dispatch: Option<InnerNavigationTarget>,
}

impl CoalescedCommands {
    fn from_first(first: InnerNavCommand, cmd_rx: &mut UnboundedReceiver<InnerNavCommand>) -> Self {
        let mut out = Self {
            cancelled: false,
            dispatch: None,
        };
        out.apply(first);
        while let Ok(next) = cmd_rx.try_recv() {
            out.apply(next);
        }
        out
    }

    fn apply(&mut self, cmd: InnerNavCommand) {
        match cmd {
            InnerNavCommand::Cancel => {
                self.cancelled = true;
                self.dispatch = None;
            }
            InnerNavCommand::Dispatch(target) => {
                let should_replace = match &self.dispatch {
                    None => true,
                    Some(cur) => should_preempt_goal(
                        &target.safe_zone_id,
                        &target.action,
                        &cur.safe_zone_id,
                        &cur.action,
                    ),
                };
                if should_replace {
                    self.dispatch = Some(target);
                }
            }
        }
    }
}

async fn cancel_handle_bounded(handle: &Arc<dyn NavActionStrategy>, context: &str) {
    if with_timeout(INNER_CANCEL_TIMEOUT, handle.cancel_and_wait())
        .await
        .is_none()
    {
        warn!(
            "Timed out after {:?} waiting for inner Nav2 cancellation ({})",
            INNER_CANCEL_TIMEOUT, context
        );
    }
}

/// Single serialized async actor per robot owning all inner Nav2 RPCs.
///
/// Guarantees:
/// - At most one inner RPC (`start_goal` or `cancel_and_wait`) is ever in flight.
/// - Cancelling an active or mid-request goal always cancels its exact goal handle
///   (with a bounded timeout) before starting any subsequent goal (no `cancel_all_goals()` race).
/// - Consecutive `NavigateToPose` goals preempt in-place inside Nav2's `bt_navigator`,
///   retaining the previous cancel handle as a fallback if the next `start_goal` fails;
///   switching between `NavigateToPose`, `DockRobot`, and `UndockRobot` cancels the
///   previous handle and awaits termination before dispatching the next goal.
pub async fn run_inner_nav_actor<B: InnerNavBackend>(
    backend: B,
    mut cmd_rx: UnboundedReceiver<InnerNavCommand>,
    event_tx: Sender<InnerNavEvent>,
) {
    let mut pending_dispatch: Option<InnerNavigationTarget> = None;
    let mut previous_nav_handle: Option<Arc<dyn NavActionStrategy>> = None;
    let mut cmd_closed = false;

    loop {
        let coalesced = match pending_dispatch.take() {
            Some(target) => {
                CoalescedCommands::from_first(InnerNavCommand::Dispatch(target), &mut cmd_rx)
            }
            None => {
                if cmd_closed {
                    break;
                }
                match cmd_rx.recv().await {
                    Some(c) => CoalescedCommands::from_first(c, &mut cmd_rx),
                    None => break,
                }
            }
        };

        let next_is_nav = matches!(
            coalesced.dispatch.as_ref().map(|t| &t.action),
            Some(InnerNavigationAction::NavigateToPose)
        );
        if coalesced.cancelled || !next_is_nav {
            if let Some(prev) = previous_nav_handle.take() {
                cancel_handle_bounded(&prev, "previous nav goal cancelled or switched action")
                    .await;
            }
        }

        let Some(target) = coalesced.dispatch else {
            continue;
        };

        // Phase 1: Request goal acceptance while watching for incoming Cancel/Dispatch.
        let mut interrupted: Option<CoalescedCommands> = None;
        let started = {
            let mut start_fut = backend.start_goal(&target).fuse();
            let result = loop {
                tokio::select! {
                    res = &mut start_fut => break Some(res),
                    maybe_cmd = cmd_rx.recv(), if !cmd_closed => {
                        match maybe_cmd {
                            Some(next_cmd) => {
                                let batch = CoalescedCommands::from_first(next_cmd, &mut cmd_rx);
                                let should_interrupt = batch.cancelled
                                    || batch.dispatch.as_ref().is_some_and(|next_target| {
                                        should_preempt_goal(
                                            &next_target.safe_zone_id,
                                            &next_target.action,
                                            &target.safe_zone_id,
                                            &target.action,
                                        )
                                    });
                                if should_interrupt {
                                    interrupted = Some(batch);
                                    break None;
                                }
                            }
                            None => cmd_closed = true,
                        }
                    }
                }
            };
            if result.is_none() {
                // Interrupted while start_goal was in flight: await acceptance (bounded) so we
                // can cancel the exact handle if Nav2 accepted it, preventing orphan goals.
                match with_timeout(INNER_CANCEL_TIMEOUT, start_fut).await {
                    Some(Ok(running)) => {
                        cancel_handle_bounded(&running.cancel_handle, "mid-request interrupt")
                            .await;
                    }
                    Some(Err(_)) => {}
                    None => {
                        warn!(
                            "Timed out after {:?} waiting for interrupted start_goal to resolve",
                            INNER_CANCEL_TIMEOUT
                        );
                    }
                }
                if let Some(prev) = previous_nav_handle.take() {
                    cancel_handle_bounded(&prev, "interrupted after in-place nav preemption").await;
                }
            }
            result
        };

        let mut running = match started {
            Some(Ok(running)) => {
                // New goal accepted by Nav2; any prior in-place NavigateToPose is now superseded.
                previous_nav_handle = None;
                running
            }
            Some(Err(status)) => {
                // New goal failed/rejected: cancel any prior in-place NavigateToPose handle so
                // the robot does not keep driving to a stale target.
                if let Some(prev) = previous_nav_handle.take() {
                    cancel_handle_bounded(&prev, "replacement NavigateToPose failed to start")
                        .await;
                }
                let _ = event_tx.send(InnerNavEvent::Finished {
                    target,
                    status,
                    requested_by_us: false,
                });
                continue;
            }
            None => {
                let _ = event_tx.send(InnerNavEvent::Finished {
                    target,
                    status: GoalOutcomeStatus::Cancelled,
                    requested_by_us: true,
                });
                pending_dispatch = interrupted.and_then(|b| b.dispatch);
                continue;
            }
        };

        // Phase 2: Stream feedback and await completion while watching for Cancel/Dispatch.
        loop {
            tokio::select! {
                maybe_ev = running.events.next() => {
                    match maybe_ev {
                        Some(InnerGoalStreamEvent::Feedback(fb)) => {
                            let _ = event_tx.send(InnerNavEvent::Feedback {
                                safe_zone_id: target.safe_zone_id.clone(),
                                feedback: fb,
                            });
                        }
                        Some(InnerGoalStreamEvent::Finished(status)) => {
                            if target.action.holds_pre_waypoint_progress() {
                                info!(
                                    "Inner actor received terminal outcome {:?} for {:?} (SafeZone {:?}).",
                                    status, target.action, target.safe_zone_id
                                );
                            }
                            let _ = event_tx.send(InnerNavEvent::Finished {
                                target,
                                status,
                                requested_by_us: false,
                            });
                            break;
                        }
                        None => {
                            let fallback = match target.action {
                                InnerNavigationAction::DockRobot { .. } => {
                                    GoalOutcomeStatus::DockingFailed {
                                        error_code: 0,
                                        msg: "DockRobot stream ended unexpectedly".to_string(),
                                    }
                                }
                                InnerNavigationAction::UndockRobot => {
                                    GoalOutcomeStatus::UndockingFailed {
                                        error_code: 0,
                                        msg: "UndockRobot stream ended unexpectedly".to_string(),
                                    }
                                }
                                InnerNavigationAction::NavigateToPose => GoalOutcomeStatus::Aborted,
                            };
                            let _ = event_tx.send(InnerNavEvent::Finished {
                                target,
                                status: fallback,
                                requested_by_us: false,
                            });
                            break;
                        }
                    }
                }
                maybe_cmd = cmd_rx.recv(), if !cmd_closed => {
                    match maybe_cmd {
                        Some(next_cmd) => {
                            let batch = CoalescedCommands::from_first(next_cmd, &mut cmd_rx);
                            if batch.cancelled {
                                cancel_handle_bounded(&running.cancel_handle, "external cancel")
                                    .await;
                                let _ = event_tx.send(InnerNavEvent::Finished {
                                    target,
                                    status: GoalOutcomeStatus::Cancelled,
                                    requested_by_us: true,
                                });
                                pending_dispatch = batch.dispatch;
                                break;
                            }
                            if let Some(next_target) = batch.dispatch {
                                if !should_preempt_goal(
                                    &next_target.safe_zone_id,
                                    &next_target.action,
                                    &target.safe_zone_id,
                                    &target.action,
                                ) {
                                    continue;
                                }
                                let both_nav = matches!(
                                    (&target.action, &next_target.action),
                                    (
                                        InnerNavigationAction::NavigateToPose,
                                        InnerNavigationAction::NavigateToPose
                                    )
                                );
                                if both_nav {
                                    previous_nav_handle = Some(Arc::clone(&running.cancel_handle));
                                } else {
                                    cancel_handle_bounded(
                                        &running.cancel_handle,
                                        "action-type preemption",
                                    )
                                    .await;
                                }
                                let _ = event_tx.send(InnerNavEvent::Finished {
                                    target,
                                    status: GoalOutcomeStatus::Cancelled,
                                    requested_by_us: true,
                                });
                                pending_dispatch = Some(next_target);
                                break;
                            }
                        }
                        None => cmd_closed = true,
                    }
                }
            }
        }
    }
}

#[derive(Default)]
pub struct InnerNavigationClientPlugin {}

impl Plugin for InnerNavigationClientPlugin {
    fn build(&self, app: &mut App) {
        app.add_event::<InnerNavigationTarget>()
            .add_event::<CancelInnerForAgent>()
            .add_observer(create_inner_navigation_client);
    }
}

fn create_inner_navigation_client(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
    executor_commands: Res<RclrsExecutorCommands>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let nav_action = format!("{}/inner/navigate_to_pose", agent_name);
    let dock_action = format!("{}/inner/dock_robot", agent_name);
    let undock_action = format!("{}/inner/undock_robot", agent_name);

    let backend = RosInnerNavBackend {
        nav_client: Arc::new(RosActionClient::<NavigateToPose>::new(&node, nav_action)),
        dock_client: Arc::new(RosActionClient::<DockRobot>::new(&node, dock_action)),
        undock_client: Arc::new(RosActionClient::<UndockRobot>::new(&node, undock_action)),
    };

    let (cmd_tx, cmd_rx) = unbounded_channel::<InnerNavCommand>();
    let (event_tx, event_rx) = unbounded::<InnerNavEvent>();

    let _ = executor_commands.run(run_inner_nav_actor(backend, cmd_rx, event_tx));

    commands
        .entity(e)
        .insert(InnerNavigationClient::from_channels(cmd_tx, event_rx));
}

/// Releases any pre-waypoint holds on `ProgressTracker`, publishes `MODE_IDLE`
/// progress if a publisher is present, fails the active session on `AgentNavState`,
/// and publishes a `PlanError` with `CODE_UNSPECIFIED_ERROR`.
fn handle_terminal_inner_failure(
    agent: Entity,
    safe_zone_id: &SafeZoneId,
    error_message: String,
    nav_state: &mut AgentNavState,
    error_pub: Option<&PlanErrorPublisher>,
    agent_comp: &Nav2Agent,
    tracker: Option<&mut ProgressTracker>,
    progress_pub: Option<&ProgressPublisher>,
    latest_progress: Option<&mut LatestProgress>,
    amcl_pose: Option<&AmclPose>,
    agent_pose: Option<&AgentPose>,
    latest_fb_pose: Option<&LatestInnerFeedbackPose>,
) {
    let current_sz_id = nav_state.current_safe_zone().map(|sz| sz.id.clone());

    if let Some(tracker) = tracker {
        tracker.force_release_holds();
        if tracker.plan_id.is_some() {
            if let (Some(progress_pub), Some(latest_progress)) = (progress_pub, latest_progress) {
                let fb_pose = latest_fb_pose.and_then(|p| p.0.as_ref());
                let current_pose = amcl_pose
                    .filter(|_| agent_comp.localized)
                    .map(|p| p.xy_yaw())
                    .or_else(|| fb_pose.map(|p| AgentPose(p.clone()).xy_yaw()))
                    .or_else(|| agent_pose.map(|p| p.xy_yaw()));
                let updated_prog =
                    tracker.compute_progress(current_pose, latest_progress.0.as_ref());
                let pose = amcl_pose
                    .filter(|_| agent_comp.localized)
                    .map(|p| PoseStamped {
                        header: p.0.header.clone(),
                        pose: p.0.pose.pose.clone(),
                    })
                    .or_else(|| fb_pose.cloned())
                    .or_else(|| agent_pose.map(|p| p.0.clone()))
                    .unwrap_or_default();
                let sz_id = current_sz_id.as_ref().or(Some(safe_zone_id));
                let mode = tracker.execution_mode(false);
                let progress_msg = build_progress_status(pose, mode, Some(&updated_prog), sz_id);
                let _ = progress_pub.publisher.publish(progress_msg.clone());
                latest_progress.0 = Some(progress_msg);
            }
        }
    }

    nav_state.fail_session(&safe_zone_id.plan_id.destination_session);

    if let Some(publisher) = error_pub {
        let plan_error = PlanError {
            error: RmfError {
                code: RmfError::CODE_UNSPECIFIED_ERROR,
                message: error_message.clone(),
                parameters: String::new(),
            },
            plan_id: safe_zone_id.plan_id.clone(),
        };
        if let Err(e) = publisher.publisher.publish(plan_error) {
            error!(
                "Failed to publish PlanError for agent {:?}: {:?}",
                agent.index(),
                e
            );
        } else {
            warn!(
                "[{:?}] {}; published PlanError (CODE_UNSPECIFIED_ERROR).",
                agent.index(),
                error_message
            );
        }
    }
}

/// Applies a single [`InnerNavEvent`] to an agent's unified [`AgentNavState`].
///
/// Returns `Some(retry_target)` when a `Succeeded` outcome arrived before target pose
/// satisfaction and should be re-dispatched, and `Some(pose)` when feedback updated
/// the agent's pose.
pub(crate) fn apply_inner_nav_event(
    agent: Entity,
    event: InnerNavEvent,
    nav_state: &mut AgentNavState,
    inner_client: &InnerNavigationClient,
    agent_comp: &Nav2Agent,
    error_pub: Option<&PlanErrorPublisher>,
    tracker: Option<&mut ProgressTracker>,
    progress_pub: Option<&ProgressPublisher>,
    latest_progress: Option<&mut LatestProgress>,
    amcl_pose: Option<&AmclPose>,
    agent_pose: Option<&AgentPose>,
    latest_fb_pose: Option<&mut LatestInnerFeedbackPose>,
) -> Option<PoseStamped> {
    match event {
        InnerNavEvent::Feedback {
            safe_zone_id,
            feedback,
        } => {
            if !nav_state.is_executing_safe_zone(&safe_zone_id) {
                return None;
            }
            let current_pose = feedback.current_pose.clone();
            if let Some(fb_pose) = latest_fb_pose {
                fb_pose.0 = Some(current_pose.clone());
            }
            if let Some(req) = nav_state.active_request() {
                if &safe_zone_id.plan_id.destination_session == req.session() {
                    req.send_feedback(feedback);
                }
            }
            Some(current_pose)
        }
        InnerNavEvent::Finished {
            target,
            status,
            requested_by_us,
        } => {
            if requested_by_us || !nav_state.is_executing_safe_zone(&target.safe_zone_id) {
                if !requested_by_us && target.action.holds_pre_waypoint_progress() {
                    warn!(
                        "[{:?}] Dropping InnerNavEvent::Finished ({:?}) for {:?} (SafeZone {:?}): not executing this safe zone (current_sz={:?}).",
                        agent_comp.name,
                        status,
                        target.action,
                        target.safe_zone_id,
                        nav_state.current_safe_zone().map(|sz| &sz.id)
                    );
                }
                return None;
            }
            if tracker.as_deref().is_some_and(|t| {
                t.plan_id.as_ref() == Some(&target.safe_zone_id.plan_id)
                    && t.active_action != target.action
            }) {
                if target.action.holds_pre_waypoint_progress() {
                    warn!(
                        "[{:?}] Dropping InnerNavEvent::Finished ({:?}) for {:?} (SafeZone {:?}): tracker active_action mismatch ({:?}).",
                        agent_comp.name,
                        status,
                        target.action,
                        target.safe_zone_id,
                        tracker.as_deref().map(|t| &t.active_action)
                    );
                }
                return None;
            }

            match status {
                GoalOutcomeStatus::Cancelled => {
                    handle_terminal_inner_failure(
                        agent,
                        &target.safe_zone_id,
                        format!(
                            "Inner navigation goal ({:?}) cancelled externally by Nav2 for agent {:?}",
                            target.action,
                            agent.index()
                        ),
                        nav_state,
                        error_pub,
                        agent_comp,
                        tracker,
                        progress_pub,
                        latest_progress,
                        amcl_pose,
                        agent_pose,
                        latest_fb_pose.as_deref(),
                    );
                }
                GoalOutcomeStatus::Succeeded => {
                    let session_inactive = nav_state
                        .is_session_inactive(&target.safe_zone_id.plan_id.destination_session);
                    let current_sz_id = nav_state.current_safe_zone().map(|sz| sz.id.clone());

                    if let Some(tracker) = tracker {
                        let matches_sz = current_sz_id
                            .as_ref()
                            .map(|id| id == &target.safe_zone_id)
                            .unwrap_or(true);
                        if matches_sz
                            && tracker.plan_id.as_ref() == Some(&target.safe_zone_id.plan_id)
                        {
                            if target.action.holds_pre_waypoint_progress() {
                                info!(
                                    "[{:?}] Inner action {:?} succeeded for SafeZone {:?}.",
                                    agent_comp.name, target.action, target.safe_zone_id
                                );
                                tracker.mark_action_completed();
                            }
                            let fb_pose = latest_fb_pose.as_deref().and_then(|p| p.0.as_ref());
                            let current_pose = amcl_pose
                                .filter(|_| agent_comp.localized)
                                .map(|p| p.xy_yaw())
                                .or_else(|| fb_pose.map(|p| AgentPose(p.clone()).xy_yaw()))
                                .or_else(|| agent_pose.map(|p| p.xy_yaw()));
                            if !tracker.is_target_pose_satisfied(current_pose) {
                                if session_inactive {
                                    return None;
                                }
                                if target.retry_count < MAX_TARGET_POSE_RETRIES {
                                    let mut retry_target = target;
                                    retry_target.retry_count += 1;
                                    warn!(
                                        "[{:?}] Nav2 reported goal succeeded before target pose was satisfied (current={:?}); retrying goal {:?} ({}/{}).",
                                        agent.index(),
                                        current_pose,
                                        retry_target.safe_zone_id,
                                        retry_target.retry_count,
                                        MAX_TARGET_POSE_RETRIES,
                                    );
                                    inner_client.dispatch(retry_target);
                                    return None;
                                }
                                warn!(
                                    "[{:?}] Nav2 target pose still unsatisfied after {} retries (current={:?}); accepting goal {:?}.",
                                    agent.index(),
                                    MAX_TARGET_POSE_RETRIES,
                                    current_pose,
                                    target.safe_zone_id,
                                );
                            }
                            let prev_progress =
                                latest_progress.as_deref().and_then(|lp| lp.0.as_ref());
                            if let Some(reached_prog) = tracker.mark_target_reached(prev_progress) {
                                if let (Some(progress_pub), Some(latest_progress)) =
                                    (progress_pub, latest_progress)
                                {
                                    let pose = amcl_pose
                                        .filter(|_| agent_comp.localized)
                                        .map(|p| PoseStamped {
                                            header: p.0.header.clone(),
                                            pose: p.0.pose.pose.clone(),
                                        })
                                        .or_else(|| fb_pose.cloned())
                                        .or_else(|| agent_pose.map(|p| p.0.clone()))
                                        .unwrap_or_default();
                                    let sz_id =
                                        current_sz_id.as_ref().or(Some(&target.safe_zone_id));
                                    let mode = tracker.execution_mode(true);
                                    let progress_msg = build_progress_status(
                                        pose,
                                        mode,
                                        Some(&reached_prog),
                                        sz_id,
                                    );
                                    if latest_progress.0.as_ref() != Some(&progress_msg) {
                                        let _ =
                                            progress_pub.publisher.publish(progress_msg.clone());
                                        latest_progress.0 = Some(progress_msg);
                                    }
                                }
                            }
                        }
                    }

                    nav_state.mark_inner_goal_completed(&target.safe_zone_id);
                }
                GoalOutcomeStatus::DockingFailed { error_code, msg }
                | GoalOutcomeStatus::UndockingFailed { error_code, msg } => {
                    handle_terminal_inner_failure(
                        agent,
                        &target.safe_zone_id,
                        format!(
                            "Docking/undocking action failed for agent {:?} (code={}): {}",
                            agent.index(),
                            error_code,
                            msg
                        ),
                        nav_state,
                        error_pub,
                        agent_comp,
                        tracker,
                        progress_pub,
                        latest_progress,
                        amcl_pose,
                        agent_pose,
                        latest_fb_pose.as_deref(),
                    );
                }
                GoalOutcomeStatus::Aborted => {
                    if let Some(publisher) = error_pub {
                        let plan_error = PlanError {
                            error: RmfError {
                                code: PlanError::CODE_PATH_BLOCKED,
                                message: format!(
                                    "Nav2 goal aborted for agent {:?}: path blocked within safe zone",
                                    agent.index()
                                ),
                                parameters: String::new(),
                            },
                            plan_id: target.safe_zone_id.plan_id.clone(),
                        };
                        if let Err(e) = publisher.publisher.publish(plan_error) {
                            error!(
                                "Failed to publish PlanError for agent {:?}: {:?}",
                                agent.index(),
                                e
                            );
                        } else {
                            warn!(
                                "[{:?}] Goal aborted by Nav2! Published PlanError CODE_PATH_BLOCKED to ~/plan/error.",
                                agent.index()
                            );
                        }
                    }
                }
            }
            None
        }
    }
}

/// Crossflow tick step: drains feedback and terminal outcomes emitted by each agent's
/// serialized inner-navigation actor and applies them synchronously to `AgentNavState`.
pub(crate) fn process_inner_nav_events_service(
    _: Blocking<()>,
    mut commands: Commands,
    mut agents: Query<(
        Entity,
        &Nav2Agent,
        &InnerNavigationClient,
        &mut AgentNavState,
        Option<&PlanErrorPublisher>,
        Option<&mut ProgressTracker>,
        Option<&ProgressPublisher>,
        Option<&mut LatestProgress>,
        Option<&AmclPose>,
        Option<&AgentPose>,
        Option<&mut LatestInnerFeedbackPose>,
    )>,
) {
    for (
        entity,
        agent_comp,
        inner_client,
        mut nav_state,
        error_pub,
        mut tracker,
        progress_pub,
        mut latest_progress,
        amcl_pose,
        agent_pose,
        mut latest_fb_pose,
    ) in agents.iter_mut()
    {
        while let Some(event) = inner_client.try_recv_event() {
            if let Some(pose) = apply_inner_nav_event(
                entity,
                event,
                &mut nav_state,
                inner_client,
                agent_comp,
                error_pub,
                tracker.as_deref_mut(),
                progress_pub,
                latest_progress.as_deref_mut(),
                amcl_pose,
                agent_pose,
                latest_fb_pose.as_deref_mut(),
            ) {
                commands.entity(entity).insert(AgentPose(pose.clone()));
                if latest_fb_pose.is_none() {
                    commands
                        .entity(entity)
                        .insert(LatestInnerFeedbackPose(Some(pose)));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        navigation_server::{NavigationActionUpdate, NavigationRequest},
        safe_zone::{seq_to_stamp, PendingNavigationTarget},
        state::{ActiveNavRequest, AgentNavPhase},
    };
    use ros_env::{nav2_msgs::msg::Costmap, rmf_prototype_msgs::msg::SafeZone};
    use std::sync::{
        atomic::{AtomicUsize, Ordering},
        Mutex,
    };
    use tokio::sync::{mpsc, oneshot};

    fn safe_zone_id(session: u8, plan_version: u64, safe_zone_version: u64) -> SafeZoneId {
        let mut id = SafeZoneId::default();
        id.plan_id.destination_session.uuid[0] = session;
        id.plan_id.plan_version = plan_version;
        id.safe_zone_version = safe_zone_version;
        id
    }

    fn make_executing_nav_state(
        sz_id: &SafeZoneId,
    ) -> (
        AgentNavState,
        mpsc::UnboundedReceiver<NavigationActionUpdate>,
    ) {
        let mut req = NavigationRequest::new(Entity::PLACEHOLDER, PoseStamped::default());
        req.plan_id = sz_id.plan_id.clone();
        let (fb_tx, fb_rx) = mpsc::unbounded_channel::<NavigationActionUpdate>();
        let (_cancel_tx, cancel_rx) = mpsc::unbounded_channel();

        let mut state = AgentNavState::default();
        state.accept_new_request(ActiveNavRequest::new(req, fb_tx, cancel_rx));

        let mut sz = SafeZone::default();
        sz.id = sz_id.clone();
        let mut cm = Costmap::default();
        cm.header.stamp = seq_to_stamp(1);
        let pending = PendingNavigationTarget {
            required_seq: 1,
            target: InnerNavigationTarget::new(Entity::PLACEHOLDER, sz_id.clone(), 5.0, 5.0, 0.0),
            target_xy_yaw: (5.0, 5.0, 0.0),
            costmap: cm,
            last_published: std::time::Instant::now(),
        };
        state.queue_safe_zone_target(sz, pending);
        state.handshake.acked_seq = 1;
        assert!(state.try_promote_pending_target().is_some());
        (state, fb_rx)
    }

    fn make_test_client() -> (
        InnerNavigationClient,
        UnboundedReceiver<InnerNavCommand>,
        Sender<InnerNavEvent>,
    ) {
        let (cmd_tx, cmd_rx) = unbounded_channel();
        let (event_tx, event_rx) = unbounded();
        (
            InnerNavigationClient::from_channels(cmd_tx, event_rx),
            cmd_rx,
            event_tx,
        )
    }

    #[test]
    fn newer_safe_zone_detection_orders_sessions_plans_and_versions() {
        let sz_v1 = safe_zone_id(1, 2, 3);
        let sz_v2 = safe_zone_id(1, 2, 4);
        let sz_next_plan = safe_zone_id(1, 3, 0);
        let sz_new_session = safe_zone_id(2, 0, 0);

        assert!(is_safe_zone_newer(&sz_v2, &sz_v1));
        assert!(!is_safe_zone_newer(&sz_v1, &sz_v2));
        assert!(is_safe_zone_newer(&sz_next_plan, &sz_v2));
        assert!(is_safe_zone_newer(&sz_new_session, &sz_next_plan));
    }

    #[test]
    fn preemption_triggers_on_action_upgrade_for_same_safe_zone() {
        let sz = safe_zone_id(1, 2, 3);
        let nav = InnerNavigationAction::NavigateToPose;
        let dock = InnerNavigationAction::DockRobot {
            navigate_to_staging_pose: false,
        };
        let undock = InnerNavigationAction::UndockRobot;

        assert!(!should_preempt_goal(&sz, &nav, &sz, &nav));
        assert!(!should_preempt_goal(&sz, &dock, &sz, &dock));
        assert!(!should_preempt_goal(&sz, &undock, &sz, &undock));

        assert!(should_preempt_goal(&sz, &dock, &sz, &nav));
        assert!(should_preempt_goal(&sz, &undock, &sz, &nav));

        assert!(!should_preempt_goal(&sz, &nav, &sz, &dock));
        assert!(!should_preempt_goal(&sz, &nav, &sz, &undock));

        let newer_sz = safe_zone_id(1, 2, 4);
        assert!(should_preempt_goal(&newer_sz, &nav, &sz, &dock));
    }

    #[test]
    fn unsolicited_inner_cancel_on_navigate_dock_and_undock_fails_session_and_releases_holds() {
        for action in [
            InnerNavigationAction::NavigateToPose,
            InnerNavigationAction::DockRobot {
                navigate_to_staging_pose: false,
            },
            InnerNavigationAction::UndockRobot,
        ] {
            let sz_id = safe_zone_id(7, 1, 1);
            let (mut nav_state, mut fb_rx) = make_executing_nav_state(&sz_id);
            let (client, _cmd_rx, _ev_tx) = make_test_client();
            let agent_comp = Nav2Agent::new("robot0".to_string());

            let mut tracker = ProgressTracker::default();
            tracker.plan_id = Some(sz_id.plan_id.clone());
            tracker.active_action = action.clone();

            let event = InnerNavEvent::Finished {
                target: InnerNavigationTarget::with_action(
                    Entity::PLACEHOLDER,
                    sz_id.clone(),
                    5.0,
                    5.0,
                    0.0,
                    action,
                ),
                status: GoalOutcomeStatus::Cancelled,
                requested_by_us: false,
            };

            apply_inner_nav_event(
                Entity::PLACEHOLDER,
                event,
                &mut nav_state,
                &client,
                &agent_comp,
                None,
                Some(&mut tracker),
                None,
                None,
                None,
                None,
                None,
            );

            assert!(matches!(nav_state.phase, AgentNavPhase::Idle));
            assert!(nav_state.is_session_inactive(&sz_id.plan_id.destination_session));
            assert!(matches!(
                fb_rx.try_recv(),
                Ok(NavigationActionUpdate::Cancelled)
            ));
            assert!(!tracker.is_holding_at_pre_waypoint());
        }
    }

    #[test]
    fn requested_by_us_cancel_and_stale_safe_zone_outcomes_are_ignored() {
        let sz_id = safe_zone_id(12, 1, 2);
        let (mut nav_state, mut fb_rx) = make_executing_nav_state(&sz_id);
        let (client, _cmd_rx, _ev_tx) = make_test_client();
        let agent_comp = Nav2Agent::new("robot0".to_string());
        let mut tracker = ProgressTracker::default();

        // 1. Cancellation requested by us for the active SafeZone is ignored (no double-fail).
        apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Finished {
                target: InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    sz_id.clone(),
                    5.0,
                    5.0,
                    0.0,
                ),
                status: GoalOutcomeStatus::Cancelled,
                requested_by_us: true,
            },
            &mut nav_state,
            &client,
            &agent_comp,
            None,
            Some(&mut tracker),
            None,
            None,
            None,
            None,
            None,
        );
        assert!(matches!(nav_state.phase, AgentNavPhase::Executing { .. }));
        assert!(fb_rx.try_recv().is_err());

        // 2. Stale Abort or DockingFailed from an older SafeZoneId is ignored.
        let older_sz = safe_zone_id(12, 1, 1);
        for status in [
            GoalOutcomeStatus::Aborted,
            GoalOutcomeStatus::DockingFailed {
                error_code: 901,
                msg: "stale".to_string(),
            },
        ] {
            apply_inner_nav_event(
                Entity::PLACEHOLDER,
                InnerNavEvent::Finished {
                    target: InnerNavigationTarget::new(
                        Entity::PLACEHOLDER,
                        older_sz.clone(),
                        5.0,
                        5.0,
                        0.0,
                    ),
                    status,
                    requested_by_us: false,
                },
                &mut nav_state,
                &client,
                &agent_comp,
                None,
                Some(&mut tracker),
                None,
                None,
                None,
                None,
                None,
            );
        }
        assert!(matches!(nav_state.phase, AgentNavPhase::Executing { .. }));
        assert!(fb_rx.try_recv().is_err());
    }

    #[test]
    fn docking_and_undocking_failure_releases_holds_and_fails_session() {
        for (action, status) in [
            (
                InnerNavigationAction::DockRobot {
                    navigate_to_staging_pose: true,
                },
                GoalOutcomeStatus::DockingFailed {
                    error_code: 901,
                    msg: "dock failed".to_string(),
                },
            ),
            (
                InnerNavigationAction::UndockRobot,
                GoalOutcomeStatus::UndockingFailed {
                    error_code: 902,
                    msg: "undock failed".to_string(),
                },
            ),
        ] {
            let sz_id = safe_zone_id(9, 1, 1);
            let (mut nav_state, mut fb_rx) = make_executing_nav_state(&sz_id);
            let (client, _cmd_rx, _ev_tx) = make_test_client();
            let agent_comp = Nav2Agent::new("robot0".to_string());

            let mut tracker = ProgressTracker::default();
            tracker.plan_id = Some(sz_id.plan_id.clone());
            tracker.active_action = action.clone();

            apply_inner_nav_event(
                Entity::PLACEHOLDER,
                InnerNavEvent::Finished {
                    target: InnerNavigationTarget::with_action(
                        Entity::PLACEHOLDER,
                        sz_id,
                        5.0,
                        5.0,
                        0.0,
                        action,
                    ),
                    status,
                    requested_by_us: false,
                },
                &mut nav_state,
                &client,
                &agent_comp,
                None,
                Some(&mut tracker),
                None,
                None,
                None,
                None,
                None,
            );

            assert!(matches!(nav_state.phase, AgentNavPhase::Idle));
            assert!(matches!(
                fb_rx.try_recv(),
                Ok(NavigationActionUpdate::Cancelled)
            ));
            assert!(!tracker.is_holding_at_pre_waypoint());
        }
    }

    #[test]
    fn current_navigate_abort_keeps_executing_waiting_for_replan() {
        let sz_id = safe_zone_id(10, 1, 1);
        let (mut nav_state, mut fb_rx) = make_executing_nav_state(&sz_id);
        let (client, _cmd_rx, _ev_tx) = make_test_client();
        let agent_comp = Nav2Agent::new("robot0".to_string());

        apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Finished {
                target: InnerNavigationTarget::new(Entity::PLACEHOLDER, sz_id, 5.0, 5.0, 0.0),
                status: GoalOutcomeStatus::Aborted,
                requested_by_us: false,
            },
            &mut nav_state,
            &client,
            &agent_comp,
            None,
            None,
            None,
            None,
            None,
            None,
            None,
        );

        assert!(matches!(
            nav_state.phase,
            AgentNavPhase::Executing {
                inner_goal_completed: false,
                ..
            }
        ));
        assert!(fb_rx.try_recv().is_err());
    }

    #[test]
    fn pose_unsatisfied_retries_until_exhausted_and_skips_when_session_inactive() {
        // 1. Active session retries 0 -> 1 -> 2 -> 3, then marks completed at retry 3.
        let sz_id = safe_zone_id(14, 1, 1);
        let (mut nav_state, _fb_rx) = make_executing_nav_state(&sz_id);
        let (client, mut cmd_rx, _ev_tx) = make_test_client();
        let agent_comp = Nav2Agent::new("robot0".to_string());

        let mut tracker = ProgressTracker::default();
        tracker.plan_id = Some(sz_id.plan_id.clone());
        tracker.target_xy = (5.0, 5.0);
        tracker.target_tolerance = 0.25;
        let far_pose = AgentPose(PoseStamped::default());

        for retry in 0..MAX_TARGET_POSE_RETRIES {
            let mut target =
                InnerNavigationTarget::new(Entity::PLACEHOLDER, sz_id.clone(), 5.0, 5.0, 0.0);
            target.retry_count = retry;
            apply_inner_nav_event(
                Entity::PLACEHOLDER,
                InnerNavEvent::Finished {
                    target,
                    status: GoalOutcomeStatus::Succeeded,
                    requested_by_us: false,
                },
                &mut nav_state,
                &client,
                &agent_comp,
                None,
                Some(&mut tracker),
                None,
                None,
                None,
                Some(&far_pose),
                None,
            );

            match cmd_rx.try_recv() {
                Ok(InnerNavCommand::Dispatch(requeued)) => {
                    assert_eq!(requeued.retry_count, retry + 1);
                }
                other => panic!("expected retry Dispatch, got {other:?}"),
            }
            assert!(!nav_state.is_ready_to_complete());
        }

        let mut final_target =
            InnerNavigationTarget::new(Entity::PLACEHOLDER, sz_id.clone(), 5.0, 5.0, 0.0);
        final_target.retry_count = MAX_TARGET_POSE_RETRIES;
        apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Finished {
                target: final_target,
                status: GoalOutcomeStatus::Succeeded,
                requested_by_us: false,
            },
            &mut nav_state,
            &client,
            &agent_comp,
            None,
            Some(&mut tracker),
            None,
            None,
            None,
            Some(&far_pose),
            None,
        );
        assert!(cmd_rx.try_recv().is_err());
        assert!(nav_state.is_ready_to_complete());

        // 2. Inactive session skips retry completely.
        let sz2 = safe_zone_id(15, 1, 1);
        let (mut nav_state2, _fb_rx2) = make_executing_nav_state(&sz2);
        nav_state2.record_inactive_session(&sz2.plan_id.destination_session);
        let (client2, mut cmd_rx2, _ev_tx2) = make_test_client();
        let mut tracker2 = ProgressTracker::default();
        tracker2.plan_id = Some(sz2.plan_id.clone());
        tracker2.target_xy = (5.0, 5.0);
        tracker2.target_tolerance = 0.25;

        apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Finished {
                target: InnerNavigationTarget::new(Entity::PLACEHOLDER, sz2, 5.0, 5.0, 0.0),
                status: GoalOutcomeStatus::Succeeded,
                requested_by_us: false,
            },
            &mut nav_state2,
            &client2,
            &agent_comp,
            None,
            Some(&mut tracker2),
            None,
            None,
            None,
            Some(&far_pose),
            None,
        );
        assert!(cmd_rx2.try_recv().is_err());
    }

    #[test]
    fn feedback_event_drops_wrong_safe_zone_and_forwards_matching_session() {
        let sz_id = safe_zone_id(1, 1, 1);
        let (mut nav_state, mut fb_rx) = make_executing_nav_state(&sz_id);
        let (client, _cmd_rx, _ev_tx) = make_test_client();
        let agent_comp = Nav2Agent::new("robot0".to_string());
        let mut latest_fb = LatestInnerFeedbackPose::default();

        // Wrong session feedback is dropped.
        let wrong_sz = safe_zone_id(2, 1, 1);
        let mut wrong_fb = NavigateToPose_Feedback::default();
        wrong_fb.current_pose.pose.position.x = 1.0;
        let pose_out = apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Feedback {
                safe_zone_id: wrong_sz,
                feedback: wrong_fb,
            },
            &mut nav_state,
            &client,
            &agent_comp,
            None,
            None,
            None,
            None,
            None,
            None,
            Some(&mut latest_fb),
        );
        assert!(pose_out.is_none());
        assert!(fb_rx.try_recv().is_err());
        assert!(latest_fb.0.is_none());

        // Matching SafeZone feedback is forwarded and updates pose.
        let mut good_fb = NavigateToPose_Feedback::default();
        good_fb.current_pose.pose.position.x = 2.5;
        let pose_out = apply_inner_nav_event(
            Entity::PLACEHOLDER,
            InnerNavEvent::Feedback {
                safe_zone_id: sz_id,
                feedback: good_fb,
            },
            &mut nav_state,
            &client,
            &agent_comp,
            None,
            None,
            None,
            None,
            None,
            None,
            Some(&mut latest_fb),
        );
        assert!((pose_out.unwrap().pose.position.x - 2.5).abs() < 1e-6);
        assert!(matches!(
            fb_rx.try_recv(),
            Ok(NavigationActionUpdate::Feedback(_))
        ));
    }

    // --- Serialized Per-Agent Actor Async Tests ---

    struct CountingCancelStrategy {
        cancels: Arc<AtomicUsize>,
        label: &'static str,
        log: Arc<Mutex<Vec<String>>>,
    }

    impl NavActionStrategy for CountingCancelStrategy {
        fn cancel_and_wait<'a>(&'a self) -> Pin<Box<dyn Future<Output = bool> + Send + 'a>> {
            let cancels = Arc::clone(&self.cancels);
            let log = Arc::clone(&self.log);
            let label = self.label;
            Box::pin(async move {
                cancels.fetch_add(1, Ordering::SeqCst);
                log.lock().unwrap().push(format!("cancel:{label}"));
                true
            })
        }
    }

    type MockGoalScript = Box<
        dyn Fn(
                &InnerNavigationTarget,
            )
                -> Pin<Box<dyn Future<Output = Result<RunningInnerGoal, GoalOutcomeStatus>> + Send>>
            + Send
            + Sync,
    >;

    struct ScriptedBackend {
        script: MockGoalScript,
    }

    impl InnerNavBackend for ScriptedBackend {
        fn start_goal<'a>(
            &'a self,
            target: &'a InnerNavigationTarget,
        ) -> Pin<Box<dyn Future<Output = Result<RunningInnerGoal, GoalOutcomeStatus>> + Send + 'a>>
        {
            (self.script)(target)
        }
    }

    #[test]
    fn actor_cancels_exact_handle_mid_request_before_starting_stage2() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();

        rt.block_on(async {
            let log = Arc::new(Mutex::new(Vec::<String>::new()));
            let cancels = Arc::new(AtomicUsize::new(0));
            let (stage1_gate_tx, stage1_gate_rx) = oneshot::channel::<()>();
            let stage1_gate_rx = Arc::new(Mutex::new(Some(stage1_gate_rx)));

            let log_c = Arc::clone(&log);
            let cancels_c = Arc::clone(&cancels);
            let backend = ScriptedBackend {
                script: Box::new(move |target| {
                    let session = target.safe_zone_id.plan_id.destination_session.uuid[0];
                    let log = Arc::clone(&log_c);
                    let cancels = Arc::clone(&cancels_c);
                    let gate = Arc::clone(&stage1_gate_rx);
                    Box::pin(async move {
                        if session == 1 {
                            log.lock().unwrap().push("start:s1".to_string());
                            let rx = gate.lock().unwrap().take();
                            if let Some(rx) = rx {
                                let _ = rx.await;
                            }
                            Ok(RunningInnerGoal {
                                cancel_handle: Arc::new(CountingCancelStrategy {
                                    cancels,
                                    label: "s1",
                                    log,
                                }),
                                events: Box::pin(futures::stream::pending()),
                            })
                        } else {
                            log.lock().unwrap().push("start:s2".to_string());
                            Ok(RunningInnerGoal {
                                cancel_handle: Arc::new(CountingCancelStrategy {
                                    cancels,
                                    label: "s2",
                                    log,
                                }),
                                events: Box::pin(futures::stream::once(async {
                                    InnerGoalStreamEvent::Finished(GoalOutcomeStatus::Succeeded)
                                })),
                            })
                        }
                    })
                }),
            };

            let (cmd_tx, cmd_rx) = unbounded_channel();
            let (event_tx, event_rx) = unbounded();
            let actor = tokio::spawn(run_inner_nav_actor(backend, cmd_rx, event_tx));

            // 1. Dispatch Stage 1 (blocks mid-request_goal).
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 1),
                    5.0,
                    5.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;

            // 2. Immediately send Cancel followed by Stage 2 while Stage 1 is still mid-request,
            //    and yield so the actor deterministically observes the interrupt before release.
            cmd_tx.send(InnerNavCommand::Cancel).unwrap();
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(2, 0, 1),
                    9.0,
                    3.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;

            // 3. Release Stage 1's request_goal; actor must cancel Stage 1's exact handle FIRST,
            //    then start Stage 2 and let Stage 2 succeed without ever cancelling Stage 2!
            let _ = stage1_gate_tx.send(());
            drop(cmd_tx);
            actor.await.unwrap();

            assert_eq!(cancels.load(Ordering::SeqCst), 1);
            assert_eq!(
                *log.lock().unwrap(),
                vec!["start:s1", "cancel:s1", "start:s2"]
            );

            let events: Vec<InnerNavEvent> = event_rx.try_iter().collect();
            assert_eq!(events.len(), 2);
            match &events[0] {
                InnerNavEvent::Finished {
                    target,
                    status,
                    requested_by_us,
                } => {
                    assert_eq!(target.safe_zone_id.plan_id.destination_session.uuid[0], 1);
                    assert_eq!(*status, GoalOutcomeStatus::Cancelled);
                    assert!(*requested_by_us);
                }
                _ => panic!("expected Stage 1 Cancelled"),
            }
            match &events[1] {
                InnerNavEvent::Finished {
                    target,
                    status,
                    requested_by_us,
                } => {
                    assert_eq!(target.safe_zone_id.plan_id.destination_session.uuid[0], 2);
                    assert_eq!(*status, GoalOutcomeStatus::Succeeded);
                    assert!(!*requested_by_us);
                }
                _ => panic!("expected Stage 2 Succeeded"),
            }
        });
    }

    #[test]
    fn actor_distinguishes_unsolicited_inner_cancel_from_our_cancel_and_serializes_dock_switch() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();

        rt.block_on(async {
            let log = Arc::new(Mutex::new(Vec::<String>::new()));
            let cancels = Arc::new(AtomicUsize::new(0));
            let log_c = Arc::clone(&log);
            let cancels_c = Arc::clone(&cancels);

            let backend = ScriptedBackend {
                script: Box::new(move |target| {
                    let action = target.action.clone();
                    let szv = target.safe_zone_id.safe_zone_version;
                    let log = Arc::clone(&log_c);
                    let cancels = Arc::clone(&cancels_c);
                    Box::pin(async move {
                        match action {
                            InnerNavigationAction::NavigateToPose if szv == 1 => {
                                log.lock().unwrap().push("start:nav1".to_string());
                                Ok(RunningInnerGoal {
                                    cancel_handle: Arc::new(CountingCancelStrategy {
                                        cancels,
                                        label: "nav1",
                                        log,
                                    }),
                                    events: Box::pin(futures::stream::pending()),
                                })
                            }
                            InnerNavigationAction::DockRobot { .. } => {
                                log.lock().unwrap().push("start:dock".to_string());
                                // Unsolicited inner Nav2 cancellation on dock!
                                Ok(RunningInnerGoal {
                                    cancel_handle: Arc::new(CountingCancelStrategy {
                                        cancels,
                                        label: "dock",
                                        log,
                                    }),
                                    events: Box::pin(futures::stream::once(async {
                                        InnerGoalStreamEvent::Finished(GoalOutcomeStatus::Cancelled)
                                    })),
                                })
                            }
                            _ => Err(GoalOutcomeStatus::Aborted),
                        }
                    })
                }),
            };

            let (cmd_tx, cmd_rx) = unbounded_channel();
            let (event_tx, event_rx) = unbounded();
            let actor = tokio::spawn(run_inner_nav_actor(backend, cmd_rx, event_tx));

            // 1. Start NavigateToPose on sz v1.
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 1),
                    2.0,
                    2.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;

            // 2. Upgrade to DockRobot on same SafeZoneId -> must cancel nav1 BEFORE starting dock.
            cmd_tx
                .send(InnerNavCommand::Dispatch(
                    InnerNavigationTarget::with_action(
                        Entity::PLACEHOLDER,
                        safe_zone_id(1, 0, 1),
                        2.0,
                        2.0,
                        0.0,
                        InnerNavigationAction::DockRobot {
                            navigate_to_staging_pose: false,
                        },
                    ),
                ))
                .unwrap();

            drop(cmd_tx);
            actor.await.unwrap();

            assert_eq!(
                *log.lock().unwrap(),
                vec!["start:nav1", "cancel:nav1", "start:dock"]
            );

            let events: Vec<InnerNavEvent> = event_rx.try_iter().collect();
            assert_eq!(events.len(), 2);
            // First: nav1 cancelled BY US during action switch.
            assert!(matches!(
                events[0],
                InnerNavEvent::Finished {
                    status: GoalOutcomeStatus::Cancelled,
                    requested_by_us: true,
                    ..
                }
            ));
            // Second: dock cancelled BY INNER NAV2 (unsolicited -> requested_by_us: false).
            assert!(matches!(
                events[1],
                InnerNavEvent::Finished {
                    status: GoalOutcomeStatus::Cancelled,
                    requested_by_us: false,
                    ..
                }
            ));
        });
    }

    #[test]
    fn actor_sticky_cancel_coalescing_and_in_place_preemption_failure_fallback() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();

        rt.block_on(async {
            let log = Arc::new(Mutex::new(Vec::<String>::new()));
            let cancels = Arc::new(AtomicUsize::new(0));
            let log_c = Arc::clone(&log);
            let cancels_c = Arc::clone(&cancels);

            let backend = ScriptedBackend {
                script: Box::new(move |target| {
                    let szv = target.safe_zone_id.safe_zone_version;
                    let log = Arc::clone(&log_c);
                    let cancels = Arc::clone(&cancels_c);
                    Box::pin(async move {
                        if szv == 1 {
                            log.lock().unwrap().push("start:nav1".to_string());
                            Ok(RunningInnerGoal {
                                cancel_handle: Arc::new(CountingCancelStrategy {
                                    cancels,
                                    label: "nav1",
                                    log,
                                }),
                                events: Box::pin(futures::stream::pending()),
                            })
                        } else if szv == 2 {
                            log.lock().unwrap().push("fail:nav2".to_string());
                            Err(GoalOutcomeStatus::Aborted)
                        } else {
                            log.lock().unwrap().push("start:nav3".to_string());
                            Ok(RunningInnerGoal {
                                cancel_handle: Arc::new(CountingCancelStrategy {
                                    cancels,
                                    label: "nav3",
                                    log,
                                }),
                                events: Box::pin(futures::stream::pending()),
                            })
                        }
                    })
                }),
            };

            let (cmd_tx, cmd_rx) = unbounded_channel();
            let (event_tx, event_rx) = unbounded();
            let actor = tokio::spawn(run_inner_nav_actor(backend, cmd_rx, event_tx));

            // 1. Start nav1 (szv=1).
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 1),
                    1.0,
                    0.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;

            // 2. Preempt in-place with nav2 (szv=2) which FAILS to start -> must cancel nav1!
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 2),
                    2.0,
                    0.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;
            tokio::task::yield_now().await;

            // 3. Start nav3 (szv=3), then send [Cancel, Dispatch(same szv=3)] in one batch.
            //    Sticky Cancel must still cancel nav3 even though Dispatch has same SafeZoneId!
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 3),
                    3.0,
                    0.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;
            cmd_tx.send(InnerNavCommand::Cancel).unwrap();
            cmd_tx
                .send(InnerNavCommand::Dispatch(InnerNavigationTarget::new(
                    Entity::PLACEHOLDER,
                    safe_zone_id(1, 0, 3),
                    3.0,
                    0.0,
                    0.0,
                )))
                .unwrap();
            tokio::task::yield_now().await;
            // Final standalone Cancel so nav3's re-dispatched pending stream terminates cleanly.
            cmd_tx.send(InnerNavCommand::Cancel).unwrap();
            tokio::task::yield_now().await;
            drop(cmd_tx);
            actor.await.unwrap();

            assert_eq!(
                *log.lock().unwrap(),
                vec![
                    "start:nav1",
                    "fail:nav2",
                    "cancel:nav1",
                    "start:nav3",
                    "cancel:nav3",
                    "start:nav3",
                    "cancel:nav3",
                ]
            );
            assert_eq!(cancels.load(Ordering::SeqCst), 3);
            let events: Vec<InnerNavEvent> = event_rx.try_iter().collect();
            assert!(events.iter().any(|e| matches!(
                e,
                InnerNavEvent::Finished {
                    status: GoalOutcomeStatus::Aborted,
                    requested_by_us: false,
                    ..
                }
            )));
        });
    }

    fn make_goal_status(code: GoalStatusCode) -> GoalStatus {
        GoalStatus {
            code,
            goal_id: GoalUuid::default(),
            stamp: RosTime { sec: 0, nanosec: 0 },
        }
    }

    fn make_test_fallback_config(retry_ms: u64, fallback_ms: u64) -> ResultFallbackConfig {
        ResultFallbackConfig {
            action_label: "DockRobot",
            retry_delay: Duration::from_millis(retry_ms),
            fallback_delay: Duration::from_millis(fallback_ms),
        }
    }

    #[test]
    fn result_fallback_returns_initial_result_immediately_without_retry() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (_tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let retried = Arc::new(AtomicUsize::new(0));
            let retried_clone = Arc::clone(&retried);

            let outcome = resolve_goal_outcome_with_status_fallback(
                make_test_fallback_config(50, 50),
                async { GoalOutcomeStatus::Succeeded },
                &mut rx,
                move |_| {
                    retried_clone.fetch_add(1, Ordering::SeqCst);
                    None
                },
                |_| GoalOutcomeStatus::Aborted,
            )
            .await;

            assert_eq!(outcome, GoalOutcomeStatus::Succeeded);
            assert_eq!(retried.load(Ordering::SeqCst), 0);
        });
    }

    #[test]
    fn result_fallback_waits_for_initial_result_within_grace_after_terminal_status() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let (res_tx, res_rx) = oneshot::channel::<GoalOutcomeStatus>();
            let retried = Arc::new(AtomicUsize::new(0));
            let retried_clone = Arc::clone(&retried);

            let handle = tokio::spawn(async move {
                resolve_goal_outcome_with_status_fallback(
                    make_test_fallback_config(200, 200),
                    async move { res_rx.await.unwrap() },
                    &mut rx,
                    move |_| {
                        retried_clone.fetch_add(1, Ordering::SeqCst);
                        None
                    },
                    |_| GoalOutcomeStatus::Aborted,
                )
                .await
            });

            tx.send(make_goal_status(GoalStatusCode::Succeeded))
                .unwrap();
            tokio::task::yield_now().await;
            tokio::task::yield_now().await;
            let expected = GoalOutcomeStatus::DockingFailed {
                error_code: 7,
                msg: "charge contact failed".to_string(),
            };
            res_tx.send(expected.clone()).unwrap();

            assert_eq!(handle.await.unwrap(), expected);
            assert_eq!(retried.load(Ordering::SeqCst), 0);
        });
    }

    #[test]
    fn result_fallback_retries_get_result_and_preserves_retry_response() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let retried = Arc::new(AtomicUsize::new(0));
            let retried_clone = Arc::clone(&retried);
            let expected = GoalOutcomeStatus::DockingFailed {
                error_code: 42,
                msg: "from retry".to_string(),
            };
            let expected_clone = expected.clone();

            let handle = tokio::spawn(async move {
                resolve_goal_outcome_with_status_fallback(
                    make_test_fallback_config(20, 200),
                    std::future::pending::<GoalOutcomeStatus>(),
                    &mut rx,
                    move |_| {
                        retried_clone.fetch_add(1, Ordering::SeqCst);
                        Some(Box::pin(async move { expected_clone }))
                    },
                    |_| GoalOutcomeStatus::Succeeded,
                )
                .await
            });

            tx.send(make_goal_status(GoalStatusCode::Succeeded))
                .unwrap();
            assert_eq!(handle.await.unwrap(), expected);
            assert_eq!(retried.load(Ordering::SeqCst), 1);
        });
    }

    #[test]
    fn result_fallback_uses_terminal_status_when_initial_and_retry_both_hang() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let retried = Arc::new(AtomicUsize::new(0));
            let retried_clone = Arc::clone(&retried);

            let handle = tokio::spawn(async move {
                resolve_goal_outcome_with_status_fallback(
                    make_test_fallback_config(20, 20),
                    std::future::pending::<GoalOutcomeStatus>(),
                    &mut rx,
                    move |_| {
                        retried_clone.fetch_add(1, Ordering::SeqCst);
                        Some(Box::pin(std::future::pending::<GoalOutcomeStatus>()))
                    },
                    |code| match code {
                        GoalStatusCode::Succeeded => GoalOutcomeStatus::Succeeded,
                        _ => GoalOutcomeStatus::Aborted,
                    },
                )
                .await
            });

            tx.send(make_goal_status(GoalStatusCode::Succeeded))
                .unwrap();
            assert_eq!(handle.await.unwrap(), GoalOutcomeStatus::Succeeded);
            assert_eq!(retried.load(Ordering::SeqCst), 1);
        });
    }

    #[test]
    fn result_fallback_keeps_waiting_when_status_channel_closes_non_terminal() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let (res_tx, res_rx) = oneshot::channel::<GoalOutcomeStatus>();
            drop(tx);

            let handle = tokio::spawn(async move {
                resolve_goal_outcome_with_status_fallback(
                    make_test_fallback_config(20, 20),
                    async move { res_rx.await.unwrap() },
                    &mut rx,
                    |_| None,
                    |_| GoalOutcomeStatus::Aborted,
                )
                .await
            });

            tokio::task::yield_now().await;
            tokio::task::yield_now().await;
            assert!(!handle.is_finished());
            res_tx.send(GoalOutcomeStatus::Succeeded).unwrap();
            assert_eq!(handle.await.unwrap(), GoalOutcomeStatus::Succeeded);
        });
    }

    #[test]
    fn result_fallback_waits_fallback_delay_for_initial_result_when_retry_returns_none() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Executing));
            let (res_tx, res_rx) = oneshot::channel::<GoalOutcomeStatus>();
            let (retry_called_tx, retry_called_rx) = oneshot::channel::<()>();

            let handle = tokio::spawn(async move {
                resolve_goal_outcome_with_status_fallback(
                    make_test_fallback_config(15, 250),
                    async move { res_rx.await.unwrap() },
                    &mut rx,
                    move |_| {
                        let _ = retry_called_tx.send(());
                        None
                    },
                    |_| GoalOutcomeStatus::Succeeded,
                )
                .await
            });

            tx.send(make_goal_status(GoalStatusCode::Succeeded))
                .unwrap();
            // Wait deterministically until retry_result has been invoked and returned None.
            retry_called_rx.await.unwrap();
            let expected = GoalOutcomeStatus::DockingFailed {
                error_code: 19,
                msg: "late initial result after retry returned None".to_string(),
            };
            res_tx.send(expected.clone()).unwrap();

            assert_eq!(handle.await.unwrap(), expected);
        });
    }

    #[test]
    fn goal_acceptance_returns_accepted_and_rejected_immediately() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (_tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Unknown));
            let accepted = await_goal_acceptance_with_status_recovery(
                "DockRobot",
                GoalUuid::default(),
                async { Some(7u32) },
                &mut rx,
                Duration::from_millis(50),
            )
            .await;
            assert_eq!(accepted, GoalAcceptance::Accepted(7u32));

            let rejected = await_goal_acceptance_with_status_recovery::<u32, _>(
                "DockRobot",
                GoalUuid::default(),
                async { None },
                &mut rx,
                Duration::from_millis(50),
            )
            .await;
            assert_eq!(rejected, GoalAcceptance::Rejected);
        });
    }

    #[test]
    fn goal_acceptance_prefers_send_goal_response_within_grace_after_status() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Unknown));
            let (req_tx, req_rx) = oneshot::channel::<Option<u32>>();

            let handle = tokio::spawn(async move {
                await_goal_acceptance_with_status_recovery(
                    "DockRobot",
                    GoalUuid::default(),
                    async move { req_rx.await.unwrap() },
                    &mut rx,
                    Duration::from_millis(200),
                )
                .await
            });

            tx.send(make_goal_status(GoalStatusCode::Executing))
                .unwrap();
            tokio::task::yield_now().await;
            tokio::task::yield_now().await;
            req_tx.send(Some(99)).unwrap();

            assert_eq!(handle.await.unwrap(), GoalAcceptance::Accepted(99));
        });
    }

    #[test]
    fn goal_acceptance_recovers_via_status_when_send_goal_response_is_lost() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Unknown));

            let handle = tokio::spawn(async move {
                await_goal_acceptance_with_status_recovery::<u32, _>(
                    "DockRobot",
                    GoalUuid::default(),
                    std::future::pending::<Option<u32>>(),
                    &mut rx,
                    Duration::from_millis(20),
                )
                .await
            });

            // Park the spawned task on status.changed().await before sending Executing.
            tokio::task::yield_now().await;
            let exec_status = make_goal_status(GoalStatusCode::Executing);
            tx.send(exec_status.clone()).unwrap();

            assert_eq!(
                handle.await.unwrap(),
                GoalAcceptance::RecoveredFromStatus(exec_status)
            );
        });
    }

    #[test]
    fn goal_acceptance_keeps_waiting_when_status_channel_closes_unknown() {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let (tx, mut rx) =
                tokio::sync::watch::channel(make_goal_status(GoalStatusCode::Unknown));
            let (req_tx, req_rx) = oneshot::channel::<Option<u32>>();
            drop(tx);

            let handle = tokio::spawn(async move {
                await_goal_acceptance_with_status_recovery(
                    "DockRobot",
                    GoalUuid::default(),
                    async move { req_rx.await.unwrap() },
                    &mut rx,
                    Duration::from_millis(20),
                )
                .await
            });

            tokio::task::yield_now().await;
            tokio::task::yield_now().await;
            assert!(!handle.is_finished());
            req_tx.send(Some(5)).unwrap();
            assert_eq!(handle.await.unwrap(), GoalAcceptance::Accepted(5));
        });
    }
}
