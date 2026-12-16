use crate::{
    agent::AmclPose,
    destination::DestinationGoalPublisher,
    inner_navigation_client::{
        CancelInnerForAgent, InnerNavigationClient, InnerNavigationFeedback,
        InnerNavigationServices,
    },
    safe_zone::{
        build_progress_status, LatestProgress, ProgressPublisher, ProgressTracker,
        SafeZoneSubscription,
    },
    state::{ActiveNavRequest, AgentNavState},
    Nav2Agent,
};
use bevy::prelude::*;
use bevy_ros2::{RclrsNode, RosActionServer, RosPublisher};
use crossbeam::channel::{unbounded, Receiver, Sender};
use crossflow::prelude::*;
use rclrs::*;
use ros_env::{
    geometry_msgs::msg::PoseStamped,
    nav2_msgs::action::{NavigateToPose, NavigateToPose_Feedback, NavigateToPose_Result},
    rmf_prototype_msgs::msg::{
        DestinationConstraints, DestinationGoal, PlanId, Progress, Region, TargetOrientation,
        TargetRegion,
    },
    unique_identifier_msgs::msg::UUID as RosUuid,
};
use std::sync::Arc;
use tokio::sync::mpsc::{error::SendError, unbounded_channel, UnboundedReceiver};
use uuid::Uuid;

#[derive(Clone, Debug)]
pub enum NavigationActionUpdate {
    Feedback(NavigateToPose_Feedback),
    Completed,
    Cancelled,
}

#[derive(Component)]
pub struct NavigateToPoseServer {
    pub action_server: Arc<RosActionServer<NavigateToPose>>,
    pub request_receiver: Receiver<ActiveNavRequest>,
    pub request_sender: Sender<ActiveNavRequest>,
}

#[derive(Default)]
pub struct NavigationServerPlugin {}

impl Plugin for NavigationServerPlugin {
    fn build(&self, app: &mut App) {
        app.add_observer(create_navigation_server)
            .add_observer(on_inner_navigation_feedback);
    }
}

fn create_navigation_server(
    trigger: Trigger<OnAdd, DestinationGoalPublisher>,
    mut commands: Commands,
    agents: Query<(&Nav2Agent, &DestinationGoalPublisher)>,
    node: Res<RclrsNode>,
) {
    let agent_entity = trigger.target();
    let Ok((agent_name, destination_publisher)) = agents
        .get(agent_entity)
        .map(|(agent, publisher)| (agent.name.clone(), publisher))
    else {
        return;
    };
    let (tx, rx) = unbounded::<ActiveNavRequest>();
    let (tx_for_closure, publisher_for_closure) =
        (tx.clone(), destination_publisher.publisher.clone());
    let action_name = agent_name + "/navigate_to_pose";

    let action_server = RosActionServer::<NavigateToPose>::new(&node, action_name, move |handle| {
        let (feedback_sender, feedback_receiver) = unbounded_channel::<NavigationActionUpdate>();
        let (cancel_sender, cancel_receiver) = unbounded_channel::<CancelInnerForAgent>();
        let pose = &handle.goal().pose;
        info!("Received a new NavigationRequest to {:?}!", pose);

        let nav_request = NavigationRequest::new(agent_entity, pose.clone());
        let session = nav_request.plan_id.destination_session.clone();
        let _ = tx_for_closure.send(ActiveNavRequest::new(
            nav_request,
            feedback_sender,
            cancel_receiver,
        ));
        let send_cancel = move || {
            cancel_sender.send(CancelInnerForAgent {
                agent: agent_entity,
            })
        };

        nav_to_pose_action(
            handle,
            session,
            feedback_receiver,
            send_cancel,
            publisher_for_closure.clone(),
        )
    });

    commands.entity(agent_entity).insert(NavigateToPoseServer {
        action_server: Arc::new(action_server),
        request_receiver: rx,
        request_sender: tx,
    });
}

/// Crossflow tick step: processes client cancellations and incoming outer
/// `NavigateToPose` requests in a single deterministic pass.
pub(crate) fn process_nav_requests_and_cancellations_service(
    _: Blocking<()>,
    mut commands: Commands,
    mut agents: Query<(
        Entity,
        &mut AgentNavState,
        Option<&NavigateToPoseServer>,
        Option<&mut ProgressTracker>,
        Option<&ProgressPublisher>,
        Option<&mut LatestProgress>,
        Option<&AmclPose>,
        Option<&AgentPose>,
        &Nav2Agent,
    )>,
    inner_nav_services: Res<InnerNavigationServices>,
) {
    for (
        entity,
        mut nav_state,
        server,
        mut progress_tracker,
        progress_pub,
        mut latest_progress,
        amcl_pose,
        agent_pose,
        agent,
    ) in agents.iter_mut()
    {
        // 1. Poll cancellation on any active outer request (single cancellation site)
        if let Some(cancelled_plan_id) = nav_state.poll_client_cancellation() {
            info!(
                "[{:?}] Client cancelled NavigationRequest {:?}, cancelling inner navigation",
                entity.index(),
                cancelled_plan_id
            );
            publish_idle_progress_on_cancel(
                agent,
                amcl_pose,
                agent_pose,
                progress_pub,
                latest_progress.as_deref_mut(),
                progress_tracker.as_deref_mut(),
            );
            let _ = commands
                .request(entity, inner_nav_services.cancel_agent.clone())
                .detach();
        }

        // 2. Drain incoming outer NavigateToPose requests (keep latest)
        let Some(server) = server else {
            continue;
        };

        let mut latest_request: Option<ActiveNavRequest> = None;
        while let Ok(request) = server.request_receiver.try_recv() {
            if let Some(prev) = latest_request.replace(request) {
                info!(
                    "[{:?}] Cancelling queued NavigationRequest {:?} superseded by newer request",
                    prev.request.agent.index(),
                    prev.plan_id()
                );
                nav_state.record_inactive_session(prev.session());
                prev.cancel();
            }
        }

        let Some(new_request) = latest_request else {
            continue;
        };

        let should_cancel_inner = nav_state.accept_new_request(new_request);

        // If the newly accepted request was already cancelled before we processed it,
        // immediately transition back to Idle and cancel inner navigation.
        if let Some(cancelled_plan_id) = nav_state.poll_client_cancellation() {
            info!(
                "[{:?}] Newly queued NavigationRequest {:?} already cancelled",
                entity.index(),
                cancelled_plan_id
            );
            let _ = commands
                .request(entity, inner_nav_services.cancel_agent.clone())
                .detach();
            continue;
        }

        if should_cancel_inner {
            let _ = commands
                .request(entity, inner_nav_services.cancel_agent.clone())
                .detach();
        }
    }
}

/// Crossflow tick step: detects outer `NavigateToPose` completion once the active
/// session's inner goal has finished and the robot has reached the destination.
pub(crate) fn reconcile_navigation_completion_service(
    _: Blocking<()>,
    mut agents: Query<(
        Entity,
        &Nav2Agent,
        &InnerNavigationClient,
        Option<&AgentPose>,
        Option<&AmclPose>,
        &mut AgentNavState,
        Option<&SafeZoneSubscription>,
        Option<&mut ProgressTracker>,
        Option<&ProgressPublisher>,
        Option<&mut LatestProgress>,
    )>,
) {
    for (
        entity,
        agent,
        client,
        agent_pose,
        amcl_pose,
        mut nav_state,
        safe_zone_sub,
        mut progress_tracker,
        progress_pub,
        mut latest_progress,
    ) in agents.iter_mut()
    {
        let reached = nav_state.is_ready_to_complete()
            && !client.has_active_goal()
            && agent_pose.is_some_and(|pose| {
                nav_state
                    .active_request()
                    .is_some_and(|req| req.request.destination_reached(pose))
            });

        if !reached {
            continue;
        }

        info!(
            "[{:?}] Destination reached, marking NavigationRequest as completed",
            entity.index()
        );

        let completed_sz = nav_state.complete_active_request();

        let pose = amcl_pose
            .filter(|_| agent.localized)
            .map(|p| PoseStamped {
                header: p.0.header.clone(),
                pose: p.0.pose.pose.clone(),
            })
            .or_else(|| agent_pose.map(|p| p.0.clone()))
            .unwrap_or_default();

        if let (Some(progress_pub), Some(latest_progress)) =
            (progress_pub, latest_progress.as_deref_mut())
        {
            if let Some(safe_zone) = safe_zone_sub
                .and_then(|sub| sub.subscriber.data_callback())
                .or(completed_sz)
            {
                let target_wp = safe_zone.target_waypoint.first().copied().unwrap_or(0);
                let prev_same_plan = latest_progress
                    .0
                    .as_ref()
                    .filter(|p| p.plan_id == safe_zone.id.plan_id);
                let reached_wp = prev_same_plan
                    .map(|p| p.reached_waypoint.max(target_wp))
                    .unwrap_or(target_wp);
                let reached_prog = prev_same_plan
                    .map(|p| p.progress.max(safe_zone.target_progress))
                    .unwrap_or(safe_zone.target_progress);
                let base_progress = Progress {
                    progress: reached_prog,
                    reached_waypoint: reached_wp,
                    target_waypoint: target_wp,
                    reached_keys: vec![],
                    plan_id: safe_zone.id.plan_id.clone(),
                    ..Default::default()
                };
                let final_progress = build_progress_status(
                    pose,
                    Progress::MODE_IDLE,
                    Some(&base_progress),
                    Some(&safe_zone.id),
                );
                let _ = progress_pub.publisher.publish(final_progress.clone());
                latest_progress.0 = Some(final_progress);
            }
        }

        if let Some(tracker) = progress_tracker.as_deref_mut() {
            tracker.clear();
        }
    }
}

fn publish_idle_progress_on_cancel(
    agent: &Nav2Agent,
    amcl_pose: Option<&AmclPose>,
    agent_pose: Option<&AgentPose>,
    progress_pub: Option<&ProgressPublisher>,
    latest_progress: Option<&mut LatestProgress>,
    progress_tracker: Option<&mut ProgressTracker>,
) {
    let pose = amcl_pose
        .filter(|_| agent.localized)
        .map(|p| PoseStamped {
            header: p.0.header.clone(),
            pose: p.0.pose.pose.clone(),
        })
        .or_else(|| agent_pose.map(|p| p.0.clone()))
        .unwrap_or_default();

    if let (Some(progress_pub), Some(latest_progress)) = (progress_pub, latest_progress) {
        let cancel_progress =
            build_progress_status(pose, Progress::MODE_IDLE, latest_progress.0.as_ref(), None);
        let _ = progress_pub.publisher.publish(cancel_progress.clone());
        latest_progress.0 = Some(cancel_progress);
    }

    if let Some(tracker) = progress_tracker {
        tracker.clear();
    }
}

fn on_inner_navigation_feedback(
    trigger: Trigger<InnerNavigationFeedback>,
    mut commands: Commands,
    inner_nav_clients: Query<&InnerNavigationClient>,
    nav_states: Query<&AgentNavState>,
) {
    let event = trigger.event();
    if let Ok(inner_nav_client) = inner_nav_clients.get(event.agent) {
        if !inner_nav_client.matches_active_goal_id(&event.safe_zone_id) {
            return;
        }
    }

    commands
        .entity(event.agent)
        .insert(AgentPose(event.feedback.current_pose.clone()));

    if let Ok(nav_state) = nav_states.get(event.agent) {
        if let Some(req) = nav_state.active_request() {
            req.send_feedback(event.feedback.clone());
        }
    }
}

async fn nav_to_pose_action(
    handle: RequestedGoal<NavigateToPose>,
    session: RosUuid,
    mut receiver: UnboundedReceiver<NavigationActionUpdate>,
    send_cancel: impl Fn() -> Result<(), SendError<CancelInnerForAgent>>,
    destination_publisher: Arc<RosPublisher<DestinationGoal>>,
) -> TerminatedGoal {
    let goal_order = &handle.goal().pose;
    let destination_goal = pose_stamped_to_destination_goal(goal_order, session);
    let Ok(_) = destination_publisher.publish(destination_goal) else {
        return handle.reject();
    };

    let result = NavigateToPose_Result::default();

    let executing = match handle.accept().begin() {
        BeginAcceptedGoal::Execute(executing) => executing,
        BeginAcceptedGoal::Cancel(cancelling) => {
            let _ = send_cancel();
            return cancelling.cancelled_with(result);
        }
    };

    let cancelling = loop {
        match executing.unless_cancel_requested(receiver.recv()).await {
            Ok(Some(NavigationActionUpdate::Feedback(next))) => {
                executing.publish_feedback(next);
            }
            Ok(Some(NavigationActionUpdate::Completed)) => {
                debug!("NavigationRequest completed!");
                return executing.succeeded_with(result);
            }
            Ok(Some(NavigationActionUpdate::Cancelled)) | Ok(None) => {
                debug!("NavigationRequest preempted/cancelled!");
                return executing.begin_cancelling().cancelled_with(result);
            }
            Err(_) => {
                debug!("NavigationRequest cancelling!");
                let cancelling = executing.begin_cancelling();
                break cancelling;
            }
        }
    };

    debug!("NavigationRequest cancelled!");
    let _ = send_cancel();
    return cancelling.cancelled_with(result);
}

fn pose_stamped_to_destination_goal(pose: &PoseStamped, session: RosUuid) -> DestinationGoal {
    let (x, y, q) = (
        pose.pose.position.x as f32,
        pose.pose.position.y as f32,
        pose.pose.orientation.clone(),
    );
    let quat = Quat::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32);
    let (yaw, _pitch, _roll) = quat.to_euler(EulerRot::ZXY);

    let region = Region {
        points: vec![x, y],
        hint: Region::HINT_POINT,
    };
    let target_orientation = TargetOrientation {
        orientation_radians: yaw,
        spread_radians: 0.0,
        tolerance_radians: 0.0,
    };
    let target_region = TargetRegion {
        tolerance: 0.5,
        region,
        orientations: vec![target_orientation],
    };

    let constraints = DestinationConstraints {
        regions: vec![target_region],
        nodes: vec![],
    };

    DestinationGoal {
        one_of: vec![constraints],
        cost_bias: vec![],
        session,
    }
}

fn new_uuid() -> RosUuid {
    let random_uuid = Uuid::new_v4();
    let bytes: [u8; 16] = *random_uuid.as_bytes();
    RosUuid { uuid: bytes }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
}

#[derive(Clone)]
pub struct NavigationRequest {
    pub agent: Entity,
    pub plan_id: PlanId,
    pub target: PoseStamped,
    pub threshold: f64,
}

impl NavigationRequest {
    pub fn new(agent: Entity, target: PoseStamped) -> Self {
        Self {
            agent,
            plan_id: PlanId {
                destination_session: new_uuid(),
                plan_version: 0,
            },
            target,
            threshold: 0.5,
        }
    }

    pub fn threshold(&mut self, threshold: f64) -> &mut Self {
        self.threshold = threshold;
        self
    }

    pub fn plan_id(&mut self, plan_id: PlanId) -> &mut Self {
        self.plan_id = plan_id;
        self
    }

    pub fn destination_reached(&self, pose: &AgentPose) -> bool {
        let current_pos = &pose.pose().pose.position;
        let target_pos = &self.target.pose.position;
        dist((current_pos.x, current_pos.y), (target_pos.x, target_pos.y)) < self.threshold
    }
}

#[derive(Clone, Debug, Component)]
pub struct AgentPose(pub PoseStamped);

impl AgentPose {
    pub fn pose(&self) -> &PoseStamped {
        &self.0
    }

    pub fn pose_mut(&mut self) -> &mut PoseStamped {
        &mut self.0
    }

    pub fn xy_yaw(&self) -> (f32, f32, f32) {
        let pos = &self.0.pose.position;
        let q = &self.0.pose.orientation;
        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let yaw = siny_cosp.atan2(cosy_cosp) as f32;
        (pos.x as f32, pos.y as f32, yaw)
    }
}
