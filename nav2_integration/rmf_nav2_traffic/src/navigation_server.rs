use crate::{
    agent::AmclPose,
    destination::DestinationGoalPublisher,
    inner_navigation_client::{
        CancelInnerForAgent, InnerNavigationClient, InnerNavigationFeedback,
        InnerNavigationServices,
    },
    safe_zone::{
        build_progress_status, update_incremental_target, CurrentSafeZone, LatestProgress,
        ProgressPublisher, ProgressTracker, SafeZoneSubscription,
    },
    Nav2Agent,
};
use bevy::prelude::*;
use bevy_ros2::{RclrsNode, RosActionServer, RosPublisher};
use crossbeam::channel::{unbounded, Receiver, Sender};
use crossflow::{prelude::*, service::Service};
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
use std::collections::HashSet;
use std::sync::Arc;
use tokio::sync::mpsc::{error::SendError, unbounded_channel, UnboundedReceiver, UnboundedSender};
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
    pub request_receiver: Receiver<CurrentNavigationRequest>,
    pub request_sender: Sender<CurrentNavigationRequest>,
}

#[derive(Component, Clone, Debug, Default)]
pub struct CancelledNavigationSessions {
    // Store the raw 16-byte UUID array (`[u8; 16]`), which always implements `Eq + Hash`
    // even if generated `RosUuid` (`unique_identifier_msgs::msg::UUID`) does not derive `Hash`.
    sessions: HashSet<[u8; 16]>,
}

impl CancelledNavigationSessions {
    pub fn insert(&mut self, session: RosUuid) {
        self.sessions.insert(session.uuid);
    }

    pub fn contains(&self, session: &RosUuid) -> bool {
        self.sessions.contains(&session.uuid)
    }
}

#[derive(Default)]
pub struct NavigationServerPlugin {}

impl Plugin for NavigationServerPlugin {
    fn build(&self, app: &mut App) {
        // TODO(@xiyuoh) have a systematic approach to setting schedules for systems
        app.add_systems(
            PreUpdate,
            (
                handle_navigation_cancellations.before(update_incremental_target),
                request_publish_feedback_service.after(update_incremental_target),
            ),
        )
        .add_systems(PostUpdate, cleanup_navigation)
        .add_event::<NavigationCompleted>()
        .add_observer(create_navigation_server)
        .add_observer(on_inner_navigation_feedback);

        let navigation_services = NavigationServices::from_app(app);
        app.insert_resource(navigation_services);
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
    let (tx, rx) = unbounded::<CurrentNavigationRequest>();
    let (tx_for_closure, publisher_for_closure) =
        (tx.clone(), destination_publisher.publisher.clone());
    let action_name = agent_name + "/navigate_to_pose";
    // Set up action server for incoming navigation goals
    let action_server = RosActionServer::<NavigateToPose>::new(&node, action_name, move |handle| {
        let (feedback_sender, feedback_receiver) = unbounded_channel::<NavigationActionUpdate>();
        let (cancel_sender, cancel_receiver) = unbounded_channel::<CancelInnerForAgent>();
        let pose = &handle.goal().pose;
        info!("Received a new NavigationRequest to {:?}!", pose);

        // Throw sender into workflow
        let nav_request = NavigationRequest::new(agent_entity.clone(), pose.clone());
        let session = nav_request.plan_id.destination_session.clone();
        let _ = tx_for_closure.send(CurrentNavigationRequest {
            request: nav_request,
            superseded_sessions: Vec::new(),
            feedback_sender,
            cancel_receiver,
        });
        let send_cancel = move || {
            cancel_sender.send(CancelInnerForAgent {
                agent: agent_entity.clone(),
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

    commands.entity(agent_entity).insert((
        NavigateToPoseServer {
            action_server: Arc::new(action_server),
            request_receiver: rx,
            request_sender: tx,
        },
        CancelledNavigationSessions::default(),
    ));
}

fn handle_navigation_cancellations(
    mut commands: Commands,
    mut current_nav_requests: Query<(Entity, &mut CurrentNavigationRequest)>,
    mut cancelled_sessions: Query<&mut CancelledNavigationSessions>,
    inner_nav_services: Res<InnerNavigationServices>,
) {
    for (agent, mut current_nav_request) in current_nav_requests.iter_mut() {
        if let Ok(cancel) = current_nav_request.cancel_receiver.try_recv() {
            info!(
                "[{:?}] Client cancelled NavigationRequest {:?}, cancelling inner navigation",
                agent.index(),
                current_nav_request.plan_id()
            );
            if let Ok(mut cancelled) = cancelled_sessions.get_mut(agent) {
                for session in current_nav_request.superseded_sessions() {
                    cancelled.insert(session.clone());
                }
                cancelled.insert(current_nav_request.session().clone());
            }
            let _ = commands
                .request(cancel.agent, inner_nav_services.cancel_agent.clone())
                .detach();
            commands.entity(agent).remove::<CurrentNavigationRequest>();
        }
    }
}

fn request_publish_feedback_service(
    mut commands: Commands,
    mut navigation_servers: Query<&NavigateToPoseServer>,
    current_nav_requests: Query<&CurrentNavigationRequest>,
    current_safe_zones: Query<&CurrentSafeZone>,
    mut cancelled_sessions: Query<&mut CancelledNavigationSessions>,
    inner_nav_services: Res<InnerNavigationServices>,
    navigation_services: Res<NavigationServices>,
) {
    for server in navigation_servers.iter_mut() {
        let mut latest_request: Option<CurrentNavigationRequest> = None;
        let mut queued_superseded_sessions: Vec<RosUuid> = Vec::new();
        while let Ok(request) = server.request_receiver.try_recv() {
            if let Some(prev) = latest_request.replace(request) {
                info!(
                    "[{:?}] Cancelling queued NavigationRequest {:?} superseded by newer request",
                    prev.request.agent.index(),
                    prev.plan_id()
                );
                queued_superseded_sessions.push(prev.session().clone());
                prev.cancel();
            }
        }

        let Some(mut request) = latest_request else {
            continue;
        };
        for session in queued_superseded_sessions {
            request.add_superseded_session(session);
        }
        let agent = request.request.agent;
        let mut should_cancel_inner = false;

        if let Ok(existing) = current_nav_requests.get(agent) {
            info!(
                "[{:?}] Cancelling active NavigationRequest {:?} superseded by new NavigationRequest {:?}",
                agent.index(),
                existing.plan_id(),
                request.plan_id()
            );
            for session in existing.superseded_sessions() {
                request.add_superseded_session(session.clone());
            }
            request.add_superseded_session(existing.session().clone());
            existing.cancel();
            should_cancel_inner = true;
        }

        if let Ok(current_sz) = current_safe_zones.get(agent) {
            if let Some(sz) = current_sz.as_ref() {
                if &sz.id.plan_id.destination_session != request.session() {
                    request.add_superseded_session(sz.id.plan_id.destination_session.clone());
                    should_cancel_inner = true;
                }
            }
        }

        if let Ok(mut cancelled) = cancelled_sessions.get_mut(agent) {
            for session in request.superseded_sessions() {
                cancelled.insert(session.clone());
            }
        }

        if let Ok(cancel) = request.cancel_receiver.try_recv() {
            if let Ok(mut cancelled) = cancelled_sessions.get_mut(agent) {
                cancelled.insert(request.session().clone());
            }
            let _ = commands
                .request(cancel.agent, inner_nav_services.cancel_agent.clone())
                .detach();
            commands.entity(agent).remove::<CurrentNavigationRequest>();
            continue;
        }

        if should_cancel_inner {
            let _ = commands
                .request(agent, inner_nav_services.cancel_agent.clone())
                .detach();
        }

        commands
            .request(
                request.request.clone(),
                navigation_services.publish_feedback,
            )
            .detach();
        commands.entity(agent).insert(request);
    }
}

#[derive(Resource)]
pub struct NavigationServices {
    publish_feedback: Service<NavigationRequest, (), ()>,
}

impl NavigationServices {
    pub fn from_app(app: &mut App) -> Self {
        let monitor_inner_navigation_clients_service =
            app.spawn_continuous_service(Update, monitor_inner_navigation_clients);
        let monitor_inner_navigation_feedback_service =
            app.spawn_continuous_service(Update, monitor_inner_navigation_feedback);
        let publish_navigation_feedback_service = app.spawn_service(publish_navigation_feedback);

        let publish_feedback = app.world_mut().spawn_workflow(|scope, builder| {
            // Create nodes
            let monitor_inner_navigation_clients =
                builder.create_node(monitor_inner_navigation_clients_service);
            let monitor_inner_navigation_feedback =
                builder.create_node(monitor_inner_navigation_feedback_service);
            let publish_navigation_feedback =
                builder.create_node(publish_navigation_feedback_service);

            let (fork_clone_input, fork_clone) = builder.create_fork_clone();

            // Continuous service to manage incoming navigation requests and
            // respond to orders when the entire nav is completed
            builder.connect(scope.start, fork_clone_input);
            let cloned = fork_clone.clone_output(builder);
            builder.connect(cloned, monitor_inner_navigation_clients.input);

            // Stream out inner navigation feedback buffer
            let cloned = fork_clone.clone_output(builder);
            builder.connect(cloned, monitor_inner_navigation_feedback.input);
            let feedback_buffer =
                builder.create_buffer::<InnerNavigationFeedback>(BufferSettings::keep_last(10));
            builder.connect(
                monitor_inner_navigation_feedback.streams,
                feedback_buffer.input_slot(),
            );

            // Publish feedback
            let access = builder
                .create_buffer_access::<NavigationRequest, Buffer<InnerNavigationFeedback>>(
                    feedback_buffer,
                );
            builder.connect(monitor_inner_navigation_clients.streams, access.input);
            builder.connect(access.output, publish_navigation_feedback.input);

            // Connect only monitor_inner_navigation_clients to terminate
            builder.connect(monitor_inner_navigation_clients.output, scope.terminate);
        });

        Self { publish_feedback }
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
                // Navigation for this PlanId completed
                debug!("NavigationRequest completed!");
                return executing.succeeded_with(result);
            }
            Ok(Some(NavigationActionUpdate::Cancelled)) | Ok(None) => {
                // Navigation for this PlanId was cancelled/preempted
                debug!("NavigationRequest preempted/cancelled!");
                return executing.begin_cancelling().cancelled_with(result);
            }
            Err(_) => {
                // Cancellation requested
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

    // Consider this a single-point region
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

    // Populate either regions or nodes, not both
    let constraints = DestinationConstraints {
        regions: vec![target_region],
        nodes: vec![],
        ..Default::default()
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
        if dist((current_pos.x, current_pos.y), (target_pos.x, target_pos.y)) < self.threshold {
            return true;
        }
        false
    }
}

#[derive(Component)]
pub struct CurrentNavigationRequest {
    request: NavigationRequest,
    superseded_sessions: Vec<RosUuid>,
    feedback_sender: UnboundedSender<NavigationActionUpdate>,
    cancel_receiver: UnboundedReceiver<CancelInnerForAgent>,
}

impl CurrentNavigationRequest {
    pub fn plan_id(&self) -> &PlanId {
        &self.request.plan_id
    }

    pub fn session(&self) -> &RosUuid {
        &self.request.plan_id.destination_session
    }

    pub fn superseded_sessions(&self) -> &[RosUuid] {
        &self.superseded_sessions
    }

    pub fn add_superseded_session(&mut self, session: RosUuid) {
        if &session != self.session() && !self.superseded_sessions.contains(&session) {
            self.superseded_sessions.push(session);
        }
    }

    pub fn is_superseded_session(&self, session: &RosUuid) -> bool {
        self.superseded_sessions.contains(session)
    }

    pub fn clear_superseded_sessions(&mut self) {
        self.superseded_sessions.clear();
    }

    pub fn send_feedback(&self, feedback: NavigateToPose_Feedback) {
        let _ = self
            .feedback_sender
            .send(NavigationActionUpdate::Feedback(feedback));
    }

    pub fn complete(&self) {
        let _ = self.feedback_sender.send(NavigationActionUpdate::Completed);
    }

    pub fn cancel(&self) {
        let _ = self.feedback_sender.send(NavigationActionUpdate::Cancelled);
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

#[derive(Event, Clone)]
pub struct NavigationCompleted {
    pub agent: Entity,
    pub plan_id: PlanId,
    pub cancelled: bool,
}

fn on_inner_navigation_feedback(
    trigger: Trigger<InnerNavigationFeedback>,
    mut inner_nav_feedback: EventWriter<InnerNavigationFeedback>,
    inner_nav_clients: Query<&InnerNavigationClient>,
) {
    let event = trigger.event();
    if let Ok(inner_nav_client) = inner_nav_clients.get(event.agent) {
        if !inner_nav_client.matches_active_goal_id(&event.safe_zone_id) {
            return;
        }
    }
    inner_nav_feedback.write(event.clone());
}

/// This continuous service listens for InnerNavigationFeedback via events and
/// re-publishes them as feedback for the external navigation action.
fn monitor_inner_navigation_feedback(
    srv: ContinuousService<NavigationRequest, (), StreamOf<InnerNavigationFeedback>>,
    mut orders: ContinuousQuery<NavigationRequest, (), StreamOf<InnerNavigationFeedback>>,
    mut inner_nav_feedback: EventReader<InnerNavigationFeedback>,
) {
    let Some(mut orders) = orders.get_mut(&srv.key) else {
        return;
    };
    if orders.is_empty() {
        return;
    }

    for feedback in inner_nav_feedback.read() {
        orders.for_each(|order| {
            if feedback.agent == order.request().agent {
                order.streams().send(feedback.clone())
            }
        });
    }
}

/// Monitors the state of the inner navigation clients to determine if a requested navigation
/// goal is completed. It handles completion conditions (like reaching the destination) and
/// propagates external cancellation requests downstream.
fn monitor_inner_navigation_clients(
    srv: ContinuousService<NavigationRequest, (), StreamOf<NavigationRequest>>,
    mut orders: ContinuousQuery<NavigationRequest, (), StreamOf<NavigationRequest>>,
    mut commands: Commands,
    mut agents: Query<(
        &InnerNavigationClient,
        Option<&AgentPose>,
        &mut CurrentNavigationRequest,
    )>,
    mut cancelled_sessions: Query<&mut CancelledNavigationSessions>,
    inner_nav_services: Res<InnerNavigationServices>,
    mut nav_completed: EventWriter<NavigationCompleted>,
) {
    let Some(mut orders) = orders.get_mut(&srv.key) else {
        return;
    };
    if orders.is_empty() {
        return;
    }

    orders.for_each(|order| {
        let request = order.request().clone();
        order.streams().send(request.clone());

        let Ok((client, maybe_pose, mut current_nav_request)) = agents.get_mut(request.agent)
        else {
            order.respond(());
            return;
        };

        if current_nav_request.request.plan_id != request.plan_id {
            order.respond(());
            return;
        }

        // If reached destination, complete order
        if let Some(pose) = maybe_pose {
            if !client.has_active_goal() && request.destination_reached(pose) {
                info!(
                    "[{:?}] Destination reached, marking NavigationRequest as completed",
                    request.agent.index()
                );
                nav_completed.write(NavigationCompleted {
                    agent: request.agent,
                    plan_id: request.plan_id.clone(),
                    cancelled: false,
                });
                order.respond(());
                return;
            }
        }

        // If cancellation requested, request inner cancellation service and clean up
        if let Ok(cancel) = current_nav_request.cancel_receiver.try_recv() {
            info!(
                "[{:?}] Client cancelled NavigationRequest, cancelling inner navigation",
                request.agent.index()
            );
            if let Ok(mut cancelled) = cancelled_sessions.get_mut(request.agent) {
                for session in current_nav_request.superseded_sessions() {
                    cancelled.insert(session.clone());
                }
                cancelled.insert(current_nav_request.session().clone());
            }
            let _ = commands
                .request(cancel.agent, inner_nav_services.cancel_agent.clone())
                .detach();
            commands
                .entity(request.agent)
                .remove::<CurrentNavigationRequest>();
            order.respond(());
            return;
        }
    });
}

/// Forwards the inner navigation feedback to the outer navigation request tracking channels.
fn publish_navigation_feedback(
    Blocking {
        request: (_, key),
        id,
        ..
    }: Blocking<(NavigationRequest, BufferKey<InnerNavigationFeedback>)>,
    mut commands: Commands,
    mut access: BufferAccessMut<InnerNavigationFeedback>,
    current_nav_request: Query<&CurrentNavigationRequest>,
) {
    let Ok(feedback_vec) = access
        .get_mut(id, &key)
        .map(|mut res| res.drain(..).collect::<Vec<InnerNavigationFeedback>>())
    else {
        return;
    };

    for feedback in feedback_vec.iter() {
        // Update AgentPose
        commands
            .entity(feedback.agent)
            .insert(AgentPose(feedback.feedback.current_pose.clone()));

        if let Ok(current_nav_request) = current_nav_request.get(feedback.agent) {
            current_nav_request.send_feedback(feedback.feedback.clone());
        }
    }
}

fn cleanup_navigation(
    mut commands: Commands,
    mut nav_completed: EventReader<NavigationCompleted>,
    current_nav_requests: Query<&CurrentNavigationRequest>,
    mut safe_zones: Query<(
        &Nav2Agent,
        &SafeZoneSubscription,
        &mut CurrentSafeZone,
        &mut ProgressTracker,
        &ProgressPublisher,
        &mut LatestProgress,
        Option<&AmclPose>,
        Option<&AgentPose>,
    )>,
) {
    for event in nav_completed.read() {
        if let Ok(req) = current_nav_requests.get(event.agent) {
            if req.request.agent == event.agent && req.request.plan_id == event.plan_id {
                if event.cancelled {
                    req.cancel();
                } else {
                    req.complete();
                }
                if let Ok((
                    agent,
                    safe_zone_sub,
                    mut current_safe_zone,
                    mut progress_tracker,
                    progress_pub,
                    mut latest_progress,
                    amcl_pose,
                    agent_pose,
                )) = safe_zones.get_mut(event.agent)
                {
                    let pose = amcl_pose
                        .filter(|_| agent.localized)
                        .map(|p| PoseStamped {
                            header: p.0.header.clone(),
                            pose: p.0.pose.pose.clone(),
                        })
                        .or_else(|| agent_pose.map(|p| p.0.clone()))
                        .unwrap_or_default();
                    if event.cancelled {
                        let cancel_progress = build_progress_status(
                            pose,
                            Progress::MODE_IDLE,
                            latest_progress.0.as_ref(),
                            None,
                        );
                        let _ = progress_pub.publisher.publish(cancel_progress.clone());
                        latest_progress.0 = Some(cancel_progress);
                    } else if let Some(safe_zone) = safe_zone_sub
                        .subscriber
                        .data_callback()
                        .or_else(|| current_safe_zone.0.clone())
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
                    progress_tracker.clear();
                    current_safe_zone.clear();
                }
                commands
                    .entity(event.agent)
                    .remove::<CurrentNavigationRequest>();
            }
        }
    }
}
