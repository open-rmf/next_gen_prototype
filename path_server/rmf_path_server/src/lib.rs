// Copyright 2026 Open Source Robotics Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
use mapf_post::{na::Isometry2, MapfResult, SemanticPlan};
use rclrs::{IntoPrimitiveOptions, Node};
use ros_env::{
    nav_msgs::msg::OccupancyGrid,
    rmf_prototype_msgs::{
        self,
        msg::{Destination, DestinationError, Plan, PlanError, PlanId, Progress},
    },
};
use std::{
    collections::{hash_map::Entry, HashMap, HashSet},
    sync::Arc,
};

pub mod plan_registry;
pub mod planner;
pub use plan_registry::{DockRegistry, KnownDock, PlanRegistry};
pub use planner::{Map, MapfPlanner, MockPlanner, PibtPlanner};

pub struct PlanSuccess {
    pub session_id: u64,
    pub basic_plan: Vec<Vec<Isometry2<f32>>>,
    pub traffic_dependencies: SemanticPlan,
    pub goals: HashMap<String, Destination>,
    pub robot_ids: Vec<String>,
    pub active_plan: MapfResult,
    pub plans: HashMap<String, Plan>,
}

pub enum PlanResult {
    Success(PlanSuccess),
    Failure {
        session_id: u64,
        error: String,
        goals: HashMap<String, Destination>,
    },
}

pub struct PlanningSnapshot<P: MapfPlanner> {
    pub session_id: u64,
    pub planner: Arc<P>,
    pub starts: HashMap<String, Progress>,
    pub goals: HashMap<String, Destination>,
    pub robot_ids: Vec<String>,
    pub footprints: Arc<std::sync::Mutex<HashMap<String, f32>>>,
    pub map: Map,
    pub plan_registry: PlanRegistry,
    pub cancellation: Arc<std::sync::atomic::AtomicBool>,
}

impl<P: MapfPlanner> PlanningSnapshot<P> {
    pub fn replan(self) -> Option<PlanResult> {
        if self.cancellation.load(std::sync::atomic::Ordering::Relaxed) {
            return None;
        }

        let footprints_map: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = {
            let guard = self.footprints.lock();
            let mut map: HashMap<String, Arc<dyn mapf_post::shape::Shape>> = match guard.as_ref() {
                Ok(radii) => radii
                    .iter()
                    .map(|(id, &radius)| {
                        (
                            id.clone(),
                            Arc::new(mapf_post::shape::Ball::new(radius))
                                as Arc<dyn mapf_post::shape::Shape>,
                        )
                    })
                    .collect(),
                Err(_) => HashMap::new(),
            };
            let default_radius = self.planner.default_footprint_radius();
            for id in &self.robot_ids {
                map.entry(id.clone())
                    .or_insert_with(|| Arc::new(mapf_post::shape::Ball::new(default_radius)));
            }
            map
        };

        let basic_plan = match self.planner.plan(
            &self.starts,
            &self.goals,
            &footprints_map,
            &self.robot_ids,
            &self.map,
            Arc::clone(&self.cancellation),
        ) {
            Ok(plan) => plan,
            Err(err) => {
                return Some(PlanResult::Failure {
                    session_id: self.session_id,
                    error: err.to_string(),
                    goals: self.goals,
                });
            }
        };

        if self.cancellation.load(std::sync::atomic::Ordering::Relaxed) {
            return None;
        }

        let timestep = self.planner.timestep();
        let (plans, mapf_result, traffic_dependencies) = self.plan_registry.build_session_plans(
            &basic_plan,
            &self.goals,
            &self.robot_ids,
            &footprints_map,
            timestep,
        );

        if self.cancellation.load(std::sync::atomic::Ordering::Relaxed) {
            return None;
        }

        if let Err(cycle_error) = self.plan_registry.detect_dependency_cycle(&plans) {
            return Some(PlanResult::Failure {
                session_id: self.session_id,
                error: cycle_error,
                goals: self.goals,
            });
        }

        Some(PlanResult::Success(PlanSuccess {
            session_id: self.session_id,
            basic_plan,
            traffic_dependencies,
            goals: self.goals,
            robot_ids: self.robot_ids,
            active_plan: mapf_result,
            plans,
        }))
    }
}

pub struct PlanServer<P: MapfPlanner> {
    pub active_destinations: HashMap<String, Destination>,
    pub latest_progress: HashMap<String, Progress>,
    pub node: Node,
    pub pending_replans: HashSet<String>,
    pub planner: Arc<P>,
    pub plan_publishers: HashMap<String, rclrs::Publisher<Plan>>,
    pub destination_error_publishers: HashMap<String, rclrs::Publisher<DestinationError>>,
    pub plan_receiver: std::sync::Mutex<std::sync::mpsc::Receiver<PlanResult>>,
    pub plan_sender: std::sync::mpsc::Sender<PlanResult>,
    pub is_planning: bool,
    pub current_cancellation: Option<Arc<std::sync::atomic::AtomicBool>>,
    pub planning_session_id: u64,
    pub current_planning_session: Option<u64>,
    pub footprints: Arc<std::sync::Mutex<HashMap<String, f32>>>,
    pub plan_registry: PlanRegistry,
    pub map: Arc<Map>,
}

impl<P: MapfPlanner> PlanServer<P> {
    pub fn new(
        node: Node,
        planner: P,
        footprints: Arc<std::sync::Mutex<HashMap<String, f32>>>,
    ) -> Self {
        let site_file = node
            .declare_parameter::<Arc<str>>("site_file")
            .default(Arc::from(""))
            .mandatory()
            .ok()
            .map(|p| p.get().to_string())
            .unwrap_or_default();
        Self::with_site_file(node, planner, footprints, site_file)
    }

    pub fn with_site_file(
        node: Node,
        planner: P,
        footprints: Arc<std::sync::Mutex<HashMap<String, f32>>>,
        site_file: String,
    ) -> Self {
        let (plan_sender, plan_receiver) = std::sync::mpsc::channel();
        let dock_registry = if !site_file.trim().is_empty() {
            match DockRegistry::from_site_file(site_file.trim()) {
                Ok(registry) => {
                    rclrs::log!(
                        node.logger(),
                        "Loaded {} dock(s) from site_file '{}'",
                        registry.docks.len(),
                        site_file.trim()
                    );
                    registry
                }
                Err(err) => {
                    rclrs::log_warn!(node.logger(), "{err}");
                    DockRegistry::default()
                }
            }
        } else {
            DockRegistry::default()
        };
        Self {
            active_destinations: HashMap::new(),
            latest_progress: HashMap::new(),
            node,
            pending_replans: HashSet::new(),
            planner: Arc::new(planner),
            plan_publishers: HashMap::new(),
            destination_error_publishers: HashMap::new(),
            plan_sender,
            plan_receiver: std::sync::Mutex::new(plan_receiver),
            is_planning: false,
            current_cancellation: None,
            planning_session_id: 0,
            current_planning_session: None,
            footprints,
            plan_registry: PlanRegistry::with_dock_registry(dock_registry),
            map: Arc::new(Map::default()),
        }
    }

    pub fn is_executing_action(&self, robot_id: &str) -> bool {
        let Some(progress) = self.latest_progress.get(robot_id) else {
            return false;
        };
        self.plan_registry.is_executing_action(robot_id, progress)
    }

    pub fn occupied_path_of(&self, robot_id: &str) -> Vec<[f32; 2]> {
        let Some(progress) = self.latest_progress.get(robot_id) else {
            return Vec::new();
        };
        self.plan_registry.occupied_path_of(robot_id, progress)
    }

    pub fn handle_destination(&mut self, robot_id: &str, msg: Destination) {
        rclrs::log!(
            self.node.logger(),
            "PathServer (DestinationsWorker) received updated destination for {} (session UUID {})",
            robot_id,
            msg.session
                .uuid
                .iter()
                .map(|b| format!("{:02x}", b))
                .collect::<Vec<String>>()
                .join("")
        );

        if let Some(region) = msg.constraints.regions.first() {
            if region.region.hint != rmf_prototype_msgs::msg::Region::HINT_POINT
                || region.region.points.len() != 2
            {
                rclrs::log_error!(
                    self.node.logger(),
                    "Destination for {} has unsupported region (hint={}, points_len={}); \
                     only HINT_POINT with 2 coordinates supports exact goal clamping",
                    robot_id,
                    region.region.hint,
                    region.region.points.len()
                );
            }
        }

        let is_new_session = match self.active_destinations.get(robot_id) {
            Some(active_dest) => active_dest.session.uuid != msg.session.uuid,
            None => true,
        };

        if is_new_session {
            self.active_destinations.insert(robot_id.to_owned(), msg);
            self.pending_replans.insert(robot_id.to_owned());
            if !self.is_executing_action(robot_id) {
                if let Some(cancellation) = &self.current_cancellation {
                    cancellation.store(true, std::sync::atomic::Ordering::Relaxed);
                }
                self.is_planning = false;
                self.current_planning_session = None;
                self.current_cancellation = None;
            }
        } else {
            rclrs::log_error!(self.node.logger(), "Duplicate session id received");
        }
    }

    /// For now both the plan server and executor's logic is embodied in this
    /// function.
    ///
    /// Note: We do not trigger a replan directly from this function when a new
    /// progress arrives. Instead, a 100ms periodic timer (configured in `start_path_server`)
    /// polls `replan()`, which will process any queued replan requests once
    /// progress for all active robots is available. This prevents planning freeze
    /// if planning was previously skipped due to missing progress.
    pub fn handle_progress(&mut self, robot_id: &str, msg: Progress) {
        self.latest_progress.insert(robot_id.to_string(), msg);
    }

    pub fn handle_plan_error(&mut self, robot_id: &str, msg: PlanError) {
        if msg.error.code == PlanError::CODE_PATH_BLOCKED {
            let active_plan_id = self.plan_registry.get_plan(robot_id).map(|p| &p.plan_id);
            if msg.plan_id != PlanId::default() && active_plan_id != Some(&msg.plan_id) {
                rclrs::log_debug!(
                    self.node.logger(),
                    "Ignoring stale CODE_PATH_BLOCKED for robot {} (error plan_version={}, active={:?})",
                    robot_id,
                    msg.plan_id.plan_version,
                    active_plan_id.map(|id| id.plan_version)
                );
                return;
            }
            rclrs::log_warn!(
                self.node.logger(),
                "Received CODE_PATH_BLOCKED for robot {}. Enqueuing replan...",
                robot_id
            );
            if self.active_destinations.contains_key(robot_id) {
                self.pending_replans.insert(robot_id.to_string());
            }
        }
    }

    pub fn take_snapshot(&mut self) -> Option<PlanningSnapshot<P>> {
        // If a planning task is currently running, do not spawn another one
        if self.is_planning {
            return None;
        }

        // If there is no actionable (non-committed) robot in pending_replans,
        // wait until either a non-committed robot requests a replan or a committed
        // robot finishes its action.
        if !self
            .pending_replans
            .iter()
            .any(|robot_id| !self.is_executing_action(robot_id))
        {
            return None;
        }

        rclrs::log!(self.node.logger(), "Need to trigger plan");

        let mut starts = HashMap::new();
        let mut goals = HashMap::new();
        let mut committed_robots = Vec::new();
        for (robot_id, dest) in &self.active_destinations {
            // Make sure we have the latest progress for all robots.
            // Give up if progress for some robots is stale.
            if let Some(progress) = self.latest_progress.get(robot_id) {
                if self.is_executing_action(robot_id) {
                    rclrs::log!(
                        self.node.logger(),
                        "Robot {} is executing an action; excluding it from replanning and marking its occupied path",
                        robot_id
                    );
                    committed_robots.push(robot_id.clone());
                } else {
                    starts.insert(robot_id.clone(), progress.clone());
                    goals.insert(robot_id.clone(), dest.clone());
                }
            } else {
                rclrs::log!(
                    self.node.logger(),
                    "Progress for robot {} is missing or stale. Skipping plan.",
                    robot_id
                );
                return None;
            }
        }

        if goals.is_empty() {
            return None;
        }

        let mut robot_ids: Vec<String> = goals.keys().cloned().collect();
        robot_ids.sort();

        let mut map = (*self.map).clone();
        committed_robots.sort();
        for committed_id in &committed_robots {
            let occupied_path = self.occupied_path_of(committed_id);
            if !occupied_path.is_empty() {
                let radius = self
                    .footprints
                    .lock()
                    .ok()
                    .and_then(|footprints| footprints.get(committed_id).copied())
                    .unwrap_or(0.0);
                map.mark_with_radius(&occupied_path, radius);
                map.committed_paths
                    .push((committed_id.clone(), occupied_path));
            }
        }

        self.planning_session_id += 1;
        let session_id = self.planning_session_id;
        self.current_planning_session = Some(session_id);
        self.is_planning = true;

        let cancellation = Arc::new(std::sync::atomic::AtomicBool::new(false));
        self.current_cancellation = Some(Arc::clone(&cancellation));

        Some(PlanningSnapshot {
            session_id,
            planner: Arc::clone(&self.planner),
            starts,
            goals,
            robot_ids,
            footprints: Arc::clone(&self.footprints),
            map,
            plan_registry: self.plan_registry.clone(),
            cancellation,
        })
    }

    pub fn replan(&mut self) {
        // 1. Check if any planning results have arrived from the background thread
        let results: Vec<PlanResult> = self
            .plan_receiver
            .get_mut()
            .map(|rx| rx.try_iter().collect())
            .unwrap_or_default();
        for result in results {
            match result {
                PlanResult::Success(success) => {
                    if Some(success.session_id) != self.current_planning_session {
                        // Stale planning task result, ignore
                        continue;
                    }
                    self.is_planning = false;
                    self.current_cancellation = None;
                    self.current_planning_session = None;

                    let PlanSuccess { goals, plans, .. } = success;

                    self.plan_registry.record_session_plans(&plans);

                    for (robot_id, plan) in &plans {
                        let mut wp_strs = Vec::new();
                        for (j, wp) in plan.waypoints.iter().enumerate() {
                            let blockers: Vec<String> = wp
                                .departure_blockers
                                .iter()
                                .map(|b| format!("{} progress >= {}", b.name, b.required_progress))
                                .collect();
                            wp_strs.push(format!(
                                "  wp {}: pos {:?}, progress {}, blockers: {:?}",
                                j, wp.position, wp.progress, blockers
                            ));
                        }
                        rclrs::log!(
                            self.node.logger(),
                            "Generated plan with version {} and {} waypoints for robot {}:\n{}",
                            plan.plan_id.plan_version,
                            plan.waypoints.len(),
                            robot_id,
                            wp_strs.join("\n")
                        );

                        // Publish the plans
                        let publisher = match self.plan_publishers.entry(robot_id.clone()) {
                            Entry::Occupied(entry) => entry.into_mut(),
                            Entry::Vacant(entry) => {
                                let topic = format!("{}/plan", robot_id);
                                match self.node.create_publisher::<Plan>(
                                    topic.as_str().transient_local().reliable(),
                                ) {
                                    Ok(pub_) => entry.insert(pub_),
                                    Err(err) => {
                                        rclrs::log_error!(
                                            self.node.logger(),
                                            "Failed to create plan publisher for {}: {:?}",
                                            robot_id,
                                            err
                                        );
                                        continue;
                                    }
                                }
                            }
                        };

                        if let Err(err) = publisher.publish(plan) {
                            rclrs::log_error!(
                                self.node.logger(),
                                "Failed to publish plan for {}: {:?}",
                                robot_id,
                                err
                            );
                        }
                    }

                    for (robot_id, planned_dest) in &goals {
                        if self
                            .active_destinations
                            .get(robot_id)
                            .is_some_and(|active| active.session.uuid == planned_dest.session.uuid)
                        {
                            self.pending_replans.remove(robot_id);
                        }
                    }
                }
                PlanResult::Failure {
                    session_id,
                    error,
                    goals,
                } => {
                    self.handle_plan_failure(session_id, error, goals);
                }
            }
        }

        // 2. Take a planning snapshot if a replan is needed and spawn background planner
        let Some(snapshot) = self.take_snapshot() else {
            return;
        };

        rclrs::log!(self.node.logger(), "Triggering new plan in background");
        let sender_clone = self.plan_sender.clone();
        std::thread::spawn(move || {
            if let Some(result) = snapshot.replan() {
                let _ = sender_clone.send(result);
            }
        });
    }

    fn handle_plan_failure(
        &mut self,
        session_id: u64,
        error: String,
        failed_goals: HashMap<String, Destination>,
    ) {
        if Some(session_id) != self.current_planning_session {
            return;
        }
        self.is_planning = false;
        self.current_cancellation = None;
        self.current_planning_session = None;

        for (robot_id, error_msg) in collect_plan_failure_errors(
            &self.active_destinations,
            &mut self.pending_replans,
            failed_goals,
            &error,
        ) {
            let publisher = match self.destination_error_publishers.entry(robot_id.clone()) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => {
                    let topic = format!("{}/destination/error", robot_id);
                    match self.node.create_publisher::<DestinationError>(
                        topic.as_str().transient_local().reliable(),
                    ) {
                        Ok(pub_) => entry.insert(pub_),
                        Err(err) => {
                            rclrs::log_error!(
                                self.node.logger(),
                                "Failed to create destination error publisher for {}: {:?}",
                                robot_id,
                                err
                            );
                            continue;
                        }
                    }
                }
            };

            if let Err(err) = publisher.publish(&error_msg) {
                rclrs::log_error!(
                    self.node.logger(),
                    "Failed to publish destination error for {}: {:?}",
                    robot_id,
                    err
                );
            }
        }

        rclrs::log_error!(self.node.logger(), "Background planner failed: {}", error);
    }
}

/// Builds `DestinationError` messages for active sessions in `failed_goals` and
/// removes only those reported robots from `pending_replans`, keeping robots
/// that were excluded from the failed snapshot (such as action-executing robots)
/// or received a newer destination session queued for the next replan.
fn collect_plan_failure_errors(
    active_destinations: &HashMap<String, Destination>,
    pending_replans: &mut HashSet<String>,
    failed_goals: HashMap<String, Destination>,
    error: &str,
) -> Vec<(String, DestinationError)> {
    failed_goals
        .into_iter()
        .filter(|(robot_id, destination)| {
            active_destinations
                .get(robot_id)
                .is_some_and(|active| active.session.uuid == destination.session.uuid)
        })
        .map(|(robot_id, destination)| {
            pending_replans.remove(&robot_id);
            let error_msg = DestinationError {
                error: rmf_prototype_msgs::msg::Error {
                    code: DestinationError::CODE_UNREACHABLE,
                    message: error.to_string(),
                    parameters: String::new(),
                },
                session: destination.session,
            };
            (robot_id, error_msg)
        })
        .collect()
}

pub struct RobotPathConnections<P: MapfPlanner> {
    pub _destination_subscription: rclrs::WorkerSubscription<Destination, PlanServer<P>>,
    pub _progress_subscription: rclrs::WorkerSubscription<Progress, PlanServer<P>>,
    pub _plan_error_subscription: rclrs::WorkerSubscription<PlanError, PlanServer<P>>,
}

pub struct DiscoveryServer<P: MapfPlanner> {
    pub node: Node,
    pub active_robots: HashMap<String, RobotPathConnections<P>>,
    pub destinations_worker: rclrs::Worker<PlanServer<P>>,
}

impl<P: MapfPlanner> DiscoveryServer<P> {
    pub fn new(node: Node, destinations_worker: rclrs::Worker<PlanServer<P>>) -> Self {
        Self {
            node,
            active_robots: HashMap::new(),
            destinations_worker,
        }
    }
}

pub struct PathServerRunning<P: MapfPlanner> {
    pub destinations_worker: rclrs::Worker<PlanServer<P>>,
    pub discovery_worker: rclrs::Worker<DiscoveryServer<P>>,
    pub replan_timer: Box<dyn std::any::Any + Send + Sync>,
    pub list_subscription:
        rclrs::WorkerSubscription<rmf_prototype_msgs::msg::ParticipantList, DiscoveryServer<P>>,
    pub discovery_subscription:
        rclrs::WorkerSubscription<rmf_prototype_msgs::msg::ParticipantList, DiscoveryServer<P>>,
    pub map_subscription: rclrs::WorkerSubscription<OccupancyGrid, PlanServer<P>>,
}

pub fn start_path_server<P: MapfPlanner + 'static>(
    node: rclrs::Node,
    planner: P,
) -> Result<PathServerRunning<P>, Box<dyn std::error::Error>> {
    start_path_server_with_site_file(node, planner, None)
}

pub fn start_path_server_with_site_file<P: MapfPlanner + 'static>(
    node: rclrs::Node,
    planner: P,
    site_file: Option<String>,
) -> Result<PathServerRunning<P>, Box<dyn std::error::Error>> {
    let footprints = Arc::new(std::sync::Mutex::new(std::collections::HashMap::new()));
    let footprints_clone = Arc::clone(&footprints);
    let default_radius = planner.default_footprint_radius();

    // Create the Destinations worker
    let plan_server = match site_file {
        Some(path) => PlanServer::with_site_file(node.clone(), planner, footprints, path),
        None => PlanServer::new(node.clone(), planner, footprints),
    };
    let destinations_worker = node.create_worker(plan_server);

    let map_subscription = destinations_worker.create_subscription::<OccupancyGrid, _>(
        "/map".transient_local().reliable(),
        move |server: &mut PlanServer<P>, msg: OccupancyGrid| {
            rclrs::log!(server.node.logger(), "Received map message");
            server.map = Arc::new(Map {
                grid: msg,
                committed_paths: Vec::new(),
            });
        },
    )?;

    // Create a periodic timer on the Destinations worker to trigger replans asynchronously.
    let replan_timer = destinations_worker.create_timer_repeating(
        std::time::Duration::from_millis(100),
        move |server: &mut PlanServer<P>| {
            server.replan();
        },
    )?;

    // Create the Discovery worker (Control Plane), passing a reference to the Destinations worker
    let discovery_worker = node.create_worker(DiscoveryServer::new(
        node.clone(),
        destinations_worker.clone(),
    ));

    let footprints_clone2 = Arc::clone(&footprints_clone);
    let list_subscription = discovery_worker
        .create_subscription::<rmf_prototype_msgs::msg::ParticipantList, _>(
            "/destination/discovery".transient_local().reliable(),
            move |_server: &mut DiscoveryServer<P>,
                  msg: rmf_prototype_msgs::msg::ParticipantList| {
                if let Ok(mut map) = footprints_clone2.lock() {
                    for p in msg.participants {
                        map.entry(p.name).or_insert(default_radius);
                    }
                }
            },
        )?;

    // Subscribe to discovery on the Discovery worker using the shared generic helper
    let discovery_subscription = rmf_participant_discovery::create_discovery_subscription(
        &discovery_worker,
        "/destination/discovery",
        |server: &mut DiscoveryServer<P>, robot_id: &str| {
            if !server.active_robots.contains_key(robot_id) {
                rclrs::log!(
                    server.node.logger(),
                    "Discovered new participant: {}",
                    robot_id
                );

                let destination_error_topic = robot_id.to_string() + "/destination/error";

                // Create the destination error publisher eagerly on discovery so
                // volatile subscribers do not miss the first planning failure.
                match server.node.create_publisher::<DestinationError>(
                    destination_error_topic
                        .as_str()
                        .transient_local()
                        .reliable(),
                ) {
                    Ok(error_pub) => {
                        let register_id = robot_id.to_string();
                        let _ = server.destinations_worker.run(
                            move |dest_server: &mut PlanServer<P>| {
                                dest_server
                                    .destination_error_publishers
                                    .entry(register_id)
                                    .or_insert(error_pub);
                            },
                        );
                    }
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create destination error publisher for {}: {:?}",
                            robot_id,
                            err
                        );
                    }
                }

                let robot_id_clone = robot_id.to_string();
                let destination_topic = robot_id.to_string() + "/destination";

                // Create the subscription on the destinations_worker thread context!
                let destination_sub = match server
                    .destinations_worker
                    .create_subscription::<Destination, _>(
                        destination_topic.as_str().transient_local().reliable(),
                        move |dest_server: &mut PlanServer<P>, dest_msg: Destination| {
                            //rclrs::log!(server.node.logger(), "Received destination for robot");
                            dest_server.handle_destination(&robot_id_clone, dest_msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create destination subscription on DestinationsWorker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let robot_id_clone2 = robot_id.to_string();
                let progress_topic = robot_id.to_string() + "/plan/progress";
                let progress_sub = match server
                    .destinations_worker
                    .create_subscription::<Progress, _>(
                        progress_topic.as_str().transient_local().reliable(),
                        move |dest_server: &mut PlanServer<P>, progress_msg: Progress| {
                            dest_server.handle_progress(&robot_id_clone2, progress_msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create progress subscription on DestinationsWorker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let robot_id_clone3 = robot_id.to_string();
                let plan_error_topic = robot_id.to_string() + "/plan/error";
                let plan_error_sub = match server
                    .destinations_worker
                    .create_subscription::<PlanError, _>(
                        plan_error_topic
                            .as_str()
                            .transient_local()
                            .reliable()
                            .keep_last(1),
                        move |dest_server: &mut PlanServer<P>, error_msg: PlanError| {
                            dest_server.handle_plan_error(&robot_id_clone3, error_msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create plan error subscription on DestinationsWorker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                server.active_robots.insert(
                    robot_id.to_string(),
                    RobotPathConnections {
                        _destination_subscription: destination_sub,
                        _progress_subscription: progress_sub,
                        _plan_error_subscription: plan_error_sub,
                    },
                );
            }
        },
        |server: &mut DiscoveryServer<P>, robot_id: &str| {
            if server.active_robots.remove(robot_id).is_some() {
                rclrs::log!(server.node.logger(), "Participant left: {}", robot_id);
                let leave_id = robot_id.to_string();
                let _ = server
                    .destinations_worker
                    .run(move |dest_server: &mut PlanServer<P>| {
                        dest_server.destination_error_publishers.remove(&leave_id);
                    });
            }
        },
    )?;

    Ok(PathServerRunning {
        destinations_worker,
        discovery_worker,
        replan_timer: Box::new(replan_timer),
        list_subscription,
        discovery_subscription,
        map_subscription,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicBool;

    struct FailingPlanner {
        message: &'static str,
    }

    impl MapfPlanner for FailingPlanner {
        fn plan(
            &self,
            _starts: &HashMap<String, Progress>,
            _goals: &HashMap<String, Destination>,
            _footprints: &HashMap<String, Arc<dyn mapf_post::shape::Shape>>,
            _robot_ids: &[String],
            _map: &Map,
            _cancellation: Arc<AtomicBool>,
        ) -> Result<Vec<Vec<Isometry2<f32>>>, Box<dyn std::error::Error>> {
            Err(Box::<dyn std::error::Error>::from(self.message))
        }
    }

    fn destination_with_session(seed: u8) -> Destination {
        let mut dest = Destination::default();
        dest.session.uuid = [seed; 16];
        dest
    }

    fn make_snapshot<P: MapfPlanner>(
        planner: P,
        session_id: u64,
        goals: HashMap<String, Destination>,
        cancelled: bool,
    ) -> PlanningSnapshot<P> {
        let robot_ids: Vec<String> = goals.keys().cloned().collect();
        let starts: HashMap<String, Progress> = robot_ids
            .iter()
            .map(|id| (id.clone(), Progress::default()))
            .collect();
        PlanningSnapshot {
            session_id,
            planner: Arc::new(planner),
            starts,
            goals,
            robot_ids,
            footprints: Arc::new(std::sync::Mutex::new(HashMap::new())),
            map: Map::default(),
            plan_registry: PlanRegistry::default(),
            cancellation: Arc::new(AtomicBool::new(cancelled)),
        }
    }

    #[test]
    fn snapshot_replan_returns_failure_with_goals_and_display_error() {
        let mut goals = HashMap::new();
        goals.insert("robot_a".to_string(), destination_with_session(1));
        let snapshot = make_snapshot(
            FailingPlanner {
                message: "PIBT failed to solve",
            },
            7,
            goals,
            false,
        );

        match snapshot.replan() {
            Some(PlanResult::Failure {
                session_id,
                error,
                goals,
            }) => {
                assert_eq!(session_id, 7);
                assert_eq!(error, "PIBT failed to solve");
                assert_eq!(goals.get("robot_a").unwrap().session.uuid, [1; 16]);
            }
            _ => panic!("expected PlanResult::Failure"),
        }
    }

    #[test]
    fn snapshot_replan_returns_none_when_cancelled() {
        let mut goals = HashMap::new();
        goals.insert("robot_a".to_string(), destination_with_session(1));
        let snapshot = make_snapshot(
            FailingPlanner {
                message: "should not run",
            },
            3,
            goals,
            true,
        );

        assert!(snapshot.replan().is_none());
    }

    #[test]
    fn collect_plan_failure_errors_reports_active_and_preserves_other_pending() {
        let mut active = HashMap::new();
        active.insert("robot_a".to_string(), destination_with_session(1));
        active.insert("robot_b".to_string(), destination_with_session(9));
        active.insert("robot_c".to_string(), destination_with_session(3));

        let mut pending = HashSet::from([
            "robot_a".to_string(),
            "robot_b".to_string(),
            "robot_c".to_string(),
        ]);

        let mut failed = HashMap::new();
        failed.insert("robot_a".to_string(), destination_with_session(1));
        // Superseded session for robot_b; robot_c was excluded from this snapshot.
        failed.insert("robot_b".to_string(), destination_with_session(2));

        let errors =
            collect_plan_failure_errors(&active, &mut pending, failed, "PIBT failed to solve");
        assert_eq!(errors.len(), 1);
        let (robot_id, msg) = &errors[0];
        assert_eq!(robot_id, "robot_a");
        assert_eq!(msg.error.code, DestinationError::CODE_UNREACHABLE);
        assert_eq!(msg.error.message, "PIBT failed to solve");
        assert_eq!(msg.session.uuid, [1; 16]);
        assert!(!pending.contains("robot_a"));
        assert!(pending.contains("robot_b"));
        assert!(pending.contains("robot_c"));
    }

    struct CyclicRotationPlanner;

    impl MapfPlanner for CyclicRotationPlanner {
        fn plan(
            &self,
            _starts: &HashMap<String, Progress>,
            _goals: &HashMap<String, Destination>,
            _footprints: &HashMap<String, Arc<dyn mapf_post::shape::Shape>>,
            robot_ids: &[String],
            _map: &Map,
            _cancellation: Arc<AtomicBool>,
        ) -> Result<Vec<Vec<Isometry2<f32>>>, Box<dyn std::error::Error>> {
            let pose = |x: f32, y: f32| Isometry2::new(mapf_post::na::Vector2::new(x, y), 0.0);
            let paths = robot_ids
                .iter()
                .map(|id| match id.as_str() {
                    "robot_0" => vec![pose(0.0, 0.0), pose(0.0, 1.0)],
                    "robot_1" => vec![pose(0.0, 1.0), pose(1.0, 1.0)],
                    "robot_2" => vec![pose(1.0, 1.0), pose(1.0, 0.0)],
                    "robot_3" => vec![pose(1.0, 0.0), pose(0.0, 0.0)],
                    other => panic!("unexpected robot_id: {other}"),
                })
                .collect();
            Ok(paths)
        }
    }

    #[test]
    fn snapshot_replan_rejects_cyclic_plan_from_mock_planner() {
        let mut goals = HashMap::new();
        let mut footprints: HashMap<String, f32> = HashMap::new();
        for i in 0..4 {
            let id = format!("robot_{i}");
            goals.insert(id.clone(), destination_with_session((i + 1) as u8));
            footprints.insert(id, 0.49);
        }
        let mut snapshot = make_snapshot(CyclicRotationPlanner, 42, goals, false);
        snapshot.footprints = Arc::new(std::sync::Mutex::new(footprints));

        match snapshot.replan() {
            Some(PlanResult::Failure {
                session_id,
                error,
                goals,
            }) => {
                assert_eq!(session_id, 42);
                assert!(
                    error.contains("Traffic dependency cycle"),
                    "unexpected error: {error}"
                );
                assert_eq!(goals.len(), 4);
            }
            Some(PlanResult::Success(_)) => {
                panic!("expected cyclic plan to fail, but replan succeeded")
            }
            None => panic!("expected PlanResult::Failure, got None"),
        }
    }
}
