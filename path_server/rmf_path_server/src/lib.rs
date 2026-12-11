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
        msg::{
            Destination, Plan, PlanError, PlanId, ProcessError, ProcessId, ProcessProgress,
            ProcessSpec, Progress,
        },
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
    Failure { session_id: u64, error: String },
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
            for id in &self.robot_ids {
                map.entry(id.clone())
                    .or_insert_with(|| Arc::new(mapf_post::shape::Ball::new(0.49)));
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
                // TODO(arjoc): publish an error on the {robot}/destination/errors
                return Some(PlanResult::Failure {
                    session_id: self.session_id,
                    error: format!("{:?}", err),
                });
            }
        };

        if self.cancellation.load(std::sync::atomic::Ordering::Relaxed) {
            return None;
        }

        let (plans, mapf_result, traffic_dependencies) = self.plan_registry.build_session_plans(
            &basic_plan,
            &self.goals,
            &self.robot_ids,
            &footprints_map,
            1.0,
        );

        if self.cancellation.load(std::sync::atomic::Ordering::Relaxed) {
            return None;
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
    pub latest_process_progress: HashMap<String, ProcessProgress>,
    pub halted_robots: HashSet<String>,
    pub node: Node,
    pub pending_replans: HashSet<String>,
    pub planner: Arc<P>,
    pub plan_publishers: HashMap<String, rclrs::Publisher<Plan>>,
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
            latest_process_progress: HashMap::new(),
            halted_robots: HashSet::new(),
            node,
            pending_replans: HashSet::new(),
            planner: Arc::new(planner),
            plan_publishers: HashMap::new(),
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

    fn process_on_error_policy(&self, robot_id: &str, process_id: &ProcessId) -> u8 {
        self.plan_registry
            .get_plan(robot_id)
            .filter(|p| p.plan_id == process_id.plan_id)
            .and_then(|p| p.waypoints.get(process_id.waypoint_id as usize))
            .map(|wp| {
                if process_id.phase == ProcessId::PHASE_ARRIVAL {
                    wp.arrival_process.on_error
                } else {
                    wp.departure_process.on_error
                }
            })
            .unwrap_or(ProcessSpec::ON_ERROR_CANCEL_TRAJECTORY)
    }

    pub fn is_executing_process(&self, robot_id: &str) -> bool {
        if let Some(pp) = self.latest_process_progress.get(robot_id) {
            if pp.status == ProcessProgress::STATUS_RUNNING {
                return true;
            }
            let arrival_bypassed = pp.status == ProcessProgress::STATUS_FAILED
                && self.process_on_error_policy(robot_id, &pp.process_id)
                    == ProcessSpec::ON_ERROR_CONTINUE;
            // Also keep replans blocked in the brief handoff between PHASE_ARRIVAL
            // completing (or being bypassed via ON_ERROR_CONTINUE) and PHASE_DEPARTURE
            // starting on the same waypoint.
            if (pp.status == ProcessProgress::STATUS_SUCCEEDED || arrival_bypassed)
                && pp.process_id.phase == ProcessId::PHASE_ARRIVAL
                && self
                    .plan_registry
                    .get_plan(robot_id)
                    .filter(|p| p.plan_id == pp.process_id.plan_id)
                    .and_then(|p| p.waypoints.get(pp.process_id.waypoint_id as usize))
                    .is_some_and(|wp| !wp.departure_process.body.is_empty())
            {
                return true;
            }
        }
        let Some(progress) = self.latest_progress.get(robot_id) else {
            return false;
        };
        self.plan_registry.is_executing_action(robot_id, progress)
    }

    pub fn has_failed_process(&self, robot_id: &str) -> bool {
        self.halted_robots.contains(robot_id)
            || self
                .latest_process_progress
                .get(robot_id)
                .is_some_and(|pp| {
                    pp.status == ProcessProgress::STATUS_FAILED
                        && self.process_on_error_policy(robot_id, &pp.process_id)
                            != ProcessSpec::ON_ERROR_CONTINUE
                })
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
            self.halted_robots.remove(robot_id);
            if self
                .latest_process_progress
                .get(robot_id)
                .is_some_and(|pp| pp.status != ProcessProgress::STATUS_RUNNING)
            {
                self.latest_process_progress.remove(robot_id);
            }
            self.active_destinations.insert(robot_id.to_owned(), msg);
            self.pending_replans.insert(robot_id.to_owned());
            if !self.is_executing_process(robot_id) {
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

    pub fn handle_process_progress(&mut self, robot_id: &str, msg: ProcessProgress) {
        if msg.status == ProcessProgress::STATUS_FAILED
            && self.process_on_error_policy(robot_id, &msg.process_id)
                != ProcessSpec::ON_ERROR_CONTINUE
        {
            self.pending_replans.remove(robot_id);
        }
        self.latest_process_progress
            .insert(robot_id.to_string(), msg);
    }

    pub fn handle_plan_error(&mut self, robot_id: &str, msg: PlanError) {
        let active_plan_id = self.plan_registry.get_plan(robot_id).map(|p| &p.plan_id);
        if msg.plan_id != PlanId::default() && active_plan_id != Some(&msg.plan_id) {
            rclrs::log_debug!(
                self.node.logger(),
                "Ignoring stale PlanError (code={}) for robot {} (error plan_version={}, active={:?})",
                msg.error.code,
                robot_id,
                msg.plan_id.plan_version,
                active_plan_id.map(|id| id.plan_version)
            );
            return;
        }
        if msg.error.code == PlanError::CODE_PATH_BLOCKED {
            rclrs::log_warn!(
                self.node.logger(),
                "Received CODE_PATH_BLOCKED for robot {}. Enqueuing replan...",
                robot_id
            );
            if self.active_destinations.contains_key(robot_id) {
                self.pending_replans.insert(robot_id.to_string());
            }
        } else if msg.error.code == rmf_prototype_msgs::msg::Error::CODE_UNSPECIFIED_ERROR
            || msg.error.code == ProcessError::CODE_UNSUPPORTED
            || msg.error.code == ProcessError::CODE_PARSE_ERROR
            || msg.error.code == ProcessError::CODE_EXECUTION_FAILED
            || msg.error.code == ProcessError::CODE_PROGRESS_TIMEOUT
        {
            rclrs::log_warn!(
                self.node.logger(),
                "Received non-recoverable PlanError (code={}) for robot {}: '{}'. Halting replans for current session.",
                msg.error.code,
                robot_id,
                msg.error.message
            );
            self.pending_replans.remove(robot_id);
            self.halted_robots.insert(robot_id.to_string());
        } else {
            rclrs::log_warn!(
                self.node.logger(),
                "Received unhandled PlanError (code={}) for robot {}: '{}'. Ignoring.",
                msg.error.code,
                robot_id,
                msg.error.message
            );
        }
    }

    pub fn take_snapshot(&mut self) -> Option<PlanningSnapshot<P>> {
        // If a planning task is currently running, do not spawn another one
        if self.is_planning {
            return None;
        }

        // If there is no actionable (non-committed) robot in pending_replans,
        // wait until either a non-committed robot requests a replan or a committed
        // robot finishes its process.
        if !self.pending_replans.iter().any(|robot_id| {
            !self.is_executing_process(robot_id) && !self.has_failed_process(robot_id)
        }) {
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
                if self.is_executing_process(robot_id) || self.has_failed_process(robot_id) {
                    rclrs::log!(
                        self.node.logger(),
                        "Robot {} is executing or halted on a process; excluding it from replanning and marking its occupied path",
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
                PlanResult::Failure { session_id, error } => {
                    // TODO(arjoc): Publish error message
                    if Some(session_id) != self.current_planning_session {
                        continue;
                    }
                    self.is_planning = false;
                    self.current_cancellation = None;
                    self.current_planning_session = None;
                    let committed: HashSet<String> = self
                        .pending_replans
                        .iter()
                        .filter(|robot_id| self.is_executing_process(robot_id))
                        .cloned()
                        .collect();
                    self.pending_replans = committed;

                    rclrs::log_error!(self.node.logger(), "Background planner failed: {}", error);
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
}

pub struct RobotPathConnections<P: MapfPlanner> {
    pub _destination_subscription: rclrs::WorkerSubscription<Destination, PlanServer<P>>,
    pub _progress_subscription: rclrs::WorkerSubscription<Progress, PlanServer<P>>,
    pub _process_progress_subscription: rclrs::WorkerSubscription<ProcessProgress, PlanServer<P>>,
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
                        map.insert(p.name, 0.49);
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

                let robot_id_clone = robot_id.to_string();
                let destination_topic = robot_id.to_string() + "/destination";
                let progress_topic = robot_id.to_string() + "/plan/progress";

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

                let robot_id_clone4 = robot_id.to_string();
                let process_progress_topic = robot_id.to_string() + "/plan/process/progress";
                let process_progress_sub = match server
                    .destinations_worker
                    .create_subscription::<ProcessProgress, _>(
                        process_progress_topic.as_str().transient_local().reliable(),
                        move |dest_server: &mut PlanServer<P>,
                              process_progress_msg: ProcessProgress| {
                            dest_server
                                .handle_process_progress(&robot_id_clone4, process_progress_msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create process progress subscription on DestinationsWorker for {}: {:?}",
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
                        _process_progress_subscription: process_progress_sub,
                        _plan_error_subscription: plan_error_sub,
                    },
                );
            }
        },
        |server: &mut DiscoveryServer<P>, robot_id: &str| {
            if server.active_robots.remove(robot_id).is_some() {
                rclrs::log!(server.node.logger(), "Participant left: {}", robot_id);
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
