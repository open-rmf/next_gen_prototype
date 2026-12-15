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

use mapf_post::{
    na::{Isometry2, Vector2},
    shape::{Ball, Shape},
    MapfResult, SemanticPlan, SemanticWaypoint, Trajectory,
};
use ros_env::{
    builtin_interfaces,
    rmf_prototype_msgs::msg::{
        Destination, DestinationConstraints, Plan, PlanId, ProcessSpec, Progress, Region,
        TargetNode, TargetOrientation, TargetRegion, TrafficDependency, Waypoint,
    },
};
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    path::Path,
    sync::Arc,
};

#[derive(Clone, Debug, PartialEq)]
pub struct KnownDock {
    pub id: String,
    pub location_key: Option<i64>,
    pub anchor_key: Option<i64>,
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
    pub staging_x: f32,
    pub staging_y: f32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct KnownLocation {
    pub id: String,
    pub location_key: Option<i64>,
    pub anchor_key: Option<i64>,
    pub x: f32,
    pub y: f32,
    pub arrival_process: ProcessSpec,
    pub departure_process: ProcessSpec,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct DockRegistry {
    pub docks: Vec<KnownDock>,
    pub locations: Vec<KnownLocation>,
}

impl DockRegistry {
    pub fn new(docks: Vec<KnownDock>) -> Self {
        Self {
            docks,
            locations: Vec::new(),
        }
    }

    pub fn from_site_file<P: AsRef<Path>>(path: P) -> Result<Self, String> {
        let content = std::fs::read_to_string(path.as_ref()).map_err(|e| {
            format!(
                "Failed to read site_file '{}': {e}",
                path.as_ref().display()
            )
        })?;
        Self::from_site_json_str(&content)
    }

    pub fn from_site_json_str(json_str: &str) -> Result<Self, String> {
        let root: serde_json::Value =
            serde_json::from_str(json_str).map_err(|e| format!("Invalid site JSON: {e}"))?;

        fn extract_anchor_xy(val: &serde_json::Value) -> Option<(f32, f32)> {
            if let Some(arr) = val.as_array() {
                if arr.len() >= 2 {
                    return Some((arr[0].as_f64()? as f32, arr[1].as_f64()? as f32));
                }
            }
            if let Some(t2d) = val.get("Translate2D").and_then(|v| v.as_array()) {
                if t2d.len() >= 2 {
                    return Some((t2d[0].as_f64()? as f32, t2d[1].as_f64()? as f32));
                }
            }
            None
        }

        let mut anchors: HashMap<String, (f32, f32)> = HashMap::new();
        if let Some(top_anchors) = root.get("anchors").and_then(|v| v.as_object()) {
            for (id, pose) in top_anchors {
                if let Some(xy) = extract_anchor_xy(pose) {
                    anchors.insert(id.clone(), xy);
                }
            }
        }
        if let Some(levels) = root.get("levels").and_then(|v| v.as_object()) {
            for level in levels.values() {
                if let Some(level_anchors) = level.get("anchors").and_then(|v| v.as_object()) {
                    for (id, pose) in level_anchors {
                        if let Some(xy) = extract_anchor_xy(pose) {
                            anchors.insert(id.clone(), xy);
                        }
                    }
                }
            }
        }

        let val_to_id = |v: &serde_json::Value| -> Option<String> {
            if let Some(s) = v.as_str() {
                Some(s.to_string())
            } else {
                v.as_u64()
                    .map(|n| n.to_string())
                    .or_else(|| v.as_i64().map(|n| n.to_string()))
            }
        };

        let mut neighbors: HashMap<String, Vec<(f32, f32)>> = HashMap::new();
        let mut docks: Vec<KnownDock> = Vec::new();
        let mut parsed_locations: Vec<KnownLocation> = Vec::new();

        let extract_process = |val: &serde_json::Value| -> ProcessSpec {
            if let Some(s) = val.as_str() {
                ProcessSpec {
                    executor_type: if s.trim().is_empty() {
                        String::new()
                    } else {
                        "crossflow".to_string()
                    },
                    body: s.to_string(),
                    interruptible: false,
                    ..Default::default()
                }
            } else if let Some(obj) = val.as_object() {
                if obj.contains_key("body") {
                    let executor_type = obj
                        .get("executor_type")
                        .and_then(|v| v.as_str())
                        .unwrap_or("crossflow")
                        .to_string();
                    let body = match obj.get("body") {
                        Some(serde_json::Value::String(s)) => s.clone(),
                        Some(other) if !other.is_null() => {
                            serde_json::to_string(other).unwrap_or_default()
                        }
                        _ => String::new(),
                    };
                    let interruptible = obj
                        .get("interruptible")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false);
                    let on_error = match obj.get("on_error") {
                        Some(serde_json::Value::Number(n)) => n.as_u64().unwrap_or(0) as u8,
                        Some(serde_json::Value::String(s)) => match s.to_ascii_uppercase().as_str()
                        {
                            "CONTINUE" | "ON_ERROR_CONTINUE" => ProcessSpec::ON_ERROR_CONTINUE,
                            _ => ProcessSpec::ON_ERROR_CANCEL_TRAJECTORY,
                        },
                        _ => ProcessSpec::ON_ERROR_CANCEL_TRAJECTORY,
                    };
                    let progress_timeout = obj
                        .get("progress_timeout_sec")
                        .and_then(|v| v.as_f64())
                        .filter(|&s| s.is_finite() && s > 0.0)
                        .map(|s| builtin_interfaces::msg::Duration {
                            sec: s.trunc() as i32,
                            nanosec: (s.fract() * 1_000_000_000.0) as u32,
                        })
                        .unwrap_or_default();
                    ProcessSpec {
                        executor_type,
                        body,
                        interruptible,
                        on_error,
                        progress_timeout,
                    }
                } else {
                    ProcessSpec {
                        executor_type: "crossflow".to_string(),
                        body: serde_json::to_string(val).unwrap_or_default(),
                        interruptible: false,
                        ..Default::default()
                    }
                }
            } else {
                ProcessSpec::default()
            }
        };

        let guided = root.get("navigation").and_then(|n| n.get("guided"));
        if let Some(lanes) = guided
            .and_then(|g| g.get("lanes"))
            .and_then(|l| l.as_object())
        {
            for lane_data in lanes.values() {
                let endpoints =
                    if let Some(arr) = lane_data.get("anchors").and_then(|v| v.as_array()) {
                        if arr.len() >= 2 {
                            val_to_id(&arr[0]).zip(val_to_id(&arr[1]))
                        } else {
                            None
                        }
                    } else {
                        lane_data
                            .get("left")
                            .and_then(val_to_id)
                            .zip(lane_data.get("right").and_then(val_to_id))
                    };

                let Some((left_id, right_id)) = endpoints else {
                    continue;
                };
                let (Some(&left_xy), Some(&right_xy)) =
                    (anchors.get(&left_id), anchors.get(&right_id))
                else {
                    continue;
                };

                neighbors.entry(left_id.clone()).or_default().push(right_xy);
                neighbors.entry(right_id.clone()).or_default().push(left_xy);
            }
        }

        if let Some(locations) = guided
            .and_then(|g| g.get("locations"))
            .and_then(|l| l.as_object())
        {
            for (loc_id, loc_data) in locations {
                let Some(anchor_id) = loc_data.get("anchor").and_then(val_to_id) else {
                    continue;
                };
                let Some(&(x, y)) = anchors.get(&anchor_id) else {
                    continue;
                };
                let default_name = format!("location_{loc_id}");
                let name = loc_data
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or(&default_name)
                    .to_string();

                let arrival_process = loc_data
                    .get("arrival_process")
                    .map(&extract_process)
                    .unwrap_or_default();
                let departure_process = loc_data
                    .get("departure_process")
                    .map(&extract_process)
                    .unwrap_or_default();

                parsed_locations.push(KnownLocation {
                    id: name.clone(),
                    location_key: loc_id.parse::<i64>().ok(),
                    anchor_key: anchor_id.parse::<i64>().ok(),
                    x,
                    y,
                    arrival_process,
                    departure_process,
                });

                let mut is_parking_spot = false;
                if let Some(tags) = loc_data.get("tags").and_then(|v| v.as_array()) {
                    for tag in tags {
                        if tag.as_str() == Some("ParkingSpot") || tag.get("ParkingSpot").is_some() {
                            is_parking_spot = true;
                        }
                    }
                }
                if is_parking_spot {
                    continue;
                }

                let Some(anchor_neighbors) = neighbors.get(&anchor_id) else {
                    continue;
                };
                if anchor_neighbors.len() != 1 {
                    continue;
                }
                let (staging_x, staging_y) = anchor_neighbors[0];
                let yaw = (y - staging_y).atan2(x - staging_x);

                if docks
                    .iter()
                    .any(|d| d.id.eq_ignore_ascii_case(&name) || (d.x - x).hypot(d.y - y) < 1e-3)
                {
                    continue;
                }

                docks.push(KnownDock {
                    id: name,
                    location_key: loc_id.parse::<i64>().ok(),
                    anchor_key: anchor_id.parse::<i64>().ok(),
                    x,
                    y,
                    yaw,
                    staging_x,
                    staging_y,
                });
            }
        }

        Ok(Self {
            docks,
            locations: parsed_locations,
        })
    }

    pub fn match_by_id(&self, id: &str) -> Option<KnownDock> {
        self.docks
            .iter()
            .find(|d| d.id.eq_ignore_ascii_case(id))
            .cloned()
    }

    pub fn match_target_node(&self, node: &TargetNode) -> Option<KnownDock> {
        if let Some(name_seq) = node.key.name.first() {
            let name_str = name_seq.to_string();
            if let Some(dock) = self.match_by_id(&name_str) {
                return Some(dock);
            }
        }
        if let Some(&key_id) = node.key.key.first() {
            if let Some(dock) = self
                .docks
                .iter()
                .find(|d| d.location_key == Some(key_id) || d.anchor_key == Some(key_id))
            {
                return Some(dock.clone());
            }
        }
        None
    }

    pub fn match_target_nodes(&self, nodes: &[TargetNode]) -> Option<KnownDock> {
        for node in nodes {
            if let Some(dock) = self.match_target_node(node) {
                return Some(dock);
            }
        }
        None
    }

    pub fn match_by_position(&self, x: f32, y: f32, tolerance: f32) -> Option<KnownDock> {
        self.docks
            .iter()
            .find(|d| (d.x - x).hypot(d.y - y) <= tolerance)
            .cloned()
    }

    pub fn match_location_by_id(&self, id: &str) -> Option<KnownLocation> {
        self.locations
            .iter()
            .find(|l| l.id.eq_ignore_ascii_case(id))
            .cloned()
    }

    pub fn match_location_by_node(&self, node: &TargetNode) -> Option<KnownLocation> {
        if let Some(name_seq) = node.key.name.first() {
            let name_str = name_seq.to_string();
            if let Some(loc) = self.match_location_by_id(&name_str) {
                return Some(loc);
            }
        }
        if let Some(&key_id) = node.key.key.first() {
            if let Some(loc) = self
                .locations
                .iter()
                .find(|l| l.location_key == Some(key_id) || l.anchor_key == Some(key_id))
            {
                return Some(loc.clone());
            }
        }
        None
    }

    pub fn match_location_by_nodes(&self, nodes: &[TargetNode]) -> Option<KnownLocation> {
        for node in nodes {
            if let Some(loc) = self.match_location_by_node(node) {
                return Some(loc);
            }
        }
        None
    }

    pub fn match_location_by_position(
        &self,
        x: f32,
        y: f32,
        tolerance: f32,
    ) -> Option<KnownLocation> {
        self.locations
            .iter()
            .find(|l| (l.x - x).hypot(l.y - y) <= tolerance)
            .cloned()
    }
}

struct CollatedAgent {
    robot_id: String,
    plan_id: PlanId,
    /// For each global step `t`, the local waypoint index `wp_idx` of `plan`
    /// that the robot occupies at step `t`.
    step_to_local_wp: Vec<usize>,
    /// Global step index at which the robot's active trajectory finishes
    /// (any steps after this are stationary end-of-plan padding).
    active_end_step: usize,
    poses: Vec<Isometry2<f32>>,
}

fn push_or_max_blocker(blockers: &mut Vec<TrafficDependency>, dep: TrafficDependency) {
    if let Some(existing) = blockers
        .iter_mut()
        .find(|b| b.name == dep.name && b.plan_id == dep.plan_id)
    {
        if dep.required_progress > existing.required_progress {
            existing.required_progress = dep.required_progress;
        }
    } else {
        blockers.push(dep);
    }
}

/// Manages active [`Plan`]s, computes [`PlanId`] versions, answers plan-occupancy
/// queries, and collates retained plans via DFS over [`TrafficDependency`] edges
/// so [`mapf_post::mapf_post`] can compute [`TrafficDependency`] blockers across plans.
#[derive(Clone, Debug, Default)]
pub struct PlanRegistry {
    /// Active plans keyed by robot ID.
    active_plans: BTreeMap<String, Plan>,
    /// Optional dock registry loaded from a `.site.json` file.
    pub dock_registry: DockRegistry,
}

impl PlanRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_dock_registry(dock_registry: DockRegistry) -> Self {
        Self {
            active_plans: BTreeMap::new(),
            dock_registry,
        }
    }

    pub fn set_dock_registry(&mut self, dock_registry: DockRegistry) {
        self.dock_registry = dock_registry;
    }

    /// Returns the currently active [`Plan`] for `robot_id`, if any.
    pub fn get_plan(&self, robot_id: &str) -> Option<&Plan> {
        self.active_plans.get(robot_id)
    }

    /// Returns the currently active [`PlanId`] for `robot_id`, if any.
    pub fn get_plan_id(&self, robot_id: &str) -> Option<&PlanId> {
        self.get_plan(robot_id).map(|plan| &plan.plan_id)
    }

    /// Computes the next [`PlanId`] for `robot_id` given its target `dest`.
    /// Increments `plan_version` if `dest.session.uuid` matches the robot's
    /// active plan, or starts at version `0` for a new destination session.
    pub fn next_plan_id(&self, robot_id: &str, dest: &Destination) -> PlanId {
        let new_version = match self.get_plan_id(robot_id) {
            Some(p_id) if p_id.destination_session.uuid == dest.session.uuid => {
                p_id.plan_version + 1
            }
            _ => 0,
        };

        PlanId {
            destination_session: dest.session.clone(),
            plan_version: new_version,
        }
    }

    /// Records a newly generated `plan` for `robot_id`, replacing any older plan.
    pub fn insert_plan(&mut self, robot_id: String, plan: Plan) {
        self.active_plans.insert(robot_id, plan);
    }

    /// Records all plans produced in a planning session.
    pub fn record_session_plans(&mut self, plans: &HashMap<String, Plan>) {
        for (robot_id, plan) in plans {
            self.insert_plan(robot_id.clone(), plan.clone());
        }
    }

    /// Removes a robot and its active plan from the registry.
    pub fn remove_robot(&mut self, robot_id: &str) {
        self.active_plans.remove(robot_id);
    }

    /// Returns true if `robot_id` is currently executing a fleet-level action (such as
    /// docking or undocking) according to `progress` and its active plan.
    pub fn is_executing_action(&self, robot_id: &str, progress: &Progress) -> bool {
        if progress.mode == Progress::MODE_ACTION {
            return true;
        }
        if let Some(plan) = self.get_plan(robot_id) {
            let wp_has_dock = |wp: &Waypoint| -> bool {
                self.dock_registry
                    .match_target_nodes(&wp.arrival_constraints.nodes)
                    .is_some()
            };
            let wp0_is_undock = plan.waypoints.len() >= 2 && {
                let start_pos = plan.waypoints[0].position;
                let next_pos = plan.waypoints[1].position;
                (next_pos[0] - start_pos[0]).hypot(next_pos[1] - start_pos[1]) > 1e-3
                    && (self
                        .dock_registry
                        .match_target_nodes(&plan.waypoints[0].arrival_constraints.nodes)
                        .is_some()
                        || self
                            .dock_registry
                            .match_by_position(start_pos[0], start_pos[1], 0.45)
                            .is_some())
            };

            if progress.mode != Progress::MODE_IDLE {
                if let Some(wp) = plan.waypoints.get(progress.target_waypoint as usize) {
                    if wp_has_dock(wp) {
                        return true;
                    }
                }
                if progress.reached_waypoint == 0 && wp0_is_undock {
                    return true;
                }
            } else if progress.plan_id != plan.plan_id {
                // Before the robot has reported Progress for the newly generated plan,
                // block replans if the very first transition (wp 0 -> wp 1) is a dock/undock action.
                if wp0_is_undock {
                    return true;
                }
                if plan.waypoints.len() == 2 && plan.waypoints.get(1).is_some_and(wp_has_dock) {
                    return true;
                }
            }
        }
        false
    }

    /// Returns the polyline path (`[reached_waypoint, current_pose, target_waypoint]`)
    /// currently occupied by `robot_id` based on `progress` and its active plan.
    pub fn occupied_path_of(&self, robot_id: &str, progress: &Progress) -> Vec<[f32; 2]> {
        let current_pos = [
            progress.pose.pose.position.x as f32,
            progress.pose.pose.position.y as f32,
        ];
        let mut path = Vec::new();
        if let Some(plan) = self.get_plan(robot_id) {
            if progress.plan_id != plan.plan_id && plan.waypoints.len() >= 2 {
                path.push(plan.waypoints[0].position);
                path.push(current_pos);
                path.push(plan.waypoints[1].position);
                return path;
            }
            if let Some(reached_wp) = plan.waypoints.get(progress.reached_waypoint as usize) {
                path.push(reached_wp.position);
            }
            path.push(current_pos);
            if let Some(target_wp) = plan.waypoints.get(progress.target_waypoint as usize) {
                path.push(target_wp.position);
            }
        } else {
            path.push(current_pos);
        }
        path
    }

    fn required_waypoint_index(plan: &Plan, required_progress: f32) -> usize {
        if plan.waypoints.is_empty() {
            return 0;
        }
        if plan.waypoints.last().is_some_and(|w| w.progress > 0.0) {
            plan.waypoints
                .iter()
                .position(|w| w.progress + 1e-4 >= required_progress)
                .unwrap_or(plan.waypoints.len() - 1)
        } else {
            (required_progress.round().max(0.0) as usize).min(plan.waypoints.len() - 1)
        }
    }

    fn resolve_retained_waypoint(
        robot: &str,
        wp_idx: usize,
        retained_plans: &BTreeMap<String, &Plan>,
        memo: &mut HashMap<(String, usize), (usize, usize)>,
        visiting: &mut HashSet<(String, usize)>,
    ) -> (usize, usize) {
        let key = (robot.to_string(), wp_idx);
        if let Some(&times) = memo.get(&key) {
            return times;
        }
        if !visiting.insert(key.clone()) {
            return (0, 0);
        }

        let arrival = if wp_idx == 0 {
            0
        } else {
            let (_prev_arr, prev_dep) =
                Self::resolve_retained_waypoint(robot, wp_idx - 1, retained_plans, memo, visiting);
            prev_dep + 1
        };

        let mut departure = arrival;
        if let Some(plan) = retained_plans.get(robot) {
            if let Some(wp) = plan.waypoints.get(wp_idx) {
                for blocker in &wp.departure_blockers {
                    if let Some(blocker_plan) = retained_plans.get(&blocker.name) {
                        if blocker_plan.plan_id == blocker.plan_id
                            && !blocker_plan.waypoints.is_empty()
                        {
                            let dep_wp_idx = Self::required_waypoint_index(
                                blocker_plan,
                                blocker.required_progress,
                            );
                            let (blocker_arrival, _blocker_departure) =
                                Self::resolve_retained_waypoint(
                                    &blocker.name,
                                    dep_wp_idx,
                                    retained_plans,
                                    memo,
                                    visiting,
                                );
                            departure = departure.max(blocker_arrival);
                        }
                    }
                }
            }
        }

        visiting.remove(&key);
        memo.insert(key, (arrival, departure));
        (arrival, departure)
    }

    /// Reconstructs the timeline of retained active plans via DFS over their
    /// `departure_blockers`, appends the newly planned cohort (`basic_plan` for
    /// `robot_ids`), and runs [`mapf_post::mapf_post`] to compute both intra-plan
    /// and cross-plan [`TrafficDependency`] blockers.
    pub fn build_session_plans(
        &self,
        basic_plan: &[Vec<Isometry2<f32>>],
        goals: &HashMap<String, Destination>,
        robot_ids: &[String],
        footprints: &HashMap<String, Arc<dyn Shape>>,
        timestep: f32,
    ) -> (HashMap<String, Plan>, MapfResult, SemanticPlan) {
        let mut collated_agents: Vec<CollatedAgent> = Vec::new();

        // 1. Reconstruct retained active plans using DFS over their departure_blockers.
        let retained_plans: BTreeMap<String, &Plan> = self
            .active_plans
            .iter()
            .filter(|(r_id, plan)| {
                !plan.waypoints.is_empty() && !robot_ids.iter().any(|id| id == *r_id)
            })
            .map(|(r_id, plan)| (r_id.clone(), plan))
            .collect();

        let mut memo: HashMap<(String, usize), (usize, usize)> = HashMap::new();
        let mut visiting: HashSet<(String, usize)> = HashSet::new();
        for (robot_id, plan) in &retained_plans {
            for wp_idx in 0..plan.waypoints.len() {
                Self::resolve_retained_waypoint(
                    robot_id,
                    wp_idx,
                    &retained_plans,
                    &mut memo,
                    &mut visiting,
                );
            }
        }

        for (robot_id, plan) in &retained_plans {
            let mut poses = Vec::new();
            let mut step_to_local_wp = Vec::new();
            for (wp_idx, wp) in plan.waypoints.iter().enumerate() {
                let (arr, dep) = memo
                    .get(&(robot_id.clone(), wp_idx))
                    .copied()
                    .unwrap_or((poses.len(), poses.len()));
                let hold_steps = dep.saturating_sub(arr) + 1;
                let pose = Isometry2::new(Vector2::new(wp.position[0], wp.position[1]), 0.0);
                poses.extend(std::iter::repeat_n(pose, hold_steps));
                step_to_local_wp.extend(std::iter::repeat_n(wp_idx, hold_steps));
            }
            let active_end_step = poses.len().saturating_sub(1);
            collated_agents.push(CollatedAgent {
                robot_id: robot_id.clone(),
                plan_id: plan.plan_id.clone(),
                step_to_local_wp,
                active_end_step,
                poses,
            });
        }

        let retained_len = collated_agents
            .iter()
            .map(|a| a.poses.len())
            .max()
            .unwrap_or(0);

        for agent in &mut collated_agents {
            if let Some(&last_pose) = agent.poses.last() {
                agent.poses.resize(retained_len, last_pose);
            }
            if let Some(&last_wp) = agent.step_to_local_wp.last() {
                agent.step_to_local_wp.resize(retained_len, last_wp);
            }
        }

        // 2. Append the newly planned cohort starting at `new_session_offset = retained_len`.
        let new_session_offset = retained_len;
        let new_session_len = basic_plan.iter().map(|t| t.len()).max().unwrap_or(0);

        for agent in &mut collated_agents {
            if let Some(&last_pose) = agent.poses.last() {
                agent
                    .poses
                    .resize(agent.poses.len() + new_session_len, last_pose);
            }
            if let Some(&last_wp) = agent.step_to_local_wp.last() {
                agent
                    .step_to_local_wp
                    .resize(agent.step_to_local_wp.len() + new_session_len, last_wp);
            }
        }

        let mut new_cohort_indices: Vec<(usize, usize)> = Vec::with_capacity(robot_ids.len());
        for (cohort_idx, robot_id) in robot_ids.iter().enumerate() {
            let Some(traj) = basic_plan.get(cohort_idx) else {
                continue;
            };
            let Some(dest) = goals.get(robot_id) else {
                continue;
            };
            let plan_id = self.next_plan_id(robot_id, dest);
            let mut poses = match traj.first() {
                Some(&start_pose) => vec![start_pose; new_session_offset],
                None => Vec::new(),
            };
            let mut step_to_local_wp = vec![0usize; new_session_offset];
            for (local_idx, &pose) in traj.iter().enumerate() {
                poses.push(pose);
                step_to_local_wp.push(local_idx);
            }
            let active_end_step = poses.len().saturating_sub(1);
            if let Some(&last_pose) = poses.last() {
                poses.resize(new_session_offset + new_session_len, last_pose);
            }
            if let Some(&last_wp) = step_to_local_wp.last() {
                step_to_local_wp.resize(new_session_offset + new_session_len, last_wp);
            }

            let collated_idx = collated_agents.len();
            collated_agents.push(CollatedAgent {
                robot_id: robot_id.clone(),
                plan_id,
                step_to_local_wp,
                active_end_step,
                poses,
            });
            new_cohort_indices.push((cohort_idx, collated_idx));
        }

        // 3. Build the combined MapfResult and compute traffic dependencies across all plans.
        let trajectories: Vec<Trajectory> = collated_agents
            .iter()
            .map(|a| Trajectory {
                poses: a.poses.clone(),
            })
            .collect();
        let collated_footprints: Vec<Arc<dyn Shape>> = collated_agents
            .iter()
            .map(|a| {
                footprints
                    .get(&a.robot_id)
                    .cloned()
                    .unwrap_or_else(|| Arc::new(Ball::new(0.49)) as Arc<dyn Shape>)
            })
            .collect();

        let mapf_result = MapfResult {
            trajectories,
            footprints: collated_footprints,
            discretization_timestep: timestep,
        };

        let traffic_dependencies = mapf_post::mapf_post(&mapf_result);

        // 4. Populate Plan messages for the newly planned cohort.
        let mut plans = HashMap::new();
        for (cohort_idx, collated_idx) in new_cohort_indices {
            let agent = &collated_agents[collated_idx];
            let traj = &basic_plan[cohort_idx];

            let mut waypoints = Vec::with_capacity(traj.len());
            for (i, pose) in traj.iter().enumerate() {
                let x = pose.translation.x;
                let y = pose.translation.y;
                let mut heading = pose.rotation.angle();
                let mut found_heading = false;
                for prev in traj[..i].iter().rev() {
                    let dx = x - prev.translation.x;
                    let dy = y - prev.translation.y;
                    if dx.hypot(dy) > 1e-3 {
                        heading = dy.atan2(dx);
                        found_heading = true;
                        break;
                    }
                }
                if !found_heading {
                    for next in traj.iter().skip(i + 1) {
                        let dx = next.translation.x - x;
                        let dy = next.translation.y - y;
                        if dx.hypot(dy) > 1e-3 {
                            heading = dy.atan2(dx);
                            break;
                        }
                    }
                }

                waypoints.push(Waypoint {
                    position: [x, y],
                    arrival_constraints: DestinationConstraints {
                        regions: vec![TargetRegion {
                            tolerance: 0.2,
                            region: Region {
                                points: vec![x, y],
                                hint: Region::HINT_POINT,
                            },
                            orientations: vec![TargetOrientation {
                                orientation_radians: heading,
                                spread_radians: 0.0,
                                tolerance_radians: std::f32::consts::PI,
                            }],
                        }],
                        nodes: Vec::new(),
                        ..Default::default()
                    },
                    progress: i as f32 * timestep,
                    maps: Vec::new(),
                    departure_blockers: Vec::new(),
                    departure_trajectory: Vec::new(),
                    departure_process: ProcessSpec::default(),
                    arrival_process: ProcessSpec::default(),
                });
            }

            for i in 0..traj.len() {
                let global_step = new_session_offset + i;
                if let Some(dep_ids) = traffic_dependencies.comes_before(&SemanticWaypoint {
                    agent: collated_idx,
                    trajectory_index: global_step,
                }) {
                    for &dep_id in dep_ids {
                        let dep_wp = &traffic_dependencies.waypoints[dep_id];
                        if dep_wp.agent == collated_idx {
                            continue;
                        }
                        let Some(dep_agent) = collated_agents.get(dep_wp.agent) else {
                            continue;
                        };
                        if dep_wp.trajectory_index < dep_agent.active_end_step {
                            let local_next_wp = dep_agent
                                .step_to_local_wp
                                .get(dep_wp.trajectory_index + 1)
                                .copied()
                                .unwrap_or(0);
                            if local_next_wp > 0 {
                                let req_progress = local_next_wp as f32 * timestep;
                                push_or_max_blocker(
                                    &mut waypoints[i].departure_blockers,
                                    TrafficDependency {
                                        name: dep_agent.robot_id.clone(),
                                        plan_id: dep_agent.plan_id.clone(),
                                        required_progress: req_progress,
                                    },
                                );
                            }
                        }
                    }
                }
            }

            if let Some(dest) = goals.get(&agent.robot_id) {
                if let Some(last_wp) = waypoints.last_mut() {
                    let default_heading = last_wp
                        .arrival_constraints
                        .regions
                        .first()
                        .and_then(|r| r.orientations.first().map(|o| o.orientation_radians))
                        .unwrap_or(0.0);
                    if !dest.constraints.regions.is_empty() || !dest.constraints.nodes.is_empty() {
                        last_wp.arrival_constraints = dest.constraints.clone();
                    }
                    let mut has_orientation = false;
                    for region in &mut last_wp.arrival_constraints.regions {
                        for ori in &mut region.orientations {
                            has_orientation = true;
                            if ori.tolerance_radians <= 0.0 && ori.spread_radians <= 0.0 {
                                ori.tolerance_radians = 0.25;
                            }
                        }
                    }
                    for node in &mut last_wp.arrival_constraints.nodes {
                        for ori in &mut node.orientations {
                            has_orientation = true;
                            if ori.tolerance_radians <= 0.0 && ori.spread_radians <= 0.0 {
                                ori.tolerance_radians = 0.25;
                            }
                        }
                    }
                    if !has_orientation {
                        if let Some(region) = last_wp.arrival_constraints.regions.first_mut() {
                            region.orientations.push(TargetOrientation {
                                orientation_radians: default_heading,
                                spread_radians: 0.0,
                                tolerance_radians: std::f32::consts::PI,
                            });
                        }
                    }

                    let matched_loc = self
                        .dock_registry
                        .match_location_by_nodes(&dest.constraints.nodes)
                        .or_else(|| {
                            self.dock_registry.match_location_by_position(
                                last_wp.position[0],
                                last_wp.position[1],
                                0.35,
                            )
                        });

                    if !dest.constraints.arrival_process.body.is_empty() {
                        last_wp.arrival_process = dest.constraints.arrival_process.clone();
                    } else if let Some(loc) = &matched_loc {
                        if !loc.arrival_process.body.is_empty() {
                            last_wp.arrival_process = loc.arrival_process.clone();
                        }
                    }

                    if !dest.constraints.departure_process.body.is_empty() {
                        last_wp.departure_process = dest.constraints.departure_process.clone();
                    } else if let Some(loc) = &matched_loc {
                        if !loc.departure_process.body.is_empty() {
                            last_wp.departure_process = loc.departure_process.clone();
                        }
                    }
                }
            }

            plans.insert(
                agent.robot_id.clone(),
                Plan {
                    waypoints,
                    start_time: builtin_interfaces::msg::Time { sec: 0, nanosec: 0 },
                    plan_id: agent.plan_id.clone(),
                    workflow: String::new(),
                },
            );
        }

        (plans, mapf_result, traffic_dependencies)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_destination(uuid_byte: u8) -> Destination {
        let mut dest = Destination::default();
        dest.session.uuid = [uuid_byte; 16];
        dest
    }

    fn make_poses(coords: &[[f32; 2]]) -> Vec<Isometry2<f32>> {
        coords
            .iter()
            .map(|&[x, y]| Isometry2::new(Vector2::new(x, y), 0.0))
            .collect()
    }

    #[test]
    fn test_plan_version_increments_on_same_destination_and_resets_on_new_destination() {
        let mut registry = PlanRegistry::new();
        let dest_a = make_destination(1);
        let dest_b = make_destination(2);

        let id0 = registry.next_plan_id("robot1", &dest_a);
        assert_eq!(id0.plan_version, 0);
        assert_eq!(id0.destination_session.uuid, [1; 16]);

        registry.insert_plan(
            "robot1".to_string(),
            Plan {
                plan_id: id0,
                ..Default::default()
            },
        );

        // Same destination UUID -> version increments to 1
        let id1 = registry.next_plan_id("robot1", &dest_a);
        assert_eq!(id1.plan_version, 1);

        registry.insert_plan(
            "robot1".to_string(),
            Plan {
                plan_id: id1,
                ..Default::default()
            },
        );

        // Different destination UUID -> version resets to 0
        let id_new = registry.next_plan_id("robot1", &dest_b);
        assert_eq!(id_new.plan_version, 0);
        assert_eq!(id_new.destination_session.uuid, [2; 16]);
    }

    #[test]
    fn test_cross_plan_traffic_dependencies_across_sessions() {
        let mut registry = PlanRegistry::new();
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot1".to_string(), Arc::new(Ball::new(0.49)));
        footprints.insert("robot2".to_string(), Arc::new(Ball::new(0.49)));

        // Session 1: robot1 plans along (0, 0) -> (1, 0) -> (2, 0)
        let mut goals_s1 = HashMap::new();
        goals_s1.insert("robot1".to_string(), make_destination(10));
        let robot_ids_s1 = vec!["robot1".to_string()];
        let basic_plan_s1 = vec![make_poses(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]])];

        let (plans_s1, _, _) = registry.build_session_plans(
            &basic_plan_s1,
            &goals_s1,
            &robot_ids_s1,
            &footprints,
            1.0,
        );
        registry.record_session_plans(&plans_s1);

        let r1_plan = registry.get_plan("robot1").unwrap().clone();
        assert_eq!(r1_plan.plan_id.destination_session.uuid, [10; 16]);
        assert_eq!(r1_plan.plan_id.plan_version, 0);

        // Session 2: robot1 is executing an action (not replanned) and keeps its Session 1 plan.
        // robot2 plans across (1, -1) -> (1, 0) -> (1, 1), intersecting robot1 at (1, 0).
        let mut goals_s2 = HashMap::new();
        goals_s2.insert("robot2".to_string(), make_destination(20));
        let robot_ids_s2 = vec!["robot2".to_string()];
        let basic_plan_s2 = vec![make_poses(&[[1.0, -1.0], [1.0, 0.0], [1.0, 1.0]])];

        let (plans_s2, _, _) = registry.build_session_plans(
            &basic_plan_s2,
            &goals_s2,
            &robot_ids_s2,
            &footprints,
            1.0,
        );
        registry.record_session_plans(&plans_s2);

        let r2_plan = plans_s2.get("robot2").unwrap();
        assert_eq!(r2_plan.waypoints.len(), 3);

        // robot2's departure from waypoint 0 (1, -1) -> (1, 0) must depend on robot1's Session 1 plan!
        let wp0_blockers = &r2_plan.waypoints[0].departure_blockers;
        assert!(
            !wp0_blockers.is_empty(),
            "Expected cross-plan departure_blockers on robot2 waypoint 0"
        );
        for blocker in wp0_blockers {
            assert_eq!(blocker.name, "robot1");
            assert_eq!(blocker.plan_id, r1_plan.plan_id);
        }
        // robot1 clears (1, 0) when it reaches waypoint 2 at (2, 0) (progress 2.0)
        assert!(
            wp0_blockers
                .iter()
                .any(|b| (b.required_progress - 2.0).abs() < 1e-5),
            "Expected robot2 to wait for robot1 to reach progress 2.0, got: {:?}",
            wp0_blockers
        );
    }

    #[test]
    fn test_same_direction_follow_and_corridor_handoff_blockers() {
        let registry = PlanRegistry::new();
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot_1".to_string(), Arc::new(Ball::new(0.49)));
        footprints.insert("robot_2".to_string(), Arc::new(Ball::new(0.49)));

        // 1. Same-direction follow:
        // robot_1: [0,0] -> [1,0] -> [2,0] -> [3,0] -> [4,0]
        // robot_2: [3,0] -> [4,0] -> [5,0] -> [6,0]
        let mut goals = HashMap::new();
        goals.insert("robot_1".to_string(), make_destination(1));
        goals.insert("robot_2".to_string(), make_destination(2));
        let robot_ids = vec!["robot_1".to_string(), "robot_2".to_string()];
        let basic_plan_follow = vec![
            make_poses(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0], [4.0, 0.0]]),
            make_poses(&[[3.0, 0.0], [4.0, 0.0], [5.0, 0.0], [6.0, 0.0]]),
        ];
        let (plans_follow, _, _) =
            registry.build_session_plans(&basic_plan_follow, &goals, &robot_ids, &footprints, 1.0);
        let r1_follow = plans_follow.get("robot_1").unwrap();
        // Departing wp 2 ([2,0] -> [3,0]) must wait for robot_2 to reach wp 1 ([4,0], progress 1.0)
        assert!(
            r1_follow.waypoints[2]
                .departure_blockers
                .iter()
                .any(|b| b.name == "robot_2" && (b.required_progress - 1.0).abs() < 1e-5),
            "Expected robot_1 wp 2 to block until robot_2 progress >= 1.0, got: {:?}",
            r1_follow.waypoints[2].departure_blockers
        );

        // 2. Corridor alcove swap handoff at equal discrete timesteps:
        let basic_plan_swap = vec![
            make_poses(&[
                [-1.0, 0.0],
                [0.0, 0.0],
                [1.0, 0.0],
                [2.0, 0.0],
                [3.0, 0.0],
                [3.0, 1.0],
                [3.0, 0.0],
                [4.0, 0.0],
            ]),
            make_poses(&[
                [4.0, 0.0],
                [3.0, 0.0],
                [2.0, 0.0],
                [3.0, 0.0],
                [4.0, 0.0],
                [3.0, 0.0],
                [2.0, 0.0],
                [1.0, 0.0],
                [0.0, 0.0],
            ]),
        ];
        let (plans_swap, _, _) =
            registry.build_session_plans(&basic_plan_swap, &goals, &robot_ids, &footprints, 1.0);
        let r1_swap = plans_swap.get("robot_1").unwrap();
        let r2_swap = plans_swap.get("robot_2").unwrap();
        // robot_2 departing wp 4 ([4,0] -> [3,0]) must wait for robot_1 to reach alcove wp 5 ([3,1])
        assert!(
            r2_swap.waypoints[4]
                .departure_blockers
                .iter()
                .any(|b| b.name == "robot_1" && (b.required_progress - 5.0).abs() < 1e-5),
            "Expected robot_2 wp 4 to block until robot_1 progress >= 5.0, got: {:?}",
            r2_swap.waypoints[4].departure_blockers
        );
        // robot_1 departing alcove wp 5 ([3,1] -> [3,0]) must wait for robot_2 to reach wp 6 ([2,0])
        assert!(
            r1_swap.waypoints[5]
                .departure_blockers
                .iter()
                .any(|b| b.name == "robot_2" && (b.required_progress - 6.0).abs() < 1e-5),
            "Expected robot_1 wp 5 to block until robot_2 progress >= 6.0, got: {:?}",
            r1_swap.waypoints[5].departure_blockers
        );
    }

    #[test]
    fn test_waypoints_populate_intermediate_and_final_target_orientations() {
        let registry = PlanRegistry::new();
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot_1".to_string(), Arc::new(Ball::new(0.49)));

        let mut dest = make_destination(7);
        dest.constraints = DestinationConstraints {
            regions: vec![TargetRegion {
                tolerance: 0.25,
                region: Region {
                    points: vec![2.0, 0.0],
                    hint: Region::HINT_POINT,
                },
                orientations: vec![TargetOrientation {
                    orientation_radians: std::f32::consts::FRAC_PI_2,
                    spread_radians: 0.0,
                    tolerance_radians: 0.0,
                }],
            }],
            nodes: Vec::new(),
            ..Default::default()
        };

        let mut goals = HashMap::new();
        goals.insert("robot_1".to_string(), dest);
        let robot_ids = vec!["robot_1".to_string()];
        let basic_plan = vec![make_poses(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]])];

        let (plans, _, _) =
            registry.build_session_plans(&basic_plan, &goals, &robot_ids, &footprints, 1.0);
        let plan = plans.get("robot_1").unwrap();
        assert_eq!(plan.waypoints.len(), 3);

        // Intermediate waypoints (0 and 1) should have travel heading 0.0 and tolerance PI
        for wp in &plan.waypoints[..2] {
            let ori = &wp.arrival_constraints.regions[0].orientations[0];
            assert!((ori.orientation_radians - 0.0).abs() < 1e-5);
            assert!((ori.tolerance_radians - std::f32::consts::PI).abs() < 1e-5);
        }

        // Final waypoint (2) should preserve destination orientation PI/2 with normalized tolerance 0.25
        let final_ori = &plan.waypoints[2].arrival_constraints.regions[0].orientations[0];
        assert!((final_ori.orientation_radians - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!((final_ori.tolerance_radians - 0.25).abs() < 1e-5);
    }

    #[test]
    fn test_is_executing_action_checks_site_dock_target_node_constraints() {
        let site_json = r#"{
            "levels": {
                "L1": {
                    "anchors": {
                        "1": [-1.0, 1.0],
                        "2": [-1.0, 2.0]
                    }
                }
            },
            "navigation": {
                "guided": {
                    "lanes": {
                        "10": { "left": 1, "right": 2 }
                    },
                    "locations": {
                        "20": {
                            "anchor": 2,
                            "name": "dock_north_1",
                            "tags": ["Dock"]
                        }
                    }
                }
            }
        }"#;
        let dock_registry = DockRegistry::from_site_json_str(site_json).unwrap();
        assert_eq!(dock_registry.docks.len(), 1);
        assert_eq!(dock_registry.docks[0].id, "dock_north_1");

        let mut registry = PlanRegistry::with_dock_registry(dock_registry);
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot_1".to_string(), Arc::new(Ball::new(0.49)));

        let mut dest = make_destination(9);
        let mut node = TargetNode::default();
        node.key.name = vec!["dock_north_1".to_string().into()].try_into().unwrap();
        dest.constraints.nodes.push(node);

        let mut goals = HashMap::new();
        goals.insert("robot_1".to_string(), dest);
        let robot_ids = vec!["robot_1".to_string()];
        let basic_plan = vec![make_poses(&[[-1.0, 0.0], [-1.0, 1.0], [-1.0, 2.0]])];

        let (plans, _, _) =
            registry.build_session_plans(&basic_plan, &goals, &robot_ids, &footprints, 1.0);
        registry.record_session_plans(&plans);
        let generated_plan = registry.get_plan("robot_1").unwrap().clone();
        assert!(generated_plan.waypoints[2].arrival_process.body.is_empty());
        assert_eq!(
            generated_plan.waypoints[2].arrival_constraints.nodes.len(),
            1
        );

        // Moving to intermediate waypoint 1 (not a dock node) -> false
        let mut progress = Progress::default();
        progress.plan_id = generated_plan.plan_id.clone();
        progress.mode = Progress::MODE_NAVIGATING;
        progress.reached_waypoint = 0;
        progress.target_waypoint = 1;
        assert!(!registry.is_executing_action("robot_1", &progress));

        // Moving to final dock waypoint 2 (has dock TargetNode) -> true even before MODE_ACTION
        progress.reached_waypoint = 1;
        progress.target_waypoint = 2;
        assert!(registry.is_executing_action("robot_1", &progress));

        // Once finished and IDLE at waypoint 2 -> false
        progress.mode = Progress::MODE_IDLE;
        progress.reached_waypoint = 2;
        assert!(!registry.is_executing_action("robot_1", &progress));

        // Departing from the dock position (-1.0, 2.0) -> (-1.0, 1.0) -> (-1.0, 0.0)
        // without stamping departure_process still detects undock via DockRegistry.
        let mut goals_undock = HashMap::new();
        goals_undock.insert("robot_1".to_string(), make_destination(10));
        let basic_plan_undock = vec![make_poses(&[[-1.0, 2.0], [-1.0, 1.0], [-1.0, 0.0]])];
        let (plans_undock, _, _) = registry.build_session_plans(
            &basic_plan_undock,
            &goals_undock,
            &robot_ids,
            &footprints,
            1.0,
        );
        registry.record_session_plans(&plans_undock);
        let undock_plan = registry.get_plan("robot_1").unwrap().clone();
        assert!(undock_plan.waypoints[0].departure_process.body.is_empty());

        // Before robot_1 updates progress.plan_id, wp 0 -> wp 1 undock blocks replans
        assert!(registry.is_executing_action("robot_1", &progress));

        // While navigating wp 0 -> wp 1 (undocking), is_executing_action is true
        progress.plan_id = undock_plan.plan_id.clone();
        progress.mode = Progress::MODE_NAVIGATING;
        progress.reached_waypoint = 0;
        progress.target_waypoint = 1;
        assert!(registry.is_executing_action("robot_1", &progress));

        // Once at staging waypoint 1 moving to corridor waypoint 2, is_executing_action is false
        progress.reached_waypoint = 1;
        progress.target_waypoint = 2;
        assert!(!registry.is_executing_action("robot_1", &progress));
    }

    #[test]
    fn test_push_or_max_blocker_deduplicates_and_retains_max_progress() {
        let mut blockers: Vec<TrafficDependency> = Vec::new();
        let mut plan_a = PlanId::default();
        plan_a.destination_session.uuid = [1; 16];
        plan_a.plan_version = 1;
        let mut plan_b = PlanId::default();
        plan_b.destination_session.uuid = [1; 16];
        plan_b.plan_version = 2;

        push_or_max_blocker(
            &mut blockers,
            TrafficDependency {
                name: "robot_2".to_string(),
                plan_id: plan_a.clone(),
                required_progress: 2.0,
            },
        );
        // Smaller progress for same (name, plan_id) does not overwrite
        push_or_max_blocker(
            &mut blockers,
            TrafficDependency {
                name: "robot_2".to_string(),
                plan_id: plan_a.clone(),
                required_progress: 1.0,
            },
        );
        // Larger progress for same (name, plan_id) updates in place
        push_or_max_blocker(
            &mut blockers,
            TrafficDependency {
                name: "robot_2".to_string(),
                plan_id: plan_a.clone(),
                required_progress: 4.5,
            },
        );
        // Different plan_id creates a distinct entry
        push_or_max_blocker(
            &mut blockers,
            TrafficDependency {
                name: "robot_2".to_string(),
                plan_id: plan_b.clone(),
                required_progress: 1.5,
            },
        );

        assert_eq!(blockers.len(), 2);
        assert_eq!(blockers[0].plan_id, plan_a);
        assert!((blockers[0].required_progress - 4.5).abs() < 1e-5);
        assert_eq!(blockers[1].plan_id, plan_b);
        assert!((blockers[1].required_progress - 1.5).abs() < 1e-5);
    }

    #[test]
    fn test_waypoints_compute_non_zero_intermediate_travel_headings() {
        let registry = PlanRegistry::new();
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot_1".to_string(), Arc::new(Ball::new(0.49)));

        let mut goals = HashMap::new();
        goals.insert("robot_1".to_string(), make_destination(11));
        let robot_ids = vec!["robot_1".to_string()];
        // 4-waypoint trajectory: +Y segment (PI/2), diagonal (-2, +2) segment (3*PI/4), then -Y segment (-PI/2)
        let basic_plan = vec![make_poses(&[
            [0.0, 0.0],
            [0.0, 2.0],
            [-2.0, 4.0],
            [-2.0, 1.0],
        ])];

        let (plans, _, _) =
            registry.build_session_plans(&basic_plan, &goals, &robot_ids, &footprints, 1.0);
        let plan = plans.get("robot_1").unwrap();
        assert_eq!(plan.waypoints.len(), 4);

        let ori_0 = &plan.waypoints[0].arrival_constraints.regions[0].orientations[0];
        assert!((ori_0.orientation_radians - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!((ori_0.tolerance_radians - std::f32::consts::PI).abs() < 1e-5);

        let ori_1 = &plan.waypoints[1].arrival_constraints.regions[0].orientations[0];
        assert!((ori_1.orientation_radians - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        assert!((ori_1.tolerance_radians - std::f32::consts::PI).abs() < 1e-5);

        let ori_2 = &plan.waypoints[2].arrival_constraints.regions[0].orientations[0];
        let expected_diag = (2.0f32).atan2(-2.0f32);
        assert!((ori_2.orientation_radians - expected_diag).abs() < 1e-5);
        assert!((ori_2.tolerance_radians - std::f32::consts::PI).abs() < 1e-5);
    }

    #[test]
    fn test_build_session_plans_populates_processes_from_site_and_constraints() {
        let site_json = r#"{
            "levels": {
                "L1": {
                    "anchors": {
                        "1": [-1.0, 1.0],
                        "2": [-1.0, 2.0]
                    }
                }
            },
            "navigation": {
                "guided": {
                    "lanes": {
                        "10": { "left": 1, "right": 2 }
                    },
                    "locations": {
                        "20": {
                            "anchor": 2,
                            "name": "dock_north_1",
                            "tags": ["Dock"],
                            "arrival_process": "wait:2500",
                            "departure_process": "noop"
                        }
                    }
                }
            }
        }"#;
        let dock_registry = DockRegistry::from_site_json_str(site_json).unwrap();
        let registry = PlanRegistry::with_dock_registry(dock_registry);
        let mut footprints: HashMap<String, Arc<dyn Shape>> = HashMap::new();
        footprints.insert("robot_1".to_string(), Arc::new(Ball::new(0.49)));

        // 1. Site location default arrival_process and departure_process
        let mut dest = make_destination(11);
        let mut node = TargetNode::default();
        node.key.name = vec!["dock_north_1".to_string().into()].try_into().unwrap();
        dest.constraints.nodes.push(node);

        let mut goals = HashMap::new();
        goals.insert("robot_1".to_string(), dest.clone());
        let robot_ids = vec!["robot_1".to_string()];
        let basic_plan = vec![make_poses(&[[-1.0, 0.0], [-1.0, 1.0], [-1.0, 2.0]])];

        let (plans, _, _) =
            registry.build_session_plans(&basic_plan, &goals, &robot_ids, &footprints, 1.0);
        let plan = plans.get("robot_1").unwrap();
        assert_eq!(plan.waypoints[2].arrival_process.body, "wait:2500");
        assert_eq!(plan.waypoints[2].departure_process.body, "noop");

        // 2. DestinationConstraints overrides site location process when specified
        dest.constraints.arrival_process = ProcessSpec {
            executor_type: "crossflow".into(),
            body: "wait:5000".into(),
            interruptible: false,
            ..Default::default()
        };
        goals.insert("robot_1".to_string(), dest);
        let (plans_override, _, _) =
            registry.build_session_plans(&basic_plan, &goals, &robot_ids, &footprints, 1.0);
        let plan_override = plans_override.get("robot_1").unwrap();
        assert_eq!(plan_override.waypoints[2].arrival_process.body, "wait:5000");
        assert_eq!(
            plan_override.waypoints[2].arrival_process.executor_type,
            "crossflow"
        );
        assert_eq!(plan_override.waypoints[2].departure_process.body, "noop");
    }
}
