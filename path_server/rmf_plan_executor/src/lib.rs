// Copyright 2026 OSRA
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

mod blockage_monitor;
pub(crate) use rmf_plan_registry::execution as plan_registry;
pub mod ros_node;

pub use ros_node::PlanExecutorRosNode;

use crate::{
    blockage_monitor::{route_intersects_map, BlockageMonitor},
    plan_registry::{ExecutionSnapshot, PlanRegistry},
};
use mapf_post::{
    mapf_post,
    na::{Isometry2, Vector2},
    spatial_allocation::{CurrentPosition, Grid2D},
    SemanticPlan, SemanticWaypoint,
};
use ros_env::builtin_interfaces;
use ros_env::geometry_msgs::msg::Pose;
use ros_env::nav2_msgs;
use ros_env::nav2_msgs::msg::Costmap;
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs;
use ros_env::rmf_prototype_msgs::msg::{
    DestinationConstraints, Plan, PlanError, PlanId, PlanRelease, Progress, SafeZone, SafeZoneId,
    TargetOrientation, TrafficDependency,
};
use ros_env::std_msgs;
use std::{
    collections::{BTreeMap, HashMap},
    sync::Arc,
    time::Instant,
};

pub struct RobotState {
    pub radius: f32,
    pub latest_progress: Option<Progress>,
    pub plan: Option<Plan>,
    pub reached_waypoint: usize,
    pub max_released_waypoint: usize,
    pub safe_zone_version: u64,
    pub last_incremental_target_wp: Option<usize>,
    blockage_monitor: BlockageMonitor,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExecutionStepOutput {
    pub plan_release: Option<PlanRelease>,
    pub safe_zone: Option<SafeZone>,
    pub plan_error: Option<PlanError>,
}

const MAX_GRID_CELLS: usize = 4_000_000;

#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct PlanExecutorConfig {
    pub grid_width: u32,
    pub grid_height: u32,
    pub grid_resolution: f32,
    pub grid_origin: Pose,
    /// Subdivision factor applied to incoming `/map` cells when constructing the
    /// SafeZone Voronoi allocation grid (`>= 1`).
    pub grid_subdivision: u32,
    /// Footprint dilation / blur radius in subdivided grid cells (Chebyshev
    /// step count) passed to `mapf_post::Grid2D` (`>= 0.0`).
    pub blur_radius: f32,
}

impl Default for PlanExecutorConfig {
    fn default() -> Self {
        let mut origin = Pose::default();
        origin.orientation.w = 1.0;
        Self {
            grid_width: 20,
            grid_height: 20,
            grid_resolution: 1.0,
            grid_origin: origin,
            grid_subdivision: 1,
            blur_radius: 1.0,
        }
    }
}

impl PlanExecutorConfig {
    pub fn new(grid_width: u32, grid_height: u32, grid_resolution: f32, grid_origin: Pose) -> Self {
        Self {
            grid_width,
            grid_height,
            grid_resolution: if grid_resolution.is_finite() && grid_resolution > 0.0 {
                grid_resolution
            } else {
                1.0
            },
            grid_origin,
            grid_subdivision: 1,
            blur_radius: 1.0,
        }
    }

    pub fn with_grid_size(mut self, width: u32, height: u32) -> Self {
        self.grid_width = width;
        self.grid_height = height;
        self
    }

    pub fn with_resolution(mut self, resolution: f32) -> Self {
        if resolution.is_finite() && resolution > 0.0 {
            self.grid_resolution = resolution;
        }
        self
    }

    pub fn with_origin(mut self, origin: Pose) -> Self {
        self.grid_origin = origin;
        self
    }

    pub fn with_subdivision(mut self, subdivision: u32) -> Self {
        self.grid_subdivision = subdivision.max(1);
        self
    }

    pub fn with_blur_radius(mut self, blur_radius: f32) -> Self {
        self.blur_radius = if blur_radius.is_finite() {
            blur_radius.max(0.0)
        } else {
            0.0
        };
        self
    }
}

struct CachedSemanticPlan {
    registry_revision: u64,
    origin_offset: Vector2<f32>,
    snapshot: ExecutionSnapshot,
    semantic_plan: SemanticPlan,
}

pub struct PlanExecutor {
    // TODO(arjoc) The use of BTreeMap here is to make sure robots are ordered by their names
    // this helps with maintaining correspondence between their `mapf_post` ids and the input.
    // We should re-visit this after re-designing the mapf-post API a little.
    pub active_robots: BTreeMap<String, RobotState>,
    pub grid: Arc<Grid2D>,
    pub grid_width: u32,
    pub grid_height: u32,
    pub grid_resolution: f32,
    pub grid_origin: Pose,
    pub grid_subdivision: u32,
    effective_subdivision: u32,
    pub blur_radius: f32,
    pub latest_map: Option<OccupancyGrid>,
    plan_registry: PlanRegistry,
    cached_semantic_plan: Option<CachedSemanticPlan>,
    #[cfg(test)]
    semantic_plan_rebuilds: u64,
}

impl Default for PlanExecutor {
    fn default() -> Self {
        Self::new()
    }
}

fn target_yaw(plan: &Plan, target_idx: usize) -> f32 {
    let Some(target) = plan.waypoints.get(target_idx) else {
        return 0.0;
    };

    for node in &target.arrival_constraints.nodes {
        if let Some(target_ori) = node.orientations.first() {
            return target_ori.orientation_radians;
        }
    }

    for region in &target.arrival_constraints.regions {
        if let Some(target_ori) = region.orientations.first() {
            return target_ori.orientation_radians;
        }
    }

    let [target_x, target_y] = target.position;

    for waypoint in plan.waypoints[..target_idx].iter().rev() {
        let dx = target_x - waypoint.position[0];
        let dy = target_y - waypoint.position[1];
        if dx.hypot(dy) > 1e-3 {
            return dy.atan2(dx);
        }
    }

    for waypoint in plan.waypoints.iter().skip(target_idx + 1) {
        let dx = waypoint.position[0] - target_x;
        let dy = waypoint.position[1] - target_y;
        if dx.hypot(dy) > 1e-3 {
            return dy.atan2(dx);
        }
    }

    0.0
}

fn is_constrained_orientation(ori: &TargetOrientation) -> bool {
    let spread = if ori.spread_radians.is_finite() {
        ori.spread_radians.max(0.0)
    } else {
        0.0
    };
    let tol = if ori.tolerance_radians.is_finite() {
        ori.tolerance_radians.max(0.0)
    } else {
        0.0
    };
    spread + tol < std::f32::consts::PI - 1e-3
}

fn target_orientation(plan: &Plan, target_idx: usize) -> TargetOrientation {
    if let Some(target) = plan.waypoints.get(target_idx) {
        let explicit_ori = target
            .arrival_constraints
            .nodes
            .iter()
            .find_map(|n| n.orientations.first())
            .or_else(|| {
                target
                    .arrival_constraints
                    .regions
                    .iter()
                    .find_map(|r| r.orientations.first())
            });
        if let Some(ori) = explicit_ori {
            return ori.clone();
        }
    }

    TargetOrientation {
        orientation_radians: target_yaw(plan, target_idx),
        spread_radians: 0.0,
        tolerance_radians: std::f32::consts::PI,
    }
}

impl PlanExecutor {
    pub fn new() -> Self {
        Self::with_config(PlanExecutorConfig::default())
    }

    pub fn new_with_config(config: PlanExecutorConfig) -> Self {
        Self::with_config(config)
    }

    pub fn with_config(config: PlanExecutorConfig) -> Self {
        let subdiv = config.grid_subdivision.max(1);
        let blur_radius = if config.blur_radius.is_finite() {
            config.blur_radius.max(0.0)
        } else {
            0.0
        };
        let grid_resolution = if config.grid_resolution.is_finite() && config.grid_resolution > 0.0
        {
            config.grid_resolution
        } else {
            1.0
        };
        let (grid_width, grid_height) = if (config.grid_width as usize)
            .checked_mul(config.grid_height as usize)
            .is_some_and(|cells| cells > 0 && cells <= MAX_GRID_CELLS)
        {
            (config.grid_width, config.grid_height)
        } else {
            (20, 20)
        };
        let grid = Arc::new(
            Grid2D::new(
                vec![vec![0; grid_height as usize]; grid_width as usize],
                grid_resolution,
            )
            .with_blur_radius(blur_radius),
        );
        Self {
            active_robots: BTreeMap::new(),
            grid,
            grid_width,
            grid_height,
            grid_resolution,
            grid_origin: config.grid_origin,
            grid_subdivision: subdiv,
            effective_subdivision: subdiv,
            blur_radius,
            latest_map: None,
            plan_registry: PlanRegistry::default(),
            cached_semantic_plan: None,
            #[cfg(test)]
            semantic_plan_rebuilds: 0,
        }
    }

    pub fn handle_robot_added(&mut self, robot_id: &str, radius: f32) -> bool {
        if !self.active_robots.contains_key(robot_id) {
            self.plan_registry.add_robot(robot_id.to_string(), radius);
            self.active_robots.insert(
                robot_id.to_string(),
                RobotState {
                    radius,
                    latest_progress: None,
                    plan: None,
                    reached_waypoint: 0,
                    max_released_waypoint: 0,
                    safe_zone_version: 0,
                    last_incremental_target_wp: None,
                    blockage_monitor: BlockageMonitor::default(),
                },
            );
            return true;
        }
        false
    }

    pub fn handle_robot_removed(&mut self, robot_id: &str) -> bool {
        self.plan_registry.remove_robot(robot_id);
        self.active_robots.remove(robot_id).is_some()
    }

    pub fn cached_progress(&self, robot_id: &str) -> Option<Progress> {
        self.active_robots
            .get(robot_id)
            .and_then(|s| s.latest_progress.clone())
    }

    pub fn handle_plan(&mut self, robot_id: &str, msg: Plan) -> bool {
        let Some(state) = self.active_robots.get_mut(robot_id) else {
            return false;
        };

        if msg.waypoints.is_empty() {
            return false;
        }

        self.plan_registry
            .add_robot_plan(robot_id.to_string(), msg.clone());

        let mut initial_reached = 0;
        if let Some(progress) = &state.latest_progress {
            if progress.plan_id == msg.plan_id {
                initial_reached =
                    (progress.reached_waypoint as usize).min(msg.waypoints.len().saturating_sub(1));
            }
        }

        let same_plan = state
            .plan
            .as_ref()
            .is_some_and(|p| p.plan_id == msg.plan_id);
        let prev_max_released = state.max_released_waypoint;

        state.plan = Some(msg);
        state.reached_waypoint = initial_reached;
        state.max_released_waypoint = if same_plan {
            prev_max_released.max(initial_reached)
        } else {
            initial_reached
        };
        state.safe_zone_version = 0;
        state.last_incremental_target_wp = None;
        state.blockage_monitor.begin_plan();
        true
    }

    pub fn handle_map(&mut self, msg: OccupancyGrid) -> Vec<(String, PlanError)> {
        if msg.info.width == 0
            || msg.info.height == 0
            || !msg.info.resolution.is_finite()
            || msg.info.resolution <= 0.0
        {
            return Vec::new();
        }

        let Some(base_cells) = (msg.info.width as usize).checked_mul(msg.info.height as usize)
        else {
            return Vec::new();
        };
        if !msg.data.is_empty() && msg.data.len() != base_cells {
            return Vec::new();
        }

        let mut subdiv: u32 = self.grid_subdivision.max(1);
        while subdiv > 1 {
            let fits = msg
                .info
                .width
                .checked_mul(subdiv)
                .zip(msg.info.height.checked_mul(subdiv))
                .and_then(|(w, h)| (w as usize).checked_mul(h as usize))
                .is_some_and(|cells| cells <= MAX_GRID_CELLS);
            if fits {
                break;
            }
            subdiv -= 1;
        }

        let Some((new_width, new_height)) = msg
            .info
            .width
            .checked_mul(subdiv)
            .zip(msg.info.height.checked_mul(subdiv))
            .filter(|&(w, h)| {
                (w as usize)
                    .checked_mul(h as usize)
                    .is_some_and(|cells| cells <= MAX_GRID_CELLS)
            })
        else {
            return Vec::new();
        };

        self.effective_subdivision = subdiv;
        self.grid_width = new_width;
        self.grid_height = new_height;
        self.grid_resolution = msg.info.resolution / (subdiv as f32);
        self.grid_origin = msg.info.origin.clone();

        self.latest_map = Some(msg);
        self.rebuild_grid_from_latest_map();
        let robot_ids: Vec<_> = self.active_robots.keys().cloned().collect();
        let mut errors = Vec::new();
        for robot_id in robot_ids {
            if let Some(error) = self.update_route_blockage(&robot_id) {
                errors.push((robot_id, error));
            }
        }
        errors
    }

    fn rebuild_grid_from_latest_map(&mut self) {
        let mut static_obstacles =
            vec![vec![0i8; self.grid_height as usize]; self.grid_width as usize];
        if let Some(msg) = &self.latest_map {
            let expected_len = (msg.info.width as usize).checked_mul(msg.info.height as usize);
            if Some(msg.data.len()) == expected_len {
                let subdiv = self.effective_subdivision.max(1) as usize;
                let offset_x = ((msg.info.origin.position.x - self.grid_origin.position.x)
                    / (self.grid_resolution as f64))
                    .round() as isize;
                let offset_y = ((msg.info.origin.position.y - self.grid_origin.position.y)
                    / (self.grid_resolution as f64))
                    .round() as isize;

                for cy in 0..msg.info.height as usize {
                    for cx in 0..msg.info.width as usize {
                        let idx = cy * (msg.info.width as usize) + cx;
                        if msg.data[idx] > 50 {
                            for dy in 0..subdiv {
                                for dx in 0..subdiv {
                                    let fx = (cx * subdiv + dx) as isize + offset_x;
                                    let fy = (cy * subdiv + dy) as isize + offset_y;
                                    if fx >= 0
                                        && (fx as usize) < self.grid_width as usize
                                        && fy >= 0
                                        && (fy as usize) < self.grid_height as usize
                                    {
                                        let grid_y =
                                            (self.grid_height as usize - 1) - (fy as usize);
                                        static_obstacles[fx as usize][grid_y] = 100;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        self.grid = Arc::new(
            Grid2D::new(static_obstacles, self.grid_resolution).with_blur_radius(self.blur_radius),
        );
    }

    /// Decide whether a traffic dependency has been satisfied.
    ///
    /// 1. If `blocker.plan_id` is non-default and the blocker's active `Plan` has
    ///    moved on to a different `PlanId`, we treat the obsolete dependency as
    ///    satisfied if either (a) the blocker's active plan has an unpassed
    ///    `departure_blocker` waiting for `(robot_id, robot_plan_id)` beyond
    ///    `blocked_wp_progress` (meaning the blocker was replanned around this
    ///    robot's retained plan), or (b) the blocker's `latest_progress` still
    ///    reports `blocker.plan_id` with `progress >= blocker.required_progress`.
    ///    Otherwise we hold (`false`) until both robots' plans align.
    /// 2. Otherwise, we check the blocker's reported `Progress` when its
    ///    `plan_id` matches `blocker.plan_id` (and either `blocker.plan_id` is
    ///    non-default or `progress > 0.0`).
    /// 3. Finally, we fall back to comparing the blocker's tracked
    ///    `SemanticWaypoint` index against `blocker.required_progress`.
    fn blocker_is_satisfied(
        &self,
        robot_id: &str,
        robot_plan_id: &PlanId,
        blocked_wp_progress: f32,
        blocker: &TrafficDependency,
        semantic_waypoints: &HashMap<String, SemanticWaypoint>,
    ) -> bool {
        if let Some(blocker_state) = self.active_robots.get(&blocker.name) {
            if let Some(active_plan) = &blocker_state.plan {
                if blocker.plan_id != PlanId::default() && active_plan.plan_id != blocker.plan_id {
                    let blocker_depends_on_robot = *robot_plan_id != PlanId::default()
                        && active_plan
                            .waypoints
                            .iter()
                            .skip(blocker_state.reached_waypoint)
                            .any(|wp| {
                                wp.departure_blockers.iter().any(|dep| {
                                    dep.name == robot_id
                                        && dep.plan_id == *robot_plan_id
                                        && dep.required_progress > blocked_wp_progress
                                })
                            });
                    if blocker_depends_on_robot {
                        // The blocker was replanned around this robot's retained plan and now
                        // yields to `(robot_id, robot_plan_id)`. Holding on the obsolete
                        // `blocker.plan_id` would deadlock both robots.
                        return true;
                    }
                    if let Some(prog) = &blocker_state.latest_progress {
                        if prog.plan_id == blocker.plan_id
                            && prog.progress >= blocker.required_progress
                        {
                            // The blocker already satisfied the old-plan dependency before
                            // switching to its new plan.
                            return true;
                        }
                    }
                    // The blocker is on a different plan or version (e.g. a replan or new
                    // destination session arrived for one robot before the other). Hold until
                    // both plans and progress reports align.
                    return false;
                }
            }
            if let Some(prog) = &blocker_state.latest_progress {
                if prog.plan_id == blocker.plan_id
                    && (blocker.plan_id != PlanId::default() || prog.progress > 0.0)
                {
                    return prog.progress >= blocker.required_progress;
                }
            }
        }

        match semantic_waypoints.get(&blocker.name) {
            Some(sem) => sem.trajectory_index >= blocker.required_progress.round() as usize,
            // We know nothing about this participant, so we must assume it is in
            // the way.
            None => false,
        }
    }

    pub fn handle_progress(
        &mut self,
        robot_id: &str,
        msg: Progress,
    ) -> Result<ExecutionStepOutput, String> {
        let current_x = msg.pose.pose.position.x as f32;
        let current_y = msg.pose.pose.position.y as f32;
        if !current_x.is_finite() || !current_y.is_finite() {
            return Err(format!(
                "Non-finite progress pose ({current_x}, {current_y}) for robot '{robot_id}'"
            ));
        }

        if !self.active_robots.contains_key(robot_id) {
            return Ok(ExecutionStepOutput::default());
        }

        let position = Isometry2::new(Vector2::new(current_x, current_y), 0.0);
        self.plan_registry
            .update_stationary_position(robot_id, position);

        {
            let state = self
                .active_robots
                .get_mut(robot_id)
                .ok_or_else(|| format!("Robot '{robot_id}' missing from active_robots"))?;

            state.latest_progress = Some(msg.clone());

            if let Some(plan) = &state.plan {
                let mut registry_progress = state.reached_waypoint;
                if msg.plan_id == plan.plan_id {
                    let last_idx = plan.waypoints.len().saturating_sub(1);
                    let reached = (msg.reached_waypoint as usize).min(last_idx);
                    if reached > state.reached_waypoint {
                        state.reached_waypoint = reached;
                    }
                    registry_progress = state.reached_waypoint;
                    let completed_final_wp = msg.mode == Progress::MODE_IDLE
                        && state.reached_waypoint == last_idx
                        && (msg.reached_waypoint as usize) >= last_idx
                        && plan.waypoints.get(last_idx).is_some_and(|wp| {
                            wp.departure_action.is_empty()
                                && (last_idx > 0
                                    || (current_x - wp.position[0])
                                        .hypot(current_y - wp.position[1])
                                        <= 0.3)
                        });
                    if completed_final_wp {
                        registry_progress = plan.waypoints.len();
                    }
                }
                self.plan_registry.update_progress(
                    robot_id,
                    registry_progress,
                    plan.plan_id.clone(),
                );
            }
        }

        let plan_error = self.update_route_blockage(robot_id);

        if !self.ready_to_execute(robot_id) {
            return Ok(ExecutionStepOutput {
                plan_release: None,
                safe_zone: None,
                plan_error,
            });
        }

        let mut semantic_waypoints = HashMap::new();
        for (robot_index, (name, r_state)) in self.active_robots.iter().enumerate() {
            if r_state.plan.is_some() {
                semantic_waypoints.insert(
                    name.clone(),
                    SemanticWaypoint {
                        agent: robot_index,
                        trajectory_index: r_state.reached_waypoint,
                    },
                );
            }
        }

        // 1. Calculate PlanRelease
        let robot_state = self
            .active_robots
            .get(robot_id)
            .ok_or_else(|| format!("Robot '{robot_id}' missing from active_robots"))?;
        let plan = robot_state
            .plan
            .as_ref()
            .ok_or_else(|| format!("Robot '{robot_id}' has no active plan"))?;
        if plan.waypoints.is_empty() {
            return Err(format!(
                "Active plan for robot '{robot_id}' has no waypoints"
            ));
        }
        let curr_wp_idx = semantic_waypoints
            .get(robot_id)
            .map(|w| w.trajectory_index)
            .unwrap_or(0);

        let mut released_wp_idx = curr_wp_idx;
        while released_wp_idx < plan.waypoints.len() {
            let wp = &plan.waypoints[released_wp_idx];
            if released_wp_idx > curr_wp_idx
                && (!wp.arrival_constraints.nodes.is_empty()
                    || wp
                        .arrival_constraints
                        .regions
                        .iter()
                        .any(|r| r.orientations.iter().any(is_constrained_orientation))
                    || !wp.arrival_action.is_empty()
                    || !wp.departure_action.is_empty())
            {
                break;
            }
            let mut blocked = false;
            for blocker in &wp.departure_blockers {
                if !self.blocker_is_satisfied(
                    robot_id,
                    &plan.plan_id,
                    wp.progress,
                    blocker,
                    &semantic_waypoints,
                ) {
                    blocked = true;
                    break;
                }
            }
            if blocked {
                break;
            }
            released_wp_idx += 1;
        }

        released_wp_idx = released_wp_idx
            .max(robot_state.max_released_waypoint)
            .min(plan.waypoints.len() - 1);

        let plan_release = PlanRelease {
            waypoint_id: released_wp_idx as u64,
            plan_id: plan.plan_id.clone(),
        };
        if let Some(state) = self.active_robots.get_mut(robot_id) {
            state.max_released_waypoint = released_wp_idx;
        }

        // --- Dynamic grid resizing ---
        let mut min_x = f32::MAX;
        let mut min_y = f32::MAX;
        let mut max_x = f32::MIN;
        let mut max_y = f32::MIN;

        for r_state in self.active_robots.values() {
            if let Some(r_progress) = &r_state.latest_progress {
                min_x = min_x.min(r_progress.pose.pose.position.x as f32);
                min_y = min_y.min(r_progress.pose.pose.position.y as f32);
                max_x = max_x.max(r_progress.pose.pose.position.x as f32);
                max_y = max_y.max(r_progress.pose.pose.position.y as f32);
            }
            if let Some(r_plan) = &r_state.plan {
                for wp in &r_plan.waypoints {
                    min_x = min_x.min(wp.position[0]);
                    min_y = min_y.min(wp.position[1]);
                    max_x = max_x.max(wp.position[0]);
                    max_y = max_y.max(wp.position[1]);
                }
            }
        }

        let current_min_x = self.grid_origin.position.x as f32;
        let current_min_y = self.grid_origin.position.y as f32;
        let current_max_x = current_min_x + (self.grid_width as f32 * self.grid_resolution);
        let current_max_y = current_min_y + (self.grid_height as f32 * self.grid_resolution);

        if min_x.is_finite()
            && min_y.is_finite()
            && max_x.is_finite()
            && max_y.is_finite()
            && min_x <= max_x
            && min_y <= max_y
            && (min_x < current_min_x
                || min_y < current_min_y
                || max_x > current_max_x
                || max_y > current_max_y)
        {
            let new_min_x = min_x - 20.0;
            let new_min_y = min_y - 20.0;
            let new_max_x = max_x + 20.0;
            let new_max_y = max_y + 20.0;

            let cand_w = ((new_max_x - new_min_x) / self.grid_resolution).ceil();
            let cand_h = ((new_max_y - new_min_y) / self.grid_resolution).ceil();
            if cand_w.is_finite()
                && cand_h.is_finite()
                && cand_w >= 1.0
                && cand_h >= 1.0
                && cand_w <= (u32::MAX as f32)
                && cand_h <= (u32::MAX as f32)
            {
                let new_w = cand_w as u32;
                let new_h = cand_h as u32;
                if (new_w as usize)
                    .checked_mul(new_h as usize)
                    .is_some_and(|cells| cells <= MAX_GRID_CELLS)
                {
                    self.grid_origin.position.x = new_min_x as f64;
                    self.grid_origin.position.y = new_min_y as f64;
                    self.grid_origin.orientation.w = 1.0;
                    self.grid_width = new_w;
                    self.grid_height = new_h;
                    self.rebuild_grid_from_latest_map();
                }
            }
        }
        // --- End dynamic grid resizing ---

        // 2. Generate SafeZone using the cached DFS-reconstructed snapshot and SemanticPlan
        let origin_offset = Vector2::new(
            self.grid_origin.position.x as f32,
            self.grid_origin.position.y as f32,
        );
        let registry_revision = self.plan_registry.revision();
        let cached = match &self.cached_semantic_plan {
            Some(cached)
                if cached.registry_revision == registry_revision
                    && cached.origin_offset == origin_offset =>
            {
                cached
            }
            _ => {
                let mut snapshot = self.plan_registry.get_mapf_snapshot();
                for traj in &mut snapshot.mapf_result.trajectories {
                    for pose in &mut traj.poses {
                        pose.translation.vector -= origin_offset;
                    }
                }
                let semantic_plan = mapf_post(&snapshot.mapf_result);
                #[cfg(test)]
                {
                    self.semantic_plan_rebuilds += 1;
                }
                self.cached_semantic_plan.insert(CachedSemanticPlan {
                    registry_revision,
                    origin_offset,
                    snapshot,
                    semantic_plan,
                })
            }
        };
        let snapshot = &cached.snapshot;

        let mut current_positions = Vec::with_capacity(snapshot.included_robots.len());
        for (idx, r_name) in snapshot.included_robots.iter().enumerate() {
            let r_state = &self.active_robots[r_name];
            let real_position = if let Some(r_progress) = &r_state.latest_progress {
                (
                    r_progress.pose.pose.position.x as f32 - origin_offset.x,
                    r_progress.pose.pose.position.y as f32 - origin_offset.y,
                )
            } else {
                (0.0, 0.0)
            };

            let max_traj_idx = snapshot
                .mapf_result
                .trajectories
                .get(idx)
                .map(|t| t.poses.len().saturating_sub(1))
                .unwrap_or(0);

            let semantic_position = semantic_waypoints
                .get(r_name)
                .map(|sem| {
                    let global_idx = snapshot
                        .get_global_waypoint_index(r_name, sem.trajectory_index)
                        .unwrap_or(0)
                        .min(max_traj_idx);
                    SemanticWaypoint {
                        agent: idx,
                        trajectory_index: global_idx,
                    }
                })
                .unwrap_or(SemanticWaypoint {
                    agent: idx,
                    trajectory_index: 0,
                });
            current_positions.push(CurrentPosition {
                semantic_position,
                real_position,
            });
        }

        let allocation_field = self.grid.allocate_trajectory_with_semantic_plan(
            &snapshot.mapf_result,
            &current_positions,
            &cached.semantic_plan,
        );

        let Some(snapshot_agent_idx) = snapshot.get_agent_index(robot_id) else {
            return Ok(ExecutionStepOutput {
                plan_release: Some(plan_release),
                safe_zone: None,
                plan_error,
            });
        };
        let mut positions = allocation_field
            .get_alloc_for_agent(snapshot_agent_idx)
            .unwrap_or_default();

        let plan = self
            .active_robots
            .get(robot_id)
            .and_then(|s| s.plan.as_ref())
            .ok_or_else(|| format!("Robot '{robot_id}' has no active plan"))?;
        let target_wp = &plan.waypoints[released_wp_idx];
        let target_x = target_wp.position[0];
        let target_y = target_wp.position[1];
        let mut injected: Vec<(usize, usize)> = Vec::with_capacity(2);
        for &(wx, wy) in &[(current_x, current_y), (target_x, target_y)] {
            let (gx, gy) = self
                .grid
                .from_world_coords(wx - origin_offset.x, wy - origin_offset.y);
            if gx >= 0 && gy >= 0 {
                let (ux, uy) = (gx as usize, gy as usize);
                if ux < self.grid_width as usize
                    && uy < self.grid_height as usize
                    && allocation_field.get_allocation(gx, gy).is_none()
                    && !injected.contains(&(ux, uy))
                {
                    injected.push((ux, uy));
                    positions.push((ux, uy));
                }
            }
        }
        let target_ori = target_orientation(plan, released_wp_idx);
        let target_tolerance = target_wp
            .arrival_constraints
            .regions
            .first()
            .map(|r| r.tolerance)
            .filter(|&t| t > 0.0)
            .unwrap_or(0.2);
        let target_nodes = target_wp.arrival_constraints.nodes.clone();
        let target_progress = target_wp.progress;

        let costmap_origin = self.grid_origin.clone();

        let costmap = Self::to_costmap_msg(
            &positions,
            self.grid_width,
            self.grid_height,
            self.grid_resolution,
            costmap_origin,
            msg.pose.header.stamp.clone(),
        )?;

        let plan_id = plan.plan_id.clone();
        let target_waypoint = vec![released_wp_idx as u64]
            .try_into()
            .map_err(|e| format!("Failed to encode target_waypoint: {e:?}"))?;

        // We need to update safezones all the time.
        // TODO(arjoc) see if we can update safezones only when there are changes in the
        // shape of the safe zone or target to limit network traffic.
        let state = self
            .active_robots
            .get_mut(robot_id)
            .ok_or_else(|| format!("Robot '{robot_id}' missing from active_robots"))?;
        state.safe_zone_version += 1;

        let safe_zone = SafeZone {
            incremental_target: DestinationConstraints {
                regions: vec![rmf_prototype_msgs::msg::TargetRegion {
                    tolerance: target_tolerance,
                    region: rmf_prototype_msgs::msg::Region {
                        points: vec![target_x, target_y],
                        hint: rmf_prototype_msgs::msg::Region::HINT_POINT,
                    },
                    orientations: vec![target_ori],
                }],
                nodes: target_nodes,
            },
            costmap,
            target_waypoint,
            last_waypoint: curr_wp_idx as u64,
            target_progress,
            id: SafeZoneId {
                plan_id,
                safe_zone_version: state.safe_zone_version,
            },
        };

        Ok(ExecutionStepOutput {
            plan_release: Some(plan_release),
            safe_zone: Some(safe_zone),
            plan_error,
        })
    }

    fn update_route_blockage(&mut self, robot_id: &str) -> Option<PlanError> {
        let map = self.latest_map.as_ref()?;
        let state = self.active_robots.get_mut(robot_id)?;
        let (Some(plan), Some(progress)) = (state.plan.as_ref(), state.latest_progress.as_ref())
        else {
            return None;
        };

        let curr_idx = state.reached_waypoint;
        let remaining_len = plan.waypoints.len().saturating_sub(curr_idx + 1);
        let mut route = Vec::with_capacity(remaining_len + 1);
        if let Some(curr_wp) = plan.waypoints.get(curr_idx) {
            route.push((curr_wp.position[0], curr_wp.position[1]));
        } else {
            route.push((
                progress.pose.pose.position.x as f32,
                progress.pose.pose.position.y as f32,
            ));
        }
        for wp in plan.waypoints.iter().skip(curr_idx + 1) {
            route.push((wp.position[0], wp.position[1]));
        }

        let blocked = route_intersects_map(map, &route, state.radius);
        let plan_id = plan.plan_id.clone();
        if !state
            .blockage_monitor
            .observe(blocked, &plan_id, Instant::now())
        {
            return None;
        }

        Some(PlanError {
            error: rmf_prototype_msgs::msg::Error {
                code: PlanError::CODE_PATH_BLOCKED,
                message: format!("Updated map blocks the remaining route for {robot_id}"),
                parameters: String::new(),
            },
            plan_id,
        })
    }

    /// Whether we can generate a release and safe zone for `robot_id`.
    fn ready_to_execute(&self, robot_id: &str) -> bool {
        self.active_robots
            .get(robot_id)
            .is_some_and(|state| state.latest_progress.is_some() && state.plan.is_some())
    }

    pub fn to_costmap_msg(
        positions: &[(usize, usize)],
        width: u32,
        height: u32,
        resolution: f32,
        origin: Pose,
        stamp: builtin_interfaces::msg::Time,
    ) -> Result<Costmap, String> {
        if width == 0 || height == 0 {
            return Err(format!(
                "Costmap dimensions must be non-zero, got {width}x{height}"
            ));
        }
        if !resolution.is_finite() || resolution <= 0.0 {
            return Err(format!(
                "Costmap resolution must be finite and positive, got {resolution}"
            ));
        }
        let total_cells = (width as usize)
            .checked_mul(height as usize)
            .ok_or_else(|| format!("Costmap dimensions overflow usize: {width}x{height}"))?;
        if total_cells > MAX_GRID_CELLS {
            return Err(format!(
                "Costmap cell count {total_cells} ({width}x{height}) exceeds maximum {MAX_GRID_CELLS}"
            ));
        }

        let mut data = vec![254u8; total_cells];
        for &(x, y) in positions {
            if x < width as usize && y < height as usize {
                // Grid2D from mapf_post returns y with top-left origin (i.e. flipped)
                // We need to invert y back for ROS Costmap which expects bottom-left origin
                let inverted_y = (height as usize - 1) - y;
                let index = inverted_y * (width as usize) + x;
                data[index] = 0;
            }
        }

        Ok(Costmap {
            header: std_msgs::msg::Header {
                stamp: stamp.clone(),
                frame_id: "map".to_string(),
            },
            metadata: nav2_msgs::msg::CostmapMetaData {
                map_load_time: stamp.clone(),
                update_time: stamp,
                layer: "safe_zone".to_string(),
                resolution,
                size_x: width,
                size_y: height,
                origin,
            },
            data,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{target_orientation, target_yaw, PlanExecutor, PlanExecutorConfig};
    use ros_env::{
        geometry_msgs::msg::Pose,
        nav_msgs::msg::OccupancyGrid,
        rmf_prototype_msgs::msg::{Plan, PlanId, Progress, TrafficDependency, Waypoint},
    };

    fn plan_with_positions(positions: &[[f32; 2]]) -> Plan {
        Plan {
            waypoints: positions
                .iter()
                .enumerate()
                .map(|(i, position)| Waypoint {
                    position: *position,
                    progress: i as f32,
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        }
    }

    fn progress_at(x: f64, y: f64) -> Progress {
        let mut progress = Progress::default();
        progress.pose.pose.position.x = x;
        progress.pose.pose.position.y = y;
        progress
    }

    fn progress_with_progress(
        x: f64,
        y: f64,
        plan_id: &PlanId,
        reached: u64,
        progress: f32,
    ) -> Progress {
        let mut msg = progress_at(x, y);
        msg.plan_id = plan_id.clone();
        msg.reached_waypoint = reached;
        msg.target_waypoint = reached;
        msg.progress = progress;
        msg
    }

    #[test]
    fn target_yaw_ignores_stationary_wait_waypoints() {
        let plan = plan_with_positions(&[[3.0, 4.0], [3.0, 4.0], [3.0, 4.0], [3.0, 5.0]]);

        assert!((target_yaw(&plan, 3) - std::f32::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn target_yaw_uses_departure_direction_at_trajectory_start() {
        let plan = plan_with_positions(&[[3.0, 4.0], [3.0, 4.0], [2.0, 4.0]]);

        assert!((target_yaw(&plan, 0) - std::f32::consts::PI).abs() < 1e-6);
    }

    #[test]
    fn stationary_trajectory_has_neutral_yaw() {
        let plan = plan_with_positions(&[[3.0, 4.0], [3.0, 4.0]]);

        assert_eq!(target_yaw(&plan, 1), 0.0);
    }

    #[test]
    fn target_yaw_prefers_explicit_arrival_constraint_orientation() {
        use ros_env::rmf_prototype_msgs::msg::{TargetOrientation, TargetRegion};

        let mut plan = plan_with_positions(&[[0.0, 0.0], [5.0, 0.0]]);
        let mut region = TargetRegion::default();
        region.orientations.push(TargetOrientation {
            orientation_radians: -std::f32::consts::FRAC_PI_2,
            ..Default::default()
        });
        plan.waypoints[1].arrival_constraints.regions.push(region);

        assert!((target_yaw(&plan, 1) - (-std::f32::consts::FRAC_PI_2)).abs() < 1e-6);

        // Unconstrained waypoint 0 gets travel heading 0.0 and tolerance PI
        let ori0 = target_orientation(&plan, 0);
        assert!((ori0.orientation_radians - 0.0).abs() < 1e-6);
        assert!((ori0.tolerance_radians - std::f32::consts::PI).abs() < 1e-6);

        // Constrained waypoint 1 gets explicit -PI/2 and preserves the input tolerance (0.0)
        let ori1 = target_orientation(&plan, 1);
        assert!((ori1.orientation_radians - (-std::f32::consts::FRAC_PI_2)).abs() < 1e-6);
        assert!((ori1.tolerance_radians - 0.0).abs() < 1e-6);
    }

    #[test]
    fn executor_releases_and_generates_safe_zone_across_plans_with_stationary_peer() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.5);
        executor.handle_robot_added("robot_2", 0.5);
        executor.handle_robot_added("robot_3", 0.5);

        let mut plan_1 = plan_with_positions(&[[1.0, 1.0], [2.0, 1.0], [3.0, 1.0]]);
        plan_1.plan_id = PlanId {
            plan_version: 1,
            ..Default::default()
        };
        plan_1.plan_id.destination_session.uuid = [1; 16];
        let plan_1_id = plan_1.plan_id.clone();

        let mut plan_2 = plan_with_positions(&[[5.0, 5.0], [6.0, 5.0]]);
        plan_2.plan_id = PlanId {
            plan_version: 1,
            ..Default::default()
        };
        plan_2.plan_id.destination_session.uuid = [2; 16];
        plan_2.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: plan_1_id.clone(),
            required_progress: 2.0,
        }];

        executor.handle_plan("robot_1", plan_1);
        executor.handle_plan("robot_2", plan_2);

        // Localize all three robots (robot_3 has no plan and remains stationary)
        executor
            .handle_progress("robot_1", progress_at(1.0, 1.0))
            .unwrap();
        executor
            .handle_progress("robot_3", progress_at(10.0, 10.0))
            .unwrap();

        // robot_2 is blocked at wp 0 until robot_1 reaches progress 2.0
        let out_blocked = executor
            .handle_progress("robot_2", progress_at(5.0, 5.0))
            .unwrap();
        assert_eq!(out_blocked.plan_release.unwrap().waypoint_id, 0);
        assert!(out_blocked.safe_zone.is_some());

        // Report robot_1 progress = 2.0 on its plan via Progress
        let mut prog_r1_progressed = progress_at(1.0, 1.0);
        prog_r1_progressed.plan_id = plan_1_id.clone();
        prog_r1_progressed.progress = 2.0;
        prog_r1_progressed.reached_waypoint = 2;
        prog_r1_progressed.target_waypoint = 2;
        executor
            .handle_progress("robot_1", prog_r1_progressed)
            .unwrap();

        let out_released = executor
            .handle_progress("robot_2", progress_at(5.0, 5.0))
            .unwrap();
        assert_eq!(out_released.plan_release.unwrap().waypoint_id, 1);
        assert!(out_released.safe_zone.is_some());
    }

    #[test]
    fn handle_plan_does_not_reset_peer_action_follower() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.5);
        executor.handle_robot_added("robot_2", 0.5);

        let mut plan_1 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        plan_1.plan_id.destination_session.uuid = [1; 16];
        let plan_1_id = plan_1.plan_id.clone();

        executor.handle_plan("robot_1", plan_1);
        executor
            .handle_progress("robot_2", progress_at(5.0, 5.0))
            .unwrap();

        // Advance robot_1 to waypoint 2 via Progress (MODE_ACTION + Progress) while pose is off-path
        let mut action_progress = progress_at(0.0, 0.0);
        action_progress.mode = Progress::MODE_ACTION;
        action_progress.plan_id = plan_1_id.clone();
        action_progress.progress = 2.0;
        action_progress.reached_waypoint = 2;
        action_progress.target_waypoint = 2;
        executor
            .handle_progress("robot_1", action_progress.clone())
            .unwrap();
        assert_eq!(
            executor
                .active_robots
                .get("robot_1")
                .unwrap()
                .reached_waypoint,
            2
        );

        // Now send a new plan for robot_2 while robot_1 is still in MODE_ACTION at (0.0, 0.0)
        executor
            .handle_progress("robot_1", action_progress)
            .unwrap();
        let plan_2 = plan_with_positions(&[[5.0, 5.0], [6.0, 5.0]]);
        executor.handle_plan("robot_2", plan_2);

        // robot_1's progress must NOT have been reset back to 0!
        assert_eq!(
            executor
                .active_robots
                .get("robot_1")
                .unwrap()
                .reached_waypoint,
            2
        );
    }

    #[test]
    fn test_plan_executor_config_default_and_builders() {
        let config = PlanExecutorConfig::default();
        assert_eq!(config.grid_width, 20);
        assert_eq!(config.grid_height, 20);
        assert_eq!(config.grid_resolution, 1.0);
        assert_eq!(config.grid_origin.orientation.w, 1.0);

        let mut custom_origin = Pose::default();
        custom_origin.position.x = -10.0;
        custom_origin.position.y = -5.0;
        custom_origin.orientation.w = 1.0;

        let custom_config = PlanExecutorConfig::new(50, 60, 0.5, custom_origin.clone());
        assert_eq!(custom_config.grid_width, 50);
        assert_eq!(custom_config.grid_height, 60);
        assert_eq!(custom_config.grid_resolution, 0.5);
        assert_eq!(custom_config.grid_origin.position.x, -10.0);

        let builder_config = PlanExecutorConfig::default()
            .with_grid_size(100, 200)
            .with_resolution(0.2)
            .with_origin(custom_origin.clone())
            .with_subdivision(5)
            .with_blur_radius(2.0);
        assert_eq!(builder_config.grid_width, 100);
        assert_eq!(builder_config.grid_height, 200);
        assert_eq!(builder_config.grid_resolution, 0.2);
        assert_eq!(builder_config.grid_origin, custom_origin);
        assert_eq!(builder_config.grid_subdivision, 5);
        assert_eq!(builder_config.blur_radius, 2.0);
    }

    #[test]
    fn test_handle_map_with_subdivision_centers_waypoints() {
        let config = PlanExecutorConfig::default()
            .with_subdivision(5)
            .with_blur_radius(2.0);
        let mut plan_executor = PlanExecutor::with_config(config);

        let mut map_msg = OccupancyGrid::default();
        map_msg.info.width = 12;
        map_msg.info.height = 6;
        map_msg.info.resolution = 1.0;
        map_msg.info.origin.position.x = -5.5;
        map_msg.info.origin.position.y = -4.5;
        map_msg.info.origin.orientation.w = 1.0;
        map_msg.data = vec![0; 72];

        let errors = plan_executor.handle_map(map_msg);
        assert!(errors.is_empty());

        assert_eq!(plan_executor.grid_width, 60);
        assert_eq!(plan_executor.grid_height, 30);
        assert!((plan_executor.grid_resolution - 0.2).abs() < 1e-6);
        assert!((plan_executor.grid_origin.position.x - (-5.5)).abs() < 1e-6);
        assert!((plan_executor.grid_origin.position.y - (-4.5)).abs() < 1e-6);
    }

    #[test]
    fn test_handle_map() {
        let mut plan_executor = PlanExecutor::new();
        assert_eq!(plan_executor.grid_width, 20);
        assert_eq!(plan_executor.grid_height, 20);
        assert_eq!(plan_executor.grid_resolution, 1.0);
        assert!(plan_executor.latest_map.is_none());

        // Invalid map with width = 0 should be rejected without updating grid or latest_map
        let mut invalid_map = OccupancyGrid::default();
        invalid_map.info.width = 0;
        invalid_map.info.height = 200;
        invalid_map.info.resolution = 0.05;
        let errors = plan_executor.handle_map(invalid_map);
        assert!(errors.is_empty());
        assert_eq!(plan_executor.grid_width, 20);
        assert!(plan_executor.latest_map.is_none());

        let mut map_msg = OccupancyGrid::default();
        map_msg.info.width = 150;
        map_msg.info.height = 200;
        map_msg.info.resolution = 0.05;
        map_msg.info.origin.position.x = -15.0;
        map_msg.info.origin.position.y = -10.0;
        map_msg.info.origin.orientation.w = 1.0;

        let errors = plan_executor.handle_map(map_msg);
        assert!(errors.is_empty());

        assert_eq!(plan_executor.grid_width, 150);
        assert_eq!(plan_executor.grid_height, 200);
        assert_eq!(plan_executor.grid_resolution, 0.05);
        assert_eq!(plan_executor.grid_origin.position.x, -15.0);
        assert_eq!(plan_executor.grid_origin.position.y, -10.0);
        assert!(plan_executor.latest_map.is_some());
    }

    #[test]
    fn test_uncommanded_robot_execution() {
        let mut plan_executor = PlanExecutor::new();

        // Add two robots
        assert!(plan_executor.handle_robot_added("robot_1", 0.5));
        assert!(plan_executor.handle_robot_added("robot_2", 0.5));

        // Send progress for both robots
        let mut progress1 = Progress::default();
        progress1.pose.pose.position.x = 0.0;
        progress1.pose.pose.position.y = 0.0;
        let out1 = plan_executor
            .handle_progress("robot_1", progress1.clone())
            .unwrap();
        assert!(out1.plan_release.is_none());
        assert!(out1.safe_zone.is_none());

        let mut progress2 = Progress::default();
        progress2.pose.pose.position.x = 5.0;
        progress2.pose.pose.position.y = 5.0;
        let out2 = plan_executor
            .handle_progress("robot_2", progress2.clone())
            .unwrap();
        assert!(out2.plan_release.is_none());
        assert!(out2.safe_zone.is_none());

        // Only give a plan to robot_1. robot_2 remains uncommanded!
        let mut plan1 = Plan::default();
        let mut wp0 = Waypoint::default();
        wp0.position = [0.0, 0.0];
        let mut wp1 = Waypoint::default();
        wp1.position = [2.0, 0.0];
        plan1.waypoints = vec![wp0, wp1];

        assert!(plan_executor.handle_plan("robot_1", plan1));

        // robot_1 progress arrives: it should execute without error even though robot_2 has no plan!
        let out1 = plan_executor.handle_progress("robot_1", progress1).unwrap();
        assert!(out1.plan_release.is_some());
        assert_eq!(out1.plan_release.unwrap().waypoint_id, 1);
        assert!(out1.safe_zone.is_some());

        // robot_2 has no plan, so its progress produces no release or safe zone
        let out2 = plan_executor.handle_progress("robot_2", progress2).unwrap();
        assert!(out2.plan_release.is_none());
        assert!(out2.safe_zone.is_none());
    }

    #[test]
    fn test_blocker_holds_and_releases_plan() {
        let mut plan_executor = PlanExecutor::new();
        plan_executor.handle_robot_added("robot_1", 0.5);
        plan_executor.handle_robot_added("robot_2", 0.5);

        // robot_1 moves from (0,0) -> (1,0) -> (2,0), blocked at wp 1 until robot_2 reaches wp 1
        let mut wp0_r1 = Waypoint::default();
        wp0_r1.position = [0.0, 0.0];
        let mut wp1_r1 = Waypoint::default();
        wp1_r1.position = [1.0, 0.0];
        wp1_r1.departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            required_progress: 1.0,
            ..Default::default()
        }];
        let mut wp2_r1 = Waypoint::default();
        wp2_r1.position = [2.0, 0.0];

        let mut plan1 = Plan::default();
        plan1.waypoints = vec![wp0_r1, wp1_r1, wp2_r1];

        let plan2 = plan_with_positions(&[[0.0, 5.0], [2.0, 5.0]]);

        let plan2_id = plan2.plan_id.clone();
        plan_executor.handle_plan("robot_1", plan1);
        plan_executor.handle_plan("robot_2", plan2);

        let progress2 = progress_with_progress(0.0, 5.0, &plan2_id, 0, 0.0);
        plan_executor.handle_progress("robot_2", progress2).unwrap();

        let mut progress1 = Progress::default();
        progress1.pose.pose.position.x = 0.0;
        progress1.pose.pose.position.y = 0.0;
        let out1 = plan_executor
            .handle_progress("robot_1", progress1.clone())
            .unwrap();
        // Held at waypoint 1 because robot_2 is still at waypoint 0
        assert_eq!(out1.plan_release.unwrap().waypoint_id, 1);

        // Advance robot_2 to waypoint 1 (2.0, 5.0)
        let progress2_reached = progress_with_progress(2.0, 5.0, &plan2_id, 1, 1.0);
        plan_executor
            .handle_progress("robot_2", progress2_reached)
            .unwrap();

        // Now robot_1 should be released up to waypoint 2
        let out1_released = plan_executor.handle_progress("robot_1", progress1).unwrap();
        assert_eq!(out1_released.plan_release.unwrap().waypoint_id, 2);
    }

    #[test]
    fn test_safe_zone_forwards_target_nodes_and_tolerance() {
        use ros_env::rmf_prototype_msgs::msg::{
            GraphElementKey, Region, TargetNode, TargetOrientation, TargetRegion,
        };

        let mut plan_executor = PlanExecutor::new();
        plan_executor.handle_robot_added("robot_1", 0.5);

        let mut plan = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0]]);
        plan.waypoints[1].arrival_constraints.regions = vec![TargetRegion {
            tolerance: 0.42,
            region: Region {
                points: vec![2.0, 0.0],
                hint: Region::HINT_POINT,
            },
            orientations: vec![],
        }];
        let mut key = GraphElementKey::default();
        key.key = vec![42i64].try_into().unwrap();
        key.name = vec!["station_alpha".to_string().into()].try_into().unwrap();
        plan.waypoints[1]
            .arrival_constraints
            .nodes
            .push(TargetNode {
                key,
                orientations: vec![TargetOrientation {
                    orientation_radians: std::f32::consts::FRAC_PI_2,
                    spread_radians: 0.0,
                    tolerance_radians: 0.12,
                }],
            });

        assert!(plan_executor.handle_plan("robot_1", plan));

        let mut progress1 = Progress::default();
        progress1.pose.pose.position.x = 0.0;
        progress1.pose.pose.position.y = 0.0;
        let out = plan_executor.handle_progress("robot_1", progress1).unwrap();
        let sz = out.safe_zone.expect("SafeZone should be emitted");
        assert_eq!(sz.incremental_target.regions.len(), 1);
        assert!((sz.incremental_target.regions[0].tolerance - 0.42).abs() < 1e-5);
        assert_eq!(sz.incremental_target.nodes.len(), 1);
        assert_eq!(sz.incremental_target.nodes[0].key.key.as_slice(), &[42]);
        assert!(
            (sz.incremental_target.regions[0].orientations[0].orientation_radians
                - std::f32::consts::FRAC_PI_2)
                .abs()
                < 1e-5
        );
        assert!(
            (sz.incremental_target.regions[0].orientations[0].tolerance_radians - 0.12).abs()
                < 1e-5
        );
    }

    #[test]
    fn test_intermediate_target_nodes_and_orientations_are_gated_and_forwarded() {
        use ros_env::rmf_prototype_msgs::msg::{
            GraphElementKey, TargetNode, TargetOrientation, TargetRegion,
        };

        let mut plan_executor = PlanExecutor::new();
        plan_executor.handle_robot_added("robot_1", 0.5);

        let mut plan = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0], [6.0, 0.0]]);
        let plan_id = plan.plan_id.clone();

        // Intermediate wp[1] has a TargetNode with an orientation constraint (-pi/2)
        let mut staging_key = GraphElementKey::default();
        staging_key.key = vec![13i64].try_into().unwrap();
        staging_key.name = vec!["staging_node".to_string().into()].try_into().unwrap();
        plan.waypoints[1]
            .arrival_constraints
            .nodes
            .push(TargetNode {
                key: staging_key,
                orientations: vec![TargetOrientation {
                    orientation_radians: -std::f32::consts::FRAC_PI_2,
                    spread_radians: 0.0,
                    tolerance_radians: 0.05,
                }],
            });

        // Intermediate wp[2] has a region orientation constraint (pi) without a TargetNode
        let mut reg = TargetRegion::default();
        reg.tolerance = 0.35;
        reg.orientations.push(TargetOrientation {
            orientation_radians: std::f32::consts::PI,
            spread_radians: 0.0,
            tolerance_radians: 0.1,
        });
        plan.waypoints[2].arrival_constraints.regions = vec![reg];

        assert!(plan_executor.handle_plan("robot_1", plan));

        // 1. At start (0, 0), execution gates at wp[1] and forwards its node + orientation (-pi/2)
        let out1 = plan_executor
            .handle_progress("robot_1", progress_at(0.0, 0.0))
            .unwrap();
        assert_eq!(out1.plan_release.unwrap().waypoint_id, 1);
        let sz1 = out1.safe_zone.expect("SafeZone should be emitted at start");
        assert_eq!(sz1.target_waypoint.as_slice(), &[1]);
        assert!(
            (sz1.incremental_target.regions[0].orientations[0].orientation_radians
                - (-std::f32::consts::FRAC_PI_2))
                .abs()
                < 1e-5
        );
        assert!(
            (sz1.incremental_target.regions[0].orientations[0].tolerance_radians - 0.05).abs()
                < 1e-5
        );
        assert_eq!(sz1.incremental_target.nodes.len(), 1);
        assert_eq!(sz1.incremental_target.nodes[0].key.key.as_slice(), &[13]);

        // 2. At wp[1] (2, 0), execution gates at wp[2] and forwards its region orientation (pi) and tolerance (0.35)
        let out2 = plan_executor
            .handle_progress(
                "robot_1",
                progress_with_progress(2.0, 0.0, &plan_id, 1, 1.0),
            )
            .unwrap();
        assert_eq!(out2.plan_release.unwrap().waypoint_id, 2);
        let sz2 = out2.safe_zone.expect("SafeZone should be emitted at wp[1]");
        assert_eq!(sz2.target_waypoint.as_slice(), &[2]);
        assert!((sz2.incremental_target.regions[0].tolerance - 0.35).abs() < 1e-5);
        assert!(
            (sz2.incremental_target.regions[0].orientations[0].orientation_radians
                - std::f32::consts::PI)
                .abs()
                < 1e-5
        );
        assert!(
            (sz2.incremental_target.regions[0].orientations[0].tolerance_radians - 0.1).abs()
                < 1e-5
        );

        // 3. At wp[2] (4, 0), execution releases to final wp[3]
        let out3 = plan_executor
            .handle_progress(
                "robot_1",
                progress_with_progress(4.0, 0.0, &plan_id, 2, 2.0),
            )
            .unwrap();
        assert_eq!(out3.plan_release.unwrap().waypoint_id, 3);
    }

    #[test]
    fn test_multi_node_waypoint_orientation_interaction() {
        use ros_env::rmf_prototype_msgs::msg::{GraphElementKey, TargetNode, TargetOrientation};

        let mut plan_executor = PlanExecutor::new();
        plan_executor.handle_robot_added("robot_1", 0.5);

        let mut plan = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0]]);

        // Node 1 has no orientation specified
        let mut key1 = GraphElementKey::default();
        key1.key = vec![101i64].try_into().unwrap();
        key1.name = vec!["node_without_ori".to_string().into()]
            .try_into()
            .unwrap();
        plan.waypoints[1]
            .arrival_constraints
            .nodes
            .push(TargetNode {
                key: key1,
                orientations: vec![],
            });

        // Node 2 specifies an explicit orientation (pi / 3)
        let mut key2 = GraphElementKey::default();
        key2.key = vec![102i64].try_into().unwrap();
        key2.name = vec!["node_with_ori".to_string().into()].try_into().unwrap();
        plan.waypoints[1]
            .arrival_constraints
            .nodes
            .push(TargetNode {
                key: key2,
                orientations: vec![TargetOrientation {
                    orientation_radians: std::f32::consts::FRAC_PI_3,
                    spread_radians: 0.0,
                    tolerance_radians: 0.08,
                }],
            });

        assert!(plan_executor.handle_plan("robot_1", plan));

        let mut progress = Progress::default();
        progress.pose.pose.position.x = 0.0;
        progress.pose.pose.position.y = 0.0;
        let out = plan_executor.handle_progress("robot_1", progress).unwrap();
        let sz = out.safe_zone.expect("SafeZone should be emitted");

        // The resolved target orientation on the SafeZone region should come from Node 2 (pi / 3)
        assert!(
            (sz.incremental_target.regions[0].orientations[0].orientation_radians
                - std::f32::consts::FRAC_PI_3)
                .abs()
                < 1e-5
        );
        assert!(
            (sz.incremental_target.regions[0].orientations[0].tolerance_radians - 0.08).abs()
                < 1e-5
        );

        // Both nodes are preserved in order; Node 1 keeps empty orientations and Node 2 keeps pi / 3
        assert_eq!(sz.incremental_target.nodes.len(), 2);
        assert!(sz.incremental_target.nodes[0].orientations.is_empty());
        assert_eq!(sz.incremental_target.nodes[1].orientations.len(), 1);
        assert!(
            (sz.incremental_target.nodes[1].orientations[0].orientation_radians
                - std::f32::consts::FRAC_PI_3)
                .abs()
                < 1e-5
        );
    }

    #[test]
    fn test_blocker_holds_on_newer_plan_version_of_same_session() {
        let mut plan_executor = PlanExecutor::new();
        plan_executor.handle_robot_added("robot_1", 0.5);
        plan_executor.handle_robot_added("robot_2", 0.5);

        let mut plan_r2_v1 = plan_with_positions(&[[5.0, 0.0], [4.0, 0.0], [3.0, 0.0]]);
        plan_r2_v1.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v1.plan_id.plan_version = 1;
        let r2_v1_id = plan_r2_v1.plan_id.clone();

        let mut plan_r1_v1 = plan_with_positions(&[[-2.0, 0.0], [1.0, 0.0], [5.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        plan_r1_v1.waypoints[1].departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            plan_id: r2_v1_id,
            required_progress: 2.0,
        }];

        plan_executor.handle_plan("robot_1", plan_r1_v1);
        plan_executor.handle_plan("robot_2", plan_r2_v1);
        plan_executor
            .handle_progress("robot_2", progress_at(5.0, 0.0))
            .unwrap();

        // robot_1 is held at wp 1 while robot_2 is on plan_version = 1 at wp 0
        let out1 = plan_executor
            .handle_progress("robot_1", progress_at(-2.0, 0.0))
            .unwrap();
        assert_eq!(out1.plan_release.unwrap().waypoint_id, 1);

        // Now robot_2 receives replan (plan_version = 2) of the SAME destination session
        // before robot_1 receives its matching plan_version = 2.
        let mut plan_r2_v2 = plan_with_positions(&[[5.0, 0.0], [4.0, 0.0], [3.0, 0.0]]);
        plan_r2_v2.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v2.plan_id.plan_version = 2;
        plan_executor.handle_plan("robot_2", plan_r2_v2);

        // robot_1 must STILL be held at wp 1 (not prematurely released!)
        let out1_still_held = plan_executor
            .handle_progress("robot_1", progress_at(-2.0, 0.0))
            .unwrap();
        assert_eq!(out1_still_held.plan_release.unwrap().waypoint_id, 1);

        // If robot_2 moves on to a DIFFERENT destination session before robot_1 receives
        // an updated plan, robot_1 must also stay held until its plan is updated.
        let mut plan_r2_new_session = plan_with_positions(&[[5.0, 0.0], [6.0, 0.0]]);
        plan_r2_new_session.plan_id.destination_session.uuid = [99; 16];
        plan_r2_new_session.plan_id.plan_version = 0;
        plan_executor.handle_plan("robot_2", plan_r2_new_session);

        let out1_new_session = plan_executor
            .handle_progress("robot_1", progress_at(-2.0, 0.0))
            .unwrap();
        assert_eq!(out1_new_session.plan_release.unwrap().waypoint_id, 1);
    }

    #[test]
    fn test_subdivision_expands_obstacles_survives_dynamic_resize_and_injects_endpoints() {
        let config = PlanExecutorConfig::default()
            .with_subdivision(4)
            .with_blur_radius(4.0);
        let mut executor = PlanExecutor::with_config(config);
        executor.handle_robot_added("robot_1", 0.5);
        assert!((executor.grid.blur_radius() - 4.0).abs() < 1e-6);

        // 4x4 map at 1.0m resolution with origin (0, 0), occupied cell at (cx=2, cy=1) -> world [2..3, 1..2]
        let mut map_msg = OccupancyGrid::default();
        map_msg.info.width = 4;
        map_msg.info.height = 4;
        map_msg.info.resolution = 1.0;
        map_msg.info.origin.orientation.w = 1.0;
        let mut data = vec![0i8; 16];
        data[1 * 4 + 2] = 100;
        map_msg.data = data;

        assert!(executor.handle_map(map_msg).is_empty());
        assert_eq!(executor.grid_width, 16);
        assert_eq!(executor.grid_height, 16);
        assert!((executor.grid_resolution - 0.25).abs() < 1e-6);

        // Give robot_1 a plan extending outside [0, 4] x [0, 4] to trigger dynamic grid resize,
        // passing right next to world [2..3, 1..2] (within the 4-cell = 1.0m blur_radius)
        let mut plan = plan_with_positions(&[[0.5, 0.5], [6.5, 0.5]]);
        plan.plan_id.destination_session.uuid = [7; 16];
        executor.handle_plan("robot_1", plan);

        let out = executor
            .handle_progress("robot_1", progress_at(0.5, 0.5))
            .unwrap();
        let sz = out.safe_zone.expect("SafeZone should be generated");
        assert!((executor.grid.blur_radius() - 4.0).abs() < 1e-6);

        // Verify all 4x4 subdivided cells inside obstacle [2..3, 1..2] remain lethal (254)
        // in SafeZone costmap even though the lower rows lie within 4 cells of y = 0.5!
        for sub_y in 0..4 {
            for sub_x in 0..4 {
                let wx = 2.0 + (sub_x as f32 + 0.5) * 0.25;
                let wy = 1.0 + (sub_y as f32 + 0.5) * 0.25;
                let cx = ((wx - sz.costmap.metadata.origin.position.x as f32)
                    / sz.costmap.metadata.resolution)
                    .floor() as usize;
                let cy = ((wy - sz.costmap.metadata.origin.position.y as f32)
                    / sz.costmap.metadata.resolution)
                    .floor() as usize;
                let idx = cy * (sz.costmap.metadata.size_x as usize) + cx;
                assert_eq!(
                    sz.costmap.data[idx], 254,
                    "Expected subdivided obstacle cell at ({wx}, {wy}) to stay lethal (254) after resize"
                );
            }
        }

        // Meanwhile an unobstructed cell 2 grid cells away on the -Y side (2.5, -0.1) IS free (0)
        {
            let (wx, wy) = (2.5f32, -0.1f32);
            let cx = ((wx - sz.costmap.metadata.origin.position.x as f32)
                / sz.costmap.metadata.resolution)
                .floor() as usize;
            let cy = ((wy - sz.costmap.metadata.origin.position.y as f32)
                / sz.costmap.metadata.resolution)
                .floor() as usize;
            let idx = cy * (sz.costmap.metadata.size_x as usize) + cx;
            assert_eq!(sz.costmap.data[idx], 0);
        }

        // Verify current (0.5, 0.5) and target (6.5, 0.5) cells are free (0) in SafeZone costmap
        for &(wx, wy) in &[(0.5f32, 0.5f32), (6.5f32, 0.5f32)] {
            let cx = ((wx - sz.costmap.metadata.origin.position.x as f32)
                / sz.costmap.metadata.resolution)
                .floor() as usize;
            let cy = ((wy - sz.costmap.metadata.origin.position.y as f32)
                / sz.costmap.metadata.resolution)
                .floor() as usize;
            let idx = cy * (sz.costmap.metadata.size_x as usize) + cx;
            assert_eq!(
                sz.costmap.data[idx], 0,
                "Expected endpoint ({wx}, {wy}) to be free in SafeZone costmap"
            );
        }
    }

    #[test]
    fn test_handle_map_validates_inputs_and_caps_subdivision_cells() {
        let mut executor = PlanExecutor::with_config(
            PlanExecutorConfig::default()
                .with_subdivision(5)
                .with_blur_radius(f32::NAN),
        );
        assert_eq!(executor.blur_radius, 0.0);

        // Non-finite resolution is rejected
        let mut nan_map = OccupancyGrid::default();
        nan_map.info.width = 10;
        nan_map.info.height = 10;
        nan_map.info.resolution = f32::NAN;
        assert!(executor.handle_map(nan_map).is_empty());
        assert!(executor.latest_map.is_none());

        // Mismatched non-empty data length is rejected
        let mut bad_len_map = OccupancyGrid::default();
        bad_len_map.info.width = 10;
        bad_len_map.info.height = 10;
        bad_len_map.info.resolution = 0.5;
        bad_len_map.data = vec![0; 50];
        assert!(executor.handle_map(bad_len_map).is_empty());
        assert!(executor.latest_map.is_none());

        // Large 1000x1000 map with subdivision=5 (25M cells > MAX_GRID_CELLS=4M) clamps subdiv to 2 (4M cells)
        let mut large_map = OccupancyGrid::default();
        large_map.info.width = 1000;
        large_map.info.height = 1000;
        large_map.info.resolution = 0.1;
        large_map.info.origin.orientation.w = 1.0;
        large_map.data = vec![0; 1_000_000];
        assert!(executor.handle_map(large_map).is_empty());
        assert_eq!(executor.grid_width, 2000);
        assert_eq!(executor.grid_height, 2000);
        assert!((executor.grid_resolution - 0.05).abs() < 1e-6);
    }

    #[test]
    fn test_handle_plan_initial_reached_and_progress_retirement() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.5);
        executor.handle_robot_added("robot_2", 0.5);

        let mut plan_1 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        plan_1.plan_id.destination_session.uuid = [11; 16];
        plan_1.plan_id.plan_version = 1;
        let plan_1_id = plan_1.plan_id.clone();

        // Pre-existing progress for the SAME plan_id with out-of-range reached_waypoint clamps to len - 1
        let mut pre_prog = progress_with_progress(2.0, 0.0, &plan_1_id, 99, 2.0);
        pre_prog.mode = Progress::MODE_NAVIGATING;
        executor.handle_progress("robot_1", pre_prog).unwrap();
        executor.handle_plan("robot_1", plan_1.clone());
        assert_eq!(executor.active_robots["robot_1"].reached_waypoint, 2);

        // New plan version resets reached_waypoint to 0 and keeps progress monotonic
        let mut plan_1_v2 = plan_1;
        plan_1_v2.plan_id.plan_version = 2;
        let plan_1_v2_id = plan_1_v2.plan_id.clone();
        executor.handle_plan("robot_1", plan_1_v2);
        assert_eq!(executor.active_robots["robot_1"].reached_waypoint, 0);

        let mut nav_prog_1 = progress_with_progress(1.0, 0.0, &plan_1_v2_id, 1, 1.0);
        nav_prog_1.mode = Progress::MODE_NAVIGATING;
        executor.handle_progress("robot_1", nav_prog_1).unwrap();
        // Regressing reached_waypoint in subsequent message does not decrease tracked reached_waypoint
        let mut nav_prog_regress = progress_with_progress(0.8, 0.0, &plan_1_v2_id, 0, 0.8);
        nav_prog_regress.mode = Progress::MODE_NAVIGATING;
        executor
            .handle_progress("robot_1", nav_prog_regress)
            .unwrap();
        assert_eq!(executor.active_robots["robot_1"].reached_waypoint, 1);

        // Completing the final waypoint with MODE_IDLE retires robot_1's active plan in PlanRegistry
        // (so waypoint_arrival_times no longer maps robot_1's active plan waypoints, and robot_1
        // transitions to a 1-pose stationary obstacle at its final waypoint for robot_2).
        assert!(executor
            .plan_registry
            .get_mapf_snapshot()
            .get_global_waypoint_index("robot_1", 0)
            .is_some());
        let mut idle_done = progress_with_progress(2.0, 0.0, &plan_1_v2_id, 2, 2.0);
        idle_done.mode = Progress::MODE_IDLE;
        executor.handle_progress("robot_1", idle_done).unwrap();
        let retired_snap = executor.plan_registry.get_mapf_snapshot();
        assert!(retired_snap
            .get_global_waypoint_index("robot_1", 0)
            .is_none());
        let r1_retired_idx = retired_snap.get_agent_index("robot_1").unwrap();
        assert_eq!(
            retired_snap.mapf_result.trajectories[r1_retired_idx]
                .poses
                .len(),
            1
        );

        let mut plan_2 = plan_with_positions(&[[0.0, 2.0], [2.0, 2.0]]);
        plan_2.plan_id.destination_session.uuid = [22; 16];
        executor.handle_plan("robot_2", plan_2);
        let out_r2 = executor
            .handle_progress("robot_2", progress_at(0.0, 2.0))
            .unwrap();
        assert!(out_r2.safe_zone.is_some());
        let snap = executor.plan_registry.get_mapf_snapshot();
        assert!(snap.included_robots.contains(&"robot_1".to_string()));
        assert!(snap.included_robots.contains(&"robot_2".to_string()));
    }

    #[test]
    fn test_spread_radians_is_treated_as_half_width_when_gating_waypoints() {
        use ros_env::rmf_prototype_msgs::msg::{TargetOrientation, TargetRegion};

        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.5);

        // Case A: spread_radians = PI/2 (half-plane, < PI) at wp[1] IS constrained -> gates at wp[1]
        let mut plan_half_plane = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        plan_half_plane.waypoints[1]
            .arrival_constraints
            .regions
            .push(TargetRegion {
                orientations: vec![TargetOrientation {
                    orientation_radians: std::f32::consts::PI,
                    spread_radians: std::f32::consts::FRAC_PI_2,
                    tolerance_radians: 0.0,
                }],
                ..Default::default()
            });
        executor.handle_plan("robot_1", plan_half_plane);
        let out_gated = executor
            .handle_progress("robot_1", progress_at(0.0, 0.0))
            .unwrap();
        assert_eq!(out_gated.plan_release.unwrap().waypoint_id, 1);

        // Case B: spread_radians = PI (full circle +/- PI) at wp[1] is unconstrained -> releases to wp[2]
        let mut plan_full_circle = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        plan_full_circle.plan_id.plan_version = 1;
        plan_full_circle.waypoints[1]
            .arrival_constraints
            .regions
            .push(TargetRegion {
                orientations: vec![TargetOrientation {
                    orientation_radians: 0.0,
                    spread_radians: std::f32::consts::PI,
                    tolerance_radians: 0.0,
                }],
                ..Default::default()
            });
        executor.handle_plan("robot_1", plan_full_circle);
        let out_unconstrained = executor
            .handle_progress("robot_1", progress_at(0.0, 0.0))
            .unwrap();
        assert_eq!(out_unconstrained.plan_release.unwrap().waypoint_id, 2);
    }

    #[test]
    fn test_to_costmap_msg_validates_inputs_and_bounds() {
        use ros_env::builtin_interfaces::msg::Time;

        let origin = Pose::default();
        let stamp = Time::default();

        // Zero width or height is rejected
        assert!(
            PlanExecutor::to_costmap_msg(&[(0, 0)], 0, 10, 1.0, origin.clone(), stamp.clone())
                .is_err()
        );
        assert!(
            PlanExecutor::to_costmap_msg(&[(0, 0)], 10, 0, 1.0, origin.clone(), stamp.clone())
                .is_err()
        );

        // Non-positive or non-finite resolution is rejected
        assert!(
            PlanExecutor::to_costmap_msg(&[], 10, 10, 0.0, origin.clone(), stamp.clone()).is_err()
        );
        assert!(
            PlanExecutor::to_costmap_msg(&[], 10, 10, -0.5, origin.clone(), stamp.clone()).is_err()
        );
        assert!(
            PlanExecutor::to_costmap_msg(&[], 10, 10, f32::NAN, origin.clone(), stamp.clone())
                .is_err()
        );
        assert!(PlanExecutor::to_costmap_msg(
            &[],
            10,
            10,
            f32::INFINITY,
            origin.clone(),
            stamp.clone()
        )
        .is_err());

        // Dimensions exceeding MAX_GRID_CELLS or overflowing u32*u32 return Err without panicking or OOM
        assert!(PlanExecutor::to_costmap_msg(
            &[(0, 0)],
            3000,
            3000,
            1.0,
            origin.clone(),
            stamp.clone()
        )
        .is_err());
        assert!(PlanExecutor::to_costmap_msg(
            &[(0, 0)],
            u32::MAX,
            u32::MAX,
            1.0,
            origin.clone(),
            stamp.clone()
        )
        .is_err());

        // Valid grid flips top-left y into ROS bottom-left y and ignores out-of-bounds positions
        let costmap = PlanExecutor::to_costmap_msg(&[(1, 0), (99, 99)], 4, 3, 0.5, origin, stamp)
            .expect("Valid costmap should succeed");
        assert_eq!(costmap.data.len(), 12);
        // (x=1, top-left y=0) -> bottom-left inverted_y = 2 -> index = 2 * 4 + 1 = 9
        assert_eq!(costmap.data[9], 0);
        assert_eq!(costmap.data.iter().filter(|&&c| c == 0).count(), 1);
    }

    #[test]
    fn test_handle_progress_propagates_costmap_and_pose_errors() {
        use super::ExecutionStepOutput;

        let mut executor = PlanExecutor::new();

        // Unregistered robot is a clean no-op and does not pollute plan_registry
        let unregistered_out = executor
            .handle_progress("ghost_robot", progress_at(1.0, 2.0))
            .expect("Unregistered robot should return default output");
        assert_eq!(unregistered_out, ExecutionStepOutput::default());
        assert!(executor
            .plan_registry
            .get_mapf_snapshot()
            .included_robots
            .is_empty());

        executor.handle_robot_added("robot_1", 0.5);
        let plan = plan_with_positions(&[[1.0, 1.0], [2.0, 1.0]]);
        executor.handle_plan("robot_1", plan);

        // Non-finite pose in Progress is rejected with Err
        assert!(executor
            .handle_progress("robot_1", progress_at(f64::NAN, 1.0))
            .is_err());
        assert!(executor
            .handle_progress("robot_1", progress_at(1.0, f64::INFINITY))
            .is_err());
        assert!(executor.active_robots["robot_1"].latest_progress.is_none());

        // Corrupting grid_resolution or exceeding MAX_GRID_CELLS propagates to_costmap_msg Err
        // without incrementing safe_zone_version
        executor.grid_resolution = 0.0;
        let res_err = executor
            .handle_progress("robot_1", progress_at(1.0, 1.0))
            .expect_err("Zero grid_resolution should propagate costmap error");
        assert!(res_err.contains("resolution"));
        assert_eq!(executor.active_robots["robot_1"].safe_zone_version, 0);

        executor.grid_resolution = 1.0;
        executor.grid_width = 3000;
        executor.grid_height = 3000;
        let bounds_err = executor
            .handle_progress("robot_1", progress_at(1.0, 1.0))
            .expect_err("Oversized grid should propagate costmap error");
        assert!(bounds_err.contains("exceeds maximum"));
        assert_eq!(executor.active_robots["robot_1"].safe_zone_version, 0);
    }

    #[test]
    fn test_retained_plan_does_not_rewind_release_or_deadlock_when_blocker_replans_around_it() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.45);
        executor.handle_robot_added("robot_2", 0.45);

        let mut plan_r1_v0 = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        plan_r1_v0.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v0.plan_id.plan_version = 0;
        let r1_v0_id = plan_r1_v0.plan_id.clone();

        let mut plan_r2_v0 =
            plan_with_positions(&[[6.0, 0.0], [5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v0.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v0.plan_id.plan_version = 0;
        let r2_v0_id = plan_r2_v0.plan_id.clone();
        plan_r2_v0.waypoints[2].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v0_id.clone(),
            required_progress: 1.0,
        }];

        executor.handle_plan("robot_1", plan_r1_v0);
        executor.handle_plan("robot_2", plan_r2_v0);

        // robot_1 reaches progress 1.0 on v0, satisfying robot_2's wp 2 blocker and
        // releasing robot_2 all the way to wp 4.
        let mut r1_prog_v0 = progress_at(2.0, 0.0);
        r1_prog_v0.plan_id = r1_v0_id;
        r1_prog_v0.reached_waypoint = 1;
        r1_prog_v0.progress = 1.0;
        executor.handle_progress("robot_1", r1_prog_v0).unwrap();

        let mut r2_prog_wp1 = progress_at(5.0, 0.0);
        r2_prog_wp1.plan_id = r2_v0_id.clone();
        r2_prog_wp1.reached_waypoint = 1;
        r2_prog_wp1.progress = 1.0;
        let r2_before = executor
            .handle_progress("robot_2", r2_prog_wp1.clone())
            .unwrap();
        assert_eq!(r2_before.plan_release.unwrap().waypoint_id, 4);

        // Now a partial replan replaces robot_1 with v1 (yielding to robot_2 v0 >= 3)
        // while robot_2 stays on its retained plan v0.
        let mut plan_r1_v1 = plan_with_positions(&[[2.0, 0.0], [3.0, 0.0], [6.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        let r1_v1_id = plan_r1_v1.plan_id.clone();
        plan_r1_v1.waypoints[1].departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            plan_id: r2_v0_id.clone(),
            required_progress: 3.0,
        }];
        executor.handle_plan("robot_1", plan_r1_v1);

        let mut r1_prog_v1 = progress_at(2.0, 0.0);
        r1_prog_v1.plan_id = r1_v1_id;
        r1_prog_v1.reached_waypoint = 0;
        r1_prog_v1.progress = 0.0;
        let r1_held = executor
            .handle_progress("robot_1", r1_prog_v1.clone())
            .unwrap();
        assert_eq!(r1_held.plan_release.unwrap().waypoint_id, 1);

        // robot_2's release must NOT rewind from wp 4 back to wp 2.
        let r2_after = executor.handle_progress("robot_2", r2_prog_wp1).unwrap();
        assert_eq!(r2_after.plan_release.unwrap().waypoint_id, 4);

        // Once robot_2 advances to wp 3, robot_1 (v1) is unblocked to wp 2.
        let mut r2_prog_wp3 = progress_at(2.0, 0.0);
        r2_prog_wp3.plan_id = r2_v0_id;
        r2_prog_wp3.reached_waypoint = 3;
        r2_prog_wp3.progress = 3.0;
        executor.handle_progress("robot_2", r2_prog_wp3).unwrap();

        let r1_unblocked = executor.handle_progress("robot_1", r1_prog_v1).unwrap();
        assert_eq!(r1_unblocked.plan_release.unwrap().waypoint_id, 2);
    }

    #[test]
    fn test_retained_plan_breaks_cross_plan_cycle_even_before_initial_release() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.45);
        executor.handle_robot_added("robot_2", 0.45);

        let mut plan_r1_v0 = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        plan_r1_v0.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v0.plan_id.plan_version = 0;
        let r1_v0_id = plan_r1_v0.plan_id.clone();

        let mut plan_r2_v0 =
            plan_with_positions(&[[6.0, 0.0], [5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v0.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v0.plan_id.plan_version = 0;
        let r2_v0_id = plan_r2_v0.plan_id.clone();
        plan_r2_v0.waypoints[2].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v0_id.clone(),
            required_progress: 1.0,
        }];

        executor.handle_plan("robot_1", plan_r1_v0);
        executor.handle_plan("robot_2", plan_r2_v0);

        // robot_1 has NOT reached progress 1.0 yet, so robot_2 is initially held at wp 2.
        let mut r1_prog_v0 = progress_at(0.0, 0.0);
        r1_prog_v0.plan_id = r1_v0_id;
        executor.handle_progress("robot_1", r1_prog_v0).unwrap();

        let mut r2_prog_wp1 = progress_at(5.0, 0.0);
        r2_prog_wp1.plan_id = r2_v0_id.clone();
        r2_prog_wp1.reached_waypoint = 1;
        r2_prog_wp1.progress = 1.0;
        let r2_held = executor
            .handle_progress("robot_2", r2_prog_wp1.clone())
            .unwrap();
        assert_eq!(r2_held.plan_release.unwrap().waypoint_id, 2);

        // Partial replan replaces robot_1 with v1 yielding to robot_2 v0 >= 3 while
        // robot_2 stays on v0. Because robot_1 v1 depends on robot_2 v0, robot_2's
        // obsolete blocker on robot_1 v0 must release so the pair does not deadlock.
        let mut plan_r1_v1 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [4.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        plan_r1_v1.waypoints[1].departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            plan_id: r2_v0_id,
            required_progress: 3.0,
        }];
        executor.handle_plan("robot_1", plan_r1_v1);

        let r2_unblocked = executor.handle_progress("robot_2", r2_prog_wp1).unwrap();
        assert_eq!(r2_unblocked.plan_release.unwrap().waypoint_id, 4);
    }

    #[test]
    fn test_max_released_waypoint_clamps_without_reverse_dependency_and_resets_on_new_plan() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.45);
        executor.handle_robot_added("robot_2", 0.45);

        let mut plan_r1_v0 = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        plan_r1_v0.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v0.plan_id.plan_version = 0;
        let r1_v0_id = plan_r1_v0.plan_id.clone();

        let mut plan_r2_v0 =
            plan_with_positions(&[[6.0, 0.0], [5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v0.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v0.plan_id.plan_version = 0;
        let r2_v0_id = plan_r2_v0.plan_id.clone();
        plan_r2_v0.waypoints[2].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v0_id.clone(),
            required_progress: 1.0,
        }];

        executor.handle_plan("robot_1", plan_r1_v0);
        executor.handle_plan("robot_2", plan_r2_v0.clone());

        // robot_1 satisfies v0 blocker, releasing robot_2 to wp 4.
        executor
            .handle_progress(
                "robot_1",
                progress_with_progress(2.0, 0.0, &r1_v0_id, 1, 1.0),
            )
            .unwrap();
        let r2_prog_wp1 = progress_with_progress(5.0, 0.0, &r2_v0_id, 1, 1.0);
        let r2_before = executor
            .handle_progress("robot_2", r2_prog_wp1.clone())
            .unwrap();
        assert_eq!(r2_before.plan_release.unwrap().waypoint_id, 4);

        // robot_1 replans to v1 with NO reverse dependency on robot_2 and reports v1 progress,
        // so blocker_is_satisfied returns false. max_released_waypoint must still prevent rewind.
        let mut plan_r1_v1 = plan_with_positions(&[[2.0, 0.0], [3.0, 0.0], [6.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        let r1_v1_id = plan_r1_v1.plan_id.clone();
        executor.handle_plan("robot_1", plan_r1_v1);
        executor
            .handle_progress(
                "robot_1",
                progress_with_progress(2.0, 0.0, &r1_v1_id, 0, 0.0),
            )
            .unwrap();

        let r2_clamped = executor
            .handle_progress("robot_2", r2_prog_wp1.clone())
            .unwrap();
        assert_eq!(r2_clamped.plan_release.unwrap().waypoint_id, 4);

        // Redelivering the exact same plan_id must not reset max_released_waypoint or rewind.
        executor.handle_plan("robot_2", plan_r2_v0);
        let r2_after_dup = executor.handle_progress("robot_2", r2_prog_wp1).unwrap();
        assert_eq!(r2_after_dup.plan_release.unwrap().waypoint_id, 4);

        // Switching robot_2 to a new plan_version resets max_released_waypoint and holds at wp 1.
        let mut plan_r2_v1 = plan_with_positions(&[[5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v1.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v1.plan_id.plan_version = 1;
        let r2_v1_id = plan_r2_v1.plan_id.clone();
        plan_r2_v1.waypoints[1].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v1_id,
            required_progress: 2.0,
        }];
        executor.handle_plan("robot_2", plan_r2_v1);

        let r2_new_plan = executor
            .handle_progress(
                "robot_2",
                progress_with_progress(5.0, 0.0, &r2_v1_id, 0, 0.0),
            )
            .unwrap();
        assert_eq!(r2_new_plan.plan_release.unwrap().waypoint_id, 1);
    }

    #[test]
    fn test_satisfied_old_plan_progress_not_stalled_by_non_dependent_replan() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.45);
        executor.handle_robot_added("robot_2", 0.45);

        let mut plan_r1_v0 = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        plan_r1_v0.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v0.plan_id.plan_version = 0;
        let r1_v0_id = plan_r1_v0.plan_id.clone();

        let mut plan_r2_v0 =
            plan_with_positions(&[[6.0, 0.0], [5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v0.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v0.plan_id.plan_version = 0;
        let r2_v0_id = plan_r2_v0.plan_id.clone();
        plan_r2_v0.waypoints[2].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v0_id.clone(),
            required_progress: 1.0,
        }];

        executor.handle_plan("robot_1", plan_r1_v0);
        executor.handle_plan("robot_2", plan_r2_v0);

        // robot_1 satisfies the v0 blocker, then immediately receives a new plan without
        // depending on robot_2 before publishing v1 progress (and before robot_2 ticks).
        executor
            .handle_progress(
                "robot_1",
                progress_with_progress(2.0, 0.0, &r1_v0_id, 1, 1.0),
            )
            .unwrap();

        let mut plan_r1_v1 = plan_with_positions(&[[2.0, 0.0], [3.0, 0.0], [6.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        executor.handle_plan("robot_1", plan_r1_v1);

        let r2_out = executor
            .handle_progress(
                "robot_2",
                progress_with_progress(5.0, 0.0, &r2_v0_id, 1, 1.0),
            )
            .unwrap();
        assert_eq!(r2_out.plan_release.unwrap().waypoint_id, 4);
    }

    #[test]
    fn test_passed_or_low_progress_reverse_dependency_does_not_bypass_blocker() {
        let mut executor = PlanExecutor::new();
        executor.handle_robot_added("robot_1", 0.45);
        executor.handle_robot_added("robot_2", 0.45);

        let mut plan_r1_v0 = plan_with_positions(&[[0.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        plan_r1_v0.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v0.plan_id.plan_version = 0;
        let r1_v0_id = plan_r1_v0.plan_id.clone();

        let mut plan_r2_v0 =
            plan_with_positions(&[[6.0, 0.0], [5.0, 0.0], [4.0, 0.0], [2.0, 0.0], [0.0, 0.0]]);
        plan_r2_v0.plan_id.destination_session.uuid = [2; 16];
        plan_r2_v0.plan_id.plan_version = 0;
        let r2_v0_id = plan_r2_v0.plan_id.clone();
        plan_r2_v0.waypoints[2].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: r1_v0_id.clone(),
            required_progress: 1.0,
        }];

        executor.handle_plan("robot_1", plan_r1_v0);
        executor.handle_plan("robot_2", plan_r2_v0);
        executor
            .handle_progress(
                "robot_1",
                progress_with_progress(0.0, 0.0, &r1_v0_id, 0, 0.0),
            )
            .unwrap();

        // Case 1: reverse dependency only requires progress <= 2.0 (reachable without departing
        // wp 2), so there is no cycle and robot_2 must remain held at wp 2.
        let mut plan_r1_v1 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [4.0, 0.0]]);
        plan_r1_v1.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v1.plan_id.plan_version = 1;
        plan_r1_v1.waypoints[1].departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            plan_id: r2_v0_id.clone(),
            required_progress: 2.0,
        }];
        executor.handle_plan("robot_1", plan_r1_v1);

        let r2_prog_wp1 = progress_with_progress(5.0, 0.0, &r2_v0_id, 1, 1.0);
        let r2_held_low_req = executor
            .handle_progress("robot_2", r2_prog_wp1.clone())
            .unwrap();
        assert_eq!(r2_held_low_req.plan_release.unwrap().waypoint_id, 2);

        // Case 2: reverse dependency requires progress > 2.0, but sits on wp 0 which robot_1
        // has already passed (reached_waypoint = 1), so robot_2 must still remain held at wp 2.
        let mut plan_r1_v2 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [4.0, 0.0]]);
        plan_r1_v2.plan_id.destination_session.uuid = [1; 16];
        plan_r1_v2.plan_id.plan_version = 2;
        let r1_v2_id = plan_r1_v2.plan_id.clone();
        plan_r1_v2.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_2".to_string(),
            plan_id: r2_v0_id,
            required_progress: 3.0,
        }];
        executor.handle_plan("robot_1", plan_r1_v2);
        executor
            .handle_progress(
                "robot_1",
                progress_with_progress(1.0, 0.0, &r1_v2_id, 1, 1.0),
            )
            .unwrap();

        let r2_held_passed = executor.handle_progress("robot_2", r2_prog_wp1).unwrap();
        assert_eq!(r2_held_passed.plan_release.unwrap().waypoint_id, 2);
    }

    #[test]
    fn semantic_plan_cache_reused_across_progress_and_invalidated_on_plan_changes() {
        let mut exec = PlanExecutor::new();
        exec.handle_robot_added("r1", 0.4);
        exec.handle_robot_added("r2", 0.4);

        let mut plan1 = plan_with_positions(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        plan1.plan_id.destination_session.uuid = [10; 16];
        plan1.plan_id.plan_version = 1;
        let pid1 = plan1.plan_id.clone();
        exec.handle_plan("r1", plan1);

        // Stationary peer reports initial position
        exec.handle_progress("r2", progress_at(5.0, 5.0)).unwrap();

        // First progress tick builds the SemanticPlan once
        exec.handle_progress("r1", progress_with_progress(0.0, 0.0, &pid1, 0, 0.0))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 1);

        // Subsequent progress ticks along the active plan and stationary jitter within 1 cm deadband reuse cache
        exec.handle_progress("r1", progress_with_progress(0.5, 0.0, &pid1, 0, 0.5))
            .unwrap();
        exec.handle_progress("r1", progress_with_progress(1.0, 0.0, &pid1, 1, 1.0))
            .unwrap();
        exec.handle_progress("r2", progress_at(5.005, 5.0)).unwrap();
        exec.handle_progress("r1", progress_with_progress(1.5, 0.0, &pid1, 1, 1.5))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 1);

        // Stationary peer movement exceeding the 1 cm deadband invalidates the cache
        exec.handle_progress("r2", progress_at(5.02, 5.0)).unwrap();
        exec.handle_progress("r1", progress_with_progress(1.6, 0.0, &pid1, 1, 1.6))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 2);

        // Dynamic grid resize shifting origin_offset invalidates the cache even with unchanged revision
        exec.handle_progress("r1", progress_with_progress(-5.0, 0.0, &pid1, 1, 1.7))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 3);

        // Adding a new plan for r2 invalidates the cache
        let mut plan2 = plan_with_positions(&[[5.0, 5.0], [5.0, 6.0]]);
        plan2.plan_id.destination_session.uuid = [20; 16];
        plan2.plan_id.plan_version = 1;
        exec.handle_plan("r2", plan2);
        exec.handle_progress("r1", progress_with_progress(1.8, 0.0, &pid1, 1, 1.8))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 4);

        // Removing a robot invalidates the cache
        assert!(exec.handle_robot_removed("r2"));
        exec.handle_progress("r1", progress_with_progress(1.9, 0.0, &pid1, 1, 1.9))
            .unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 5);

        // Retiring r1's completed plan invalidates the cache on the next tick
        let mut done_prog = progress_with_progress(2.0, 0.0, &pid1, 2, 2.0);
        done_prog.mode = Progress::MODE_IDLE;
        exec.handle_progress("r1", done_prog).unwrap();
        assert_eq!(exec.semantic_plan_rebuilds, 6);
    }
}
