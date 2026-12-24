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

use mapf_post::{
    na::{Isometry2, Vector2},
    shape::{Ball, Shape},
    MapfResult, SemanticPlan, SemanticWaypoint, Trajectory,
};
use ros_env::rmf_prototype_msgs::msg::{Plan, PlanId, TrafficDependency};
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    sync::Arc,
};

type WaypointKey<'a> = (&'a str, usize);
type WaypointTimes = Option<(usize, Option<usize>)>;

pub(crate) struct ExecutionSnapshot {
    pub(crate) mapf_result: MapfResult,
    /// Ordered list of robot IDs corresponding to `mapf_result.trajectories`.
    pub(crate) included_robots: Vec<String>,
    /// Maps `(robot_id, local_waypoint_index)` to the global trajectory index
    /// in `mapf_result` reconstructed by DFS over `departure_blockers`.
    waypoint_arrival_times: HashMap<(String, usize), usize>,
}

impl ExecutionSnapshot {
    pub(crate) fn get_global_waypoint_index(
        &self,
        robot: &str,
        local_waypoint_index: usize,
    ) -> Option<usize> {
        self.waypoint_arrival_times
            .get(&(robot.to_string(), local_waypoint_index))
            .copied()
    }

    pub(crate) fn get_agent_index(&self, robot: &str) -> Option<usize> {
        self.included_robots.iter().position(|r| r == robot)
    }
}

/// Tracks active robot plans and reconstructs a unified [`ExecutionSnapshot`]
/// across plans by performing a depth-first search (DFS) over the
/// [`TrafficDependency`] edges stored in each [`Plan`]'s `departure_blockers`.
#[derive(Default, Clone)]
pub(crate) struct PlanRegistry {
    /// Active plans keyed by robot ID (`BTreeMap` ensures deterministic agent ordering).
    active_plans: BTreeMap<String, Plan>,
    /// Most recently completed plan ID per robot so retired blockers remain satisfied
    /// while unseen/staggered-startup blockers still hold.
    completed_plans: HashMap<String, PlanId>,
    /// Robots with no active plan and their stationary position (if known).
    inactive_robots: BTreeMap<String, Option<Isometry2<f32>>>,
    /// Latest known real-world position for each robot.
    latest_positions: HashMap<String, Isometry2<f32>>,
    /// Footprint radius for each registered robot.
    robot_radii: HashMap<String, f32>,
    /// Monotonically incremented whenever the reconstructed [`ExecutionSnapshot`] changes.
    revision: u64,
}

impl PlanRegistry {
    pub(crate) fn revision(&self) -> u64 {
        self.revision
    }

    pub(crate) fn add_robot(&mut self, robot: String, radius: f32) {
        let prev_radius = self.robot_radii.insert(robot.clone(), radius);
        let mut changed = prev_radius != Some(radius);
        if !self.active_plans.contains_key(&robot) {
            let known_pos = self.latest_positions.get(&robot).copied();
            self.inactive_robots.entry(robot).or_insert_with(|| {
                changed = true;
                known_pos
            });
        }
        if changed {
            self.revision += 1;
        }
    }

    pub(crate) fn remove_robot(&mut self, robot: &str) {
        let removed = self.active_plans.remove(robot).is_some()
            | self.inactive_robots.remove(robot).is_some()
            | self.robot_radii.remove(robot).is_some();
        self.completed_plans.remove(robot);
        self.latest_positions.remove(robot);
        if removed {
            self.revision += 1;
        }
    }

    pub(crate) fn update_stationary_position(&mut self, robot: &str, position: Isometry2<f32>) {
        // 1 cm^2 (1e-4 m^2) deadband filters normal localization jitter while still tracking drift.
        const STATIONARY_DEADBAND_SQ: f32 = 1e-4;
        if let Some(slot) = self.latest_positions.get_mut(robot) {
            *slot = position;
        } else {
            self.latest_positions.insert(robot.to_string(), position);
        }
        if let Some(pos) = self.inactive_robots.get_mut(robot) {
            let moved = match pos {
                Some(prev) => {
                    (prev.translation.vector - position.translation.vector).norm_squared()
                        > STATIONARY_DEADBAND_SQ
                }
                None => true,
            };
            if moved {
                *pos = Some(position);
                self.revision += 1;
            }
        }
    }

    pub(crate) fn add_robot_plan(&mut self, robot: String, plan: Plan) {
        self.inactive_robots.remove(&robot);
        self.completed_plans.remove(&robot);
        self.active_plans.insert(robot, plan);
        self.revision += 1;
    }

    pub(crate) fn update_progress(&mut self, robot: &str, progress: usize, plan_id: PlanId) {
        let Some(plan) = self.active_plans.get(robot) else {
            return;
        };
        if plan.plan_id != plan_id {
            return;
        }

        if progress >= plan.waypoints.len() {
            let last_pose = plan
                .waypoints
                .last()
                .map(|wp| Isometry2::new(Vector2::new(wp.position[0], wp.position[1]), 0.0));
            self.active_plans.remove(robot);
            self.completed_plans.insert(robot.to_string(), plan_id);
            self.inactive_robots.insert(robot.to_string(), last_pose);
            self.revision += 1;
        }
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

    fn match_active_blocker<'a>(&'a self, blocker: &TrafficDependency) -> Option<(&'a str, usize)> {
        let (blocker_name, blocker_plan) = self.active_plans.get_key_value(&blocker.name)?;
        let id_matches =
            blocker_plan.plan_id == blocker.plan_id || blocker.plan_id == PlanId::default();
        if !id_matches || blocker_plan.waypoints.is_empty() {
            return None;
        }
        let dep_wp_idx = Self::required_waypoint_index(blocker_plan, blocker.required_progress);
        Some((blocker_name.as_str(), dep_wp_idx))
    }

    fn resolve_departure<'a>(
        &'a self,
        robot: &'a str,
        wp_idx: usize,
        arrival: usize,
        memo: &mut HashMap<WaypointKey<'a>, WaypointTimes>,
        visiting: &mut HashSet<WaypointKey<'a>>,
    ) -> Option<usize> {
        let Some(wp) = self
            .active_plans
            .get(robot)
            .and_then(|plan| plan.waypoints.get(wp_idx))
        else {
            return Some(arrival);
        };

        let mut departure = arrival;
        for blocker in &wp.departure_blockers {
            if let Some((blocker_name, dep_wp_idx)) = self.match_active_blocker(blocker) {
                let (blocker_arrival, _) =
                    self.resolve_waypoint(blocker_name, dep_wp_idx, memo, visiting)?;
                departure = departure.max(blocker_arrival);
                continue;
            }
            let completed_match = blocker.plan_id != PlanId::default()
                && self.completed_plans.get(&blocker.name) == Some(&blocker.plan_id);
            if !completed_match {
                return None;
            }
        }
        Some(departure)
    }

    /// Recursively resolves `(arrival_time, departure_time)` for `(robot, wp_idx)`
    /// via DFS over sequential plan edges and cross-plan `departure_blockers`.
    ///
    /// Returns:
    /// - `None` if an earlier waypoint on `robot`'s plan is held by an unresolved
    ///   blocker (replan arrival skew or staggered startup), making `wp_idx` unreachable.
    /// - `Some((arrival, None))` if `robot` can reach `wp_idx` but cannot depart it
    ///   because a `departure_blocker` is currently unresolved.
    /// - `Some((arrival, Some(departure)))` for a fully resolved waypoint.
    fn resolve_waypoint<'a>(
        &'a self,
        robot: &'a str,
        wp_idx: usize,
        memo: &mut HashMap<WaypointKey<'a>, WaypointTimes>,
        visiting: &mut HashSet<WaypointKey<'a>>,
    ) -> WaypointTimes {
        let key = (robot, wp_idx);
        if let Some(&times) = memo.get(&key) {
            return times;
        }
        if !visiting.insert(key) {
            // Cycle guard: break any malformed cyclic dependency gracefully.
            return Some((0, Some(0)));
        }

        let arrival = if wp_idx == 0 {
            0
        } else if let Some((_, Some(prev_dep))) =
            self.resolve_waypoint(robot, wp_idx - 1, memo, visiting)
        {
            prev_dep + 1
        } else {
            visiting.remove(&key);
            memo.insert(key, None);
            return None;
        };

        let departure = self.resolve_departure(robot, wp_idx, arrival, memo, visiting);
        visiting.remove(&key);
        let result = Some((arrival, departure));
        memo.insert(key, result);
        result
    }

    fn resolve_all_waypoints(&self) -> HashMap<WaypointKey<'_>, WaypointTimes> {
        let mut memo = HashMap::new();
        let mut visiting = HashSet::new();
        for (robot, plan) in &self.active_plans {
            for wp_idx in 0..plan.waypoints.len() {
                self.resolve_waypoint(robot.as_str(), wp_idx, &mut memo, &mut visiting);
            }
        }
        memo
    }

    fn resolve_active_trajectories(
        &self,
        origin_offset: Vector2<f32>,
        memo: &HashMap<WaypointKey<'_>, WaypointTimes>,
    ) -> (
        BTreeMap<String, Vec<Isometry2<f32>>>,
        HashMap<(String, usize), usize>,
    ) {
        let mut trajectories_by_robot: BTreeMap<String, Vec<Isometry2<f32>>> = BTreeMap::new();
        let mut waypoint_arrival_times: HashMap<(String, usize), usize> = HashMap::new();

        for (robot, plan) in &self.active_plans {
            if plan.waypoints.is_empty() {
                continue;
            }
            let mut poses = Vec::new();
            for (wp_idx, wp) in plan.waypoints.iter().enumerate() {
                let Some((arr, dep_opt)) = memo.get(&(robot.as_str(), wp_idx)).copied().flatten()
                else {
                    break;
                };
                waypoint_arrival_times.insert((robot.clone(), wp_idx), arr);
                let pose = Isometry2::new(
                    Vector2::new(
                        wp.position[0] - origin_offset.x,
                        wp.position[1] - origin_offset.y,
                    ),
                    0.0,
                );
                let hold_steps = dep_opt.map(|dep| dep.saturating_sub(arr) + 1).unwrap_or(1);
                poses.extend(std::iter::repeat_n(pose, hold_steps));
                if dep_opt.is_none() {
                    break;
                }
            }
            if !poses.is_empty() {
                trajectories_by_robot.insert(robot.clone(), poses);
            }
        }

        (trajectories_by_robot, waypoint_arrival_times)
    }

    fn collect_semantic_dependencies(
        &self,
        memo: &HashMap<WaypointKey<'_>, WaypointTimes>,
        robot_to_agent: &HashMap<String, usize>,
    ) -> Vec<(SemanticWaypoint, SemanticWaypoint)> {
        let mut dependencies = Vec::new();
        for (robot, plan) in &self.active_plans {
            let Some(&agent_idx) = robot_to_agent.get(robot) else {
                continue;
            };
            for (wp_idx, wp) in plan.waypoints.iter().enumerate() {
                let Some((arr, Some(_))) = memo.get(&(robot.as_str(), wp_idx)).copied().flatten()
                else {
                    continue;
                };
                for blocker in &wp.departure_blockers {
                    let Some((blocker_name, req_wp)) = self.match_active_blocker(blocker) else {
                        continue;
                    };
                    let Some(&blocker_agent_idx) = robot_to_agent.get(blocker_name) else {
                        continue;
                    };
                    let Some((blocker_arrival, _)) =
                        memo.get(&(blocker_name, req_wp)).copied().flatten()
                    else {
                        continue;
                    };
                    let Some(prereq_idx) = blocker_arrival.checked_sub(1) else {
                        continue;
                    };
                    dependencies.push((
                        SemanticWaypoint {
                            agent: agent_idx,
                            trajectory_index: arr,
                        },
                        SemanticWaypoint {
                            agent: blocker_agent_idx,
                            trajectory_index: prereq_idx,
                        },
                    ));
                }
            }
        }
        dependencies
    }

    #[cfg(test)]
    pub(crate) fn get_mapf_snapshot(&self) -> ExecutionSnapshot {
        let (mut snapshot, _) = self.build_semantic_snapshot(Vector2::zeros());
        let total_len = snapshot
            .mapf_result
            .trajectories
            .iter()
            .map(|traj| traj.poses.len())
            .max()
            .unwrap_or(0)
            .max(1);

        for traj in &mut snapshot.mapf_result.trajectories {
            if let Some(&last_pose) = traj.poses.last() {
                traj.poses.resize(total_len, last_pose);
            }
        }
        snapshot
    }

    /// Reconstructs an [`ExecutionSnapshot`] and [`SemanticPlan`] directly from
    /// active plans and their serialized `departure_blockers` in O(V + E),
    /// preserving DFS timeline alignment and hold padding while avoiding
    /// geometric `mapf_post` sweep-line recomputation.
    pub(crate) fn build_semantic_snapshot(
        &self,
        origin_offset: Vector2<f32>,
    ) -> (ExecutionSnapshot, SemanticPlan) {
        let memo = self.resolve_all_waypoints();
        let (mut trajectories_by_robot, waypoint_arrival_times) =
            self.resolve_active_trajectories(origin_offset, &memo);

        for (robot, maybe_pos) in &self.inactive_robots {
            if !trajectories_by_robot.contains_key(robot) {
                if let Some(pos) =
                    (*maybe_pos).or_else(|| self.latest_positions.get(robot).copied())
                {
                    let shifted = Isometry2::new(
                        pos.translation.vector - origin_offset,
                        pos.rotation.angle(),
                    );
                    trajectories_by_robot.insert(robot.clone(), vec![shifted]);
                }
            }
        }

        let mut trajectories = Vec::with_capacity(trajectories_by_robot.len());
        let mut footprints = Vec::with_capacity(trajectories_by_robot.len());
        let mut included_robots = Vec::with_capacity(trajectories_by_robot.len());
        let mut trajectory_lengths = Vec::with_capacity(trajectories_by_robot.len());
        let mut robot_to_agent: HashMap<String, usize> =
            HashMap::with_capacity(trajectories_by_robot.len());

        for (robot, poses) in trajectories_by_robot {
            let agent_idx = included_robots.len();
            let radius = self.robot_radii.get(&robot).copied().unwrap_or(0.5);
            trajectory_lengths.push(poses.len());
            robot_to_agent.insert(robot.clone(), agent_idx);
            included_robots.push(robot);
            trajectories.push(Trajectory { poses });
            footprints.push(Arc::new(Ball::new(radius)) as Arc<dyn Shape>);
        }

        let dependencies = self.collect_semantic_dependencies(&memo, &robot_to_agent);
        let semantic_plan = SemanticPlan::from_dependencies(&trajectory_lengths, &dependencies);
        let snapshot = ExecutionSnapshot {
            mapf_result: MapfResult {
                trajectories,
                footprints,
                discretization_timestep: 1.0,
            },
            included_robots,
            waypoint_arrival_times,
        };
        (snapshot, semantic_plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_env::rmf_prototype_msgs::msg::{TrafficDependency, Waypoint};

    fn make_plan(uuid_byte: u8, plan_version: u64, coords: &[[f32; 2]]) -> Plan {
        let mut plan_id = PlanId {
            plan_version,
            ..Default::default()
        };
        plan_id.destination_session.uuid = [uuid_byte; 16];
        Plan {
            plan_id,
            waypoints: coords
                .iter()
                .enumerate()
                .map(|(i, &position)| Waypoint {
                    position,
                    progress: i as f32,
                    ..Default::default()
                })
                .collect(),
            ..Default::default()
        }
    }

    fn xy_coords(traj: &Trajectory) -> Vec<[f32; 2]> {
        traj.poses
            .iter()
            .map(|p| [p.translation.x, p.translation.y])
            .collect()
    }

    #[test]
    fn dfs_reconstructs_cross_plan_timeline_from_traffic_dependencies_and_stationary_holds() {
        let mut registry = PlanRegistry::default();
        registry.add_robot("robot_1".to_string(), 0.5);
        registry.add_robot("robot_2".to_string(), 0.5);
        registry.add_robot("robot_3".to_string(), 0.5);

        registry.update_stationary_position("robot_3", Isometry2::new(Vector2::new(9.0, 9.0), 0.0));

        // Plan 1: robot_1 moves across 3 waypoints (0,0) -> (1,0) -> (2,0)
        let plan_1 = make_plan(1, 1, &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        let plan_1_id = plan_1.plan_id.clone();
        registry.add_robot_plan("robot_1".to_string(), plan_1);

        // Plan 2: robot_2 moves across 2 waypoints (5,0) -> (5,1), blocked at wp 0
        // until robot_1 reaches progress 2.0 (waypoint 2) on plan_1.
        let mut plan_2 = make_plan(2, 1, &[[5.0, 0.0], [5.0, 1.0]]);
        plan_2.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: plan_1_id,
            required_progress: 2.0,
        }];
        registry.add_robot_plan("robot_2".to_string(), plan_2);

        let snapshot = registry.get_mapf_snapshot();
        assert_eq!(snapshot.mapf_result.trajectories.len(), 3);
        assert_eq!(snapshot.get_global_waypoint_index("robot_1", 0), Some(0));
        assert_eq!(snapshot.get_global_waypoint_index("robot_1", 2), Some(2));
        assert_eq!(snapshot.get_global_waypoint_index("robot_2", 0), Some(0));
        assert_eq!(snapshot.get_global_waypoint_index("robot_2", 1), Some(3));

        // robot_1 moves through its 3 waypoints (steps 0, 1, 2), then holds at step 3
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[0]),
            vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.0, 0.0]]
        );

        // robot_2 holds its start position until robot_1 reaches wp 2 at step 2, then moves at step 3
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[1]),
            vec![[5.0, 0.0], [5.0, 0.0], [5.0, 0.0], [5.0, 1.0]]
        );

        // robot_3 is stationary throughout all 4 steps
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[2]),
            vec![[9.0, 9.0], [9.0, 9.0], [9.0, 9.0], [9.0, 9.0]]
        );
    }

    #[test]
    fn completed_plan_transitions_robot_to_stationary_at_final_pose() {
        let mut registry = PlanRegistry::default();
        registry.add_robot("robot_1".to_string(), 0.5);
        registry.add_robot("robot_2".to_string(), 0.5);

        let plan_1 = make_plan(1, 1, &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        let plan_1_id = plan_1.plan_id.clone();
        registry.add_robot_plan("robot_1".to_string(), plan_1);

        let mut plan_2 = make_plan(2, 1, &[[5.0, 0.0], [5.0, 1.0]]);
        plan_2.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: plan_1_id.clone(),
            required_progress: 2.0,
        }];
        registry.add_robot_plan("robot_2".to_string(), plan_2);

        // Mark robot_1's plan as completed
        registry.update_progress("robot_1", 3, plan_1_id);

        let snapshot = registry.get_mapf_snapshot();
        assert_eq!(snapshot.mapf_result.trajectories.len(), 2);
        assert_eq!(snapshot.get_global_waypoint_index("robot_1", 0), None);
        assert_eq!(snapshot.get_global_waypoint_index("robot_2", 0), Some(0));
        assert_eq!(snapshot.get_global_waypoint_index("robot_2", 1), Some(1));

        // Plan 1 is retired; robot_1 is stationary at [2.0, 0.0] while robot_2 runs immediately
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[0]),
            vec![[2.0, 0.0], [2.0, 0.0]]
        );
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[1]),
            vec![[5.0, 0.0], [5.0, 1.0]]
        );
    }

    #[test]
    fn duplicate_add_robot_does_not_overwrite_active_plan_or_stationary_pose() {
        let mut registry = PlanRegistry::default();
        registry.add_robot("robot_1".to_string(), 0.5);
        registry.add_robot("robot_2".to_string(), 0.5);

        registry.update_stationary_position("robot_2", Isometry2::new(Vector2::new(5.0, 0.0), 0.0));

        let plan_1 = make_plan(1, 1, &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        registry.add_robot_plan("robot_1".to_string(), plan_1);

        // Simulate duplicate discovery callbacks re-adding both robots
        registry.add_robot("robot_1".to_string(), 0.5);
        registry.add_robot("robot_2".to_string(), 0.5);
        registry.update_stationary_position("robot_1", Isometry2::new(Vector2::new(0.0, 0.0), 0.0));

        let snapshot = registry.get_mapf_snapshot();
        assert_eq!(snapshot.get_agent_index("robot_1"), Some(0));
        assert_eq!(snapshot.get_agent_index("robot_2"), Some(1));
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[0]),
            vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]
        );
        assert_eq!(
            xy_coords(&snapshot.mapf_result.trajectories[1]),
            vec![[5.0, 0.0], [5.0, 0.0], [5.0, 0.0]]
        );
    }

    #[test]
    fn build_semantic_snapshot_pads_holds_truncates_unresolved_and_releases_completed() {
        let mut registry = PlanRegistry::default();
        registry.add_robot("robot_1".to_string(), 0.5);
        registry.add_robot("robot_2".to_string(), 0.5);

        let plan_1 = make_plan(1, 1, &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        let plan_1_id = plan_1.plan_id.clone();

        let mut plan_2 = make_plan(2, 1, &[[1.0, -1.0], [1.0, 0.0], [1.0, 1.0]]);
        plan_2.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_1".to_string(),
            plan_id: plan_1_id.clone(),
            required_progress: 2.0,
        }];

        // Staggered startup: robot_2's plan arrives before robot_1's plan -> truncated at wp 0
        registry.add_robot_plan("robot_2".to_string(), plan_2);
        let (staggered_snap, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(
            xy_coords(&staggered_snap.mapf_result.trajectories[0]),
            vec![[1.0, -1.0]]
        );

        // Matched plan arrives: robot_2 holds at (1, -1) for t = 0..=2, moves to (1, 0) at t = 3
        registry.add_robot_plan("robot_1".to_string(), plan_1);
        let (matched_snap, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(
            matched_snap.get_global_waypoint_index("robot_2", 0),
            Some(0)
        );
        assert_eq!(
            matched_snap.get_global_waypoint_index("robot_2", 1),
            Some(3)
        );
        assert_eq!(
            matched_snap.get_global_waypoint_index("robot_2", 2),
            Some(4)
        );
        assert_eq!(
            xy_coords(&matched_snap.mapf_result.trajectories[1]),
            vec![
                [1.0, -1.0],
                [1.0, -1.0],
                [1.0, -1.0],
                [1.0, 0.0],
                [1.0, 1.0]
            ]
        );

        // Once robot_1 completes plan_1, robot_2 is unblocked and runs immediately
        registry.update_progress("robot_1", 3, plan_1_id);
        let (done_snap, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(done_snap.get_global_waypoint_index("robot_2", 0), Some(0));
        assert_eq!(done_snap.get_global_waypoint_index("robot_2", 1), Some(1));
        assert_eq!(
            xy_coords(&done_snap.mapf_result.trajectories[1]),
            vec![[1.0, -1.0], [1.0, 0.0], [1.0, 1.0]]
        );
    }

    #[test]
    fn build_semantic_snapshot_handles_transitive_holds_and_default_plan_id() {
        let mut registry = PlanRegistry::default();
        registry.add_robot("robot_a".to_string(), 0.5);
        registry.add_robot("robot_b".to_string(), 0.5);
        registry.add_robot("robot_c".to_string(), 0.5);

        let plan_a = make_plan(1, 1, &[[0.0, 0.0], [1.0, 0.0]]);
        let plan_a_id = plan_a.plan_id.clone();

        // robot_b waits at wp 0 for robot_a (not yet added), so wp 1 is unreachable.
        let mut plan_b = make_plan(2, 1, &[[2.0, 0.0], [3.0, 0.0]]);
        plan_b.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_a".to_string(),
            plan_id: plan_a_id.clone(),
            required_progress: 1.0,
        }];
        let plan_b_id = plan_b.plan_id.clone();

        // robot_c waits at wp 0 for robot_b's unreachable wp 1 -> transitively held!
        let mut plan_c = make_plan(3, 1, &[[4.0, 0.0], [5.0, 0.0]]);
        plan_c.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_b".to_string(),
            plan_id: plan_b_id,
            required_progress: 1.0,
        }];

        registry.add_robot_plan("robot_b".to_string(), plan_b);
        registry.add_robot_plan("robot_c".to_string(), plan_c);

        let (transitive_snap, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(
            xy_coords(&transitive_snap.mapf_result.trajectories[0]),
            vec![[2.0, 0.0]]
        );
        assert_eq!(
            xy_coords(&transitive_snap.mapf_result.trajectories[1]),
            vec![[4.0, 0.0]]
        );

        // Default PlanId wildcard matches any active plan, and holds once retired.
        let mut wildcard_plan = make_plan(4, 1, &[[6.0, 0.0], [7.0, 0.0]]);
        wildcard_plan.waypoints[0].departure_blockers = vec![TrafficDependency {
            name: "robot_a".to_string(),
            plan_id: PlanId::default(),
            required_progress: 1.0,
        }];
        registry.add_robot_plan("robot_a".to_string(), plan_a);
        registry.add_robot_plan("robot_c".to_string(), wildcard_plan);

        let (wildcard_active, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(
            wildcard_active.get_global_waypoint_index("robot_c", 1),
            Some(2)
        );

        registry.update_progress("robot_a", 2, plan_a_id);
        let (wildcard_retired, _) = registry.build_semantic_snapshot(Vector2::zeros());
        assert_eq!(
            wildcard_retired.get_global_waypoint_index("robot_c", 1),
            None
        );
    }
}
