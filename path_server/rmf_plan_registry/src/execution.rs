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

use crate::plan_store::PlanStore;
use crate::timeline::{build_mapf_result, pad_to_longest, reconstruct_plans, ReconstructedPlan};
use mapf_post::{
    na::{Isometry2, Vector2},
    shape::{Ball, Shape},
    MapfResult,
};
use ros_env::rmf_prototype_msgs::msg::{Plan, PlanId};
use std::{
    collections::{BTreeMap, HashMap},
    sync::Arc,
};

pub struct ExecutionSnapshot {
    pub mapf_result: MapfResult,
    /// Ordered list of robot IDs corresponding to `mapf_result.trajectories`.
    pub included_robots: Vec<String>,
    /// Maps `(robot_id, local_waypoint_index)` to the global trajectory index
    /// in `mapf_result` reconstructed by DFS over `departure_blockers`.
    waypoint_arrival_times: HashMap<(String, usize), usize>,
}

impl ExecutionSnapshot {
    pub fn get_global_waypoint_index(
        &self,
        robot: &str,
        local_waypoint_index: usize,
    ) -> Option<usize> {
        self.waypoint_arrival_times
            .get(&(robot.to_string(), local_waypoint_index))
            .copied()
    }

    pub fn get_agent_index(&self, robot: &str) -> Option<usize> {
        self.included_robots.iter().position(|r| r == robot)
    }
}

/// Tracks active robot plans and reconstructs a unified [`ExecutionSnapshot`]
/// across plans by performing a depth-first search (DFS) over the
/// [`TrafficDependency`](ros_env::rmf_prototype_msgs::msg::TrafficDependency) edges stored in each [`Plan`]'s `departure_blockers`.
#[derive(Default, Clone)]
pub struct PlanRegistry {
    /// Active plans keyed by robot ID (`BTreeMap` ensures deterministic agent ordering).
    active_plans: PlanStore,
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
    pub fn revision(&self) -> u64 {
        self.revision
    }

    pub fn add_robot(&mut self, robot: String, radius: f32) {
        let prev_radius = self.robot_radii.insert(robot.clone(), radius);
        let mut changed = prev_radius != Some(radius);
        if self.get_plan(&robot).is_none() {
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

    pub fn remove_robot(&mut self, robot: &str) {
        let removed = self.active_plans.remove(robot).is_some()
            | self.inactive_robots.remove(robot).is_some()
            | self.robot_radii.remove(robot).is_some();
        self.latest_positions.remove(robot);
        if removed {
            self.revision += 1;
        }
    }

    pub fn update_stationary_position(&mut self, robot: &str, position: Isometry2<f32>) {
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

    pub fn add_robot_plan(&mut self, robot: String, plan: Plan) {
        self.inactive_robots.remove(&robot);
        self.active_plans.insert(robot, plan);
        self.revision += 1;
    }

    /// Returns the currently active plan for a robot, if any.
    pub fn get_plan(&self, robot: &str) -> Option<&Plan> {
        self.active_plans.get(robot)
    }

    pub fn update_progress(&mut self, robot: &str, progress: usize, plan_id: PlanId) {
        let Some(plan) = self.get_plan(robot) else {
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
            self.inactive_robots.insert(robot.to_string(), last_pose);
            self.revision += 1;
        }
    }

    pub fn get_mapf_snapshot(&self) -> ExecutionSnapshot {
        let mut trajectories_by_robot = reconstruct_plans(self.active_plans.as_map());
        let total_len = pad_to_longest(&mut trajectories_by_robot, 1);
        let mut waypoint_arrival_times = HashMap::new();

        for (robot, plan) in &trajectories_by_robot {
            for (wp_idx, arr) in plan.arrival_steps.iter().copied().enumerate() {
                waypoint_arrival_times.insert((robot.clone(), wp_idx), arr);
            }
        }

        for (robot, maybe_pos) in &self.inactive_robots {
            if !trajectories_by_robot.contains_key(robot) {
                if let Some(pos) =
                    (*maybe_pos).or_else(|| self.latest_positions.get(robot).copied())
                {
                    trajectories_by_robot
                        .insert(robot.clone(), ReconstructedPlan::stationary(pos, total_len));
                }
            }
        }

        let included_robots = trajectories_by_robot.keys().cloned().collect();
        let mapf_result = build_mapf_result(
            trajectories_by_robot
                .into_iter()
                .map(|(robot, plan)| (robot, plan.poses)),
            1.0,
            |robot| {
                self.robot_radii
                    .get(robot)
                    .map(|&radius| Arc::new(Ball::new(radius)) as Arc<dyn Shape>)
            },
        );

        ExecutionSnapshot {
            mapf_result,
            included_robots,
            waypoint_arrival_times,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mapf_post::Trajectory;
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
    fn active_plan_lookup_tracks_replacement_and_completion() {
        let mut registry = PlanRegistry::default();
        assert!(registry.get_plan("robot").is_none());

        let first = make_plan(1, 1, &[[0.0, 0.0]]);
        let first_id = first.plan_id.clone();
        registry.add_robot_plan("robot".into(), first);
        let second = make_plan(1, 2, &[[1.0, 0.0]]);
        let second_id = second.plan_id.clone();
        registry.add_robot_plan("robot".into(), second);

        registry.update_progress("robot", 1, first_id);
        assert_eq!(registry.get_plan("robot").unwrap().plan_id, second_id);
        registry.update_progress("robot", 1, second_id);
        assert!(registry.get_plan("robot").is_none());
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
}
