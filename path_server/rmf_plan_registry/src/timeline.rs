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

use crate::waypoint_index::required_waypoint_index;
use mapf_post::{
    na::{Isometry2, Vector2},
    shape::{Ball, Shape},
    MapfResult, Trajectory,
};
use ros_env::rmf_prototype_msgs::msg::Plan;
use std::{
    borrow::Borrow,
    collections::{BTreeMap, HashMap, HashSet},
    sync::Arc,
};

pub(crate) type WaypointTimes = HashMap<(String, usize), (usize, usize)>;

/// Reconstruct arrival and departure steps for all waypoints in the given plans.
///
/// Both owned plans and borrowed plans are supported so the planner can exclude
/// the cohort being replanned without cloning the retained plans.
pub(crate) fn reconstruct_waypoint_times<P: Borrow<Plan>>(
    plans: &BTreeMap<String, P>,
) -> WaypointTimes {
    let mut memo = WaypointTimes::new();

    for (robot, plan) in plans {
        let plan: &Plan = plan.borrow();
        for wp_idx in 0..plan.waypoints.len() {
            resolve_waypoint(plans, robot, wp_idx, &mut memo);
        }
    }

    memo
}

/// Resolves one waypoint and everything it depends on.
///
/// Uses an explicit stack because a dependency chain can span every waypoint of the fleet.
fn resolve_waypoint<P: Borrow<Plan>>(
    plans: &BTreeMap<String, P>,
    robot: &str,
    wp_idx: usize,
    memo: &mut WaypointTimes,
) {
    let key = (robot.to_string(), wp_idx);
    if memo.contains_key(&key) {
        return;
    }
    let mut visiting = HashSet::from([key.clone()]);
    let mut stack = vec![key];
    while let Some(key) = stack.last() {
        match waypoint_times(plans, key, memo, &visiting) {
            Ok(times) => {
                visiting.remove(key);
                memo.insert(key.clone(), times);
                stack.pop();
            }
            Err(dependency) => {
                visiting.insert(dependency.clone());
                stack.push(dependency);
            }
        }
    }
}

/// Returns `(arrival, departure)`, or `Err` with the first dependency to resolve before it.
fn waypoint_times<P: Borrow<Plan>>(
    plans: &BTreeMap<String, P>,
    (robot, wp_idx): &(String, usize),
    memo: &WaypointTimes,
    visiting: &HashSet<(String, usize)>,
) -> Result<(usize, usize), (String, usize)> {
    let lookup = |key| match memo.get(&key) {
        Some(&times) => Ok(times),
        // Cycle guard: break any malformed cyclic dependency gracefully.
        None if visiting.contains(&key) => Ok((0, 0)),
        None => Err(key),
    };

    let arrival = if *wp_idx == 0 {
        0
    } else {
        let (_prev_arr, prev_dep) = lookup((robot.clone(), wp_idx - 1))?;
        prev_dep + 1
    };

    let mut departure = arrival;
    if let Some(plan) = plans.get(robot) {
        let plan: &Plan = plan.borrow();
        if let Some(wp) = plan.waypoints.get(*wp_idx) {
            for blocker in &wp.departure_blockers {
                if let Some(blocker_plan) = plans.get(&blocker.name) {
                    let blocker_plan: &Plan = blocker_plan.borrow();
                    if blocker_plan.plan_id == blocker.plan_id && !blocker_plan.waypoints.is_empty()
                    {
                        let dep_wp_idx = required_waypoint_index(
                            &blocker_plan.waypoints,
                            blocker.required_progress,
                            |w| w.progress,
                        );
                        let (blocker_arrival, _blocker_departure) =
                            lookup((blocker.name.clone(), dep_wp_idx))?;
                        departure = departure.max(blocker_arrival);
                    }
                }
            }
        }
    }
    Ok((arrival, departure))
}

/// A trajectory and its waypoint mappings before or after stationary padding.
#[derive(Default)]
pub(crate) struct ReconstructedPlan {
    pub(crate) poses: Vec<Isometry2<f32>>,
    /// Global arrival step for each local waypoint.
    pub(crate) arrival_steps: Vec<usize>,
    /// Local waypoint occupied at each global trajectory step.
    pub(crate) step_to_local_wp: Vec<usize>,
    /// Last active step, excluding any end-of-plan padding.
    pub(crate) active_end_step: usize,
}

impl ReconstructedPlan {
    /// Create the newly planned trajectory, including its stationary prefix.
    pub(crate) fn from_trajectory(trajectory: &[Isometry2<f32>], offset: usize) -> Self {
        let mut poses = match trajectory.first() {
            Some(&start_pose) => vec![start_pose; offset],
            None => Vec::new(),
        };
        poses.extend_from_slice(trajectory);
        let mut step_to_local_wp = vec![0; offset];
        step_to_local_wp.extend(0..trajectory.len());
        Self {
            active_end_step: poses.len().saturating_sub(1),
            poses,
            arrival_steps: (offset..offset + trajectory.len()).collect(),
            step_to_local_wp,
        }
    }

    /// A robot without an active plan occupies its stationary pose.
    pub(crate) fn stationary(pose: Isometry2<f32>, len: usize) -> Self {
        Self {
            poses: vec![pose; len],
            ..Default::default()
        }
    }

    /// Extend the final pose and waypoint mapping without moving the active end.
    pub(crate) fn pad_to(&mut self, len: usize) {
        if let Some(&last_pose) = self.poses.last() {
            self.poses.resize(self.poses.len().max(len), last_pose);
        }
        if let Some(&last_wp) = self.step_to_local_wp.last() {
            self.step_to_local_wp
                .resize(self.step_to_local_wp.len().max(len), last_wp);
        }
    }
}

/// Expand each waypoint into its stationary hold steps and record both mappings.
fn reconstruct_plan(robot: &str, plan: &Plan, memo: &WaypointTimes) -> ReconstructedPlan {
    let mut reconstructed = ReconstructedPlan::default();
    for (wp_idx, wp) in plan.waypoints.iter().enumerate() {
        let (arr, dep) = memo
            .get(&(robot.to_string(), wp_idx))
            .copied()
            .unwrap_or((reconstructed.poses.len(), reconstructed.poses.len()));
        let hold_steps = dep.saturating_sub(arr) + 1;
        reconstructed.arrival_steps.push(arr);
        reconstructed
            .step_to_local_wp
            .extend(std::iter::repeat_n(wp_idx, hold_steps));
        let pose = Isometry2::new(Vector2::new(wp.position[0], wp.position[1]), 0.0);
        reconstructed
            .poses
            .extend(std::iter::repeat_n(pose, hold_steps));
    }
    reconstructed.active_end_step = reconstructed.poses.len().saturating_sub(1);
    reconstructed
}

/// Reconstruct all nonempty plans in deterministic robot order.
pub(crate) fn reconstruct_plans<P: Borrow<Plan>>(
    plans: &BTreeMap<String, P>,
) -> BTreeMap<String, ReconstructedPlan> {
    let memo = reconstruct_waypoint_times(plans);
    plans
        .iter()
        .filter_map(|(robot, plan)| {
            let plan: &Plan = plan.borrow();
            if plan.waypoints.is_empty() {
                None
            } else {
                Some((robot.clone(), reconstruct_plan(robot, plan, &memo)))
            }
        })
        .collect()
}

/// Pad all reconstructed plans to the longest trajectory (or the minimum length).
pub(crate) fn pad_to_longest(
    plans: &mut BTreeMap<String, ReconstructedPlan>,
    minimum_len: usize,
) -> usize {
    let len = plans
        .values()
        .map(|plan| plan.poses.len())
        .max()
        .unwrap_or(0)
        .max(minimum_len);
    for plan in plans.values_mut() {
        plan.pad_to(len);
    }
    len
}

// Preserve the execution registry's larger fallback when no footprint is known.
const DEFAULT_ROBOT_RADIUS: f32 = 0.5;

/// Pair ordered trajectories with their footprints, using one shared fallback.
pub(crate) fn build_mapf_result<R: AsRef<str>>(
    plans: impl IntoIterator<Item = (R, Vec<Isometry2<f32>>)>,
    timestep: f32,
    mut footprint: impl FnMut(&str) -> Option<Arc<dyn Shape>>,
) -> MapfResult {
    let (trajectories, footprints) = plans
        .into_iter()
        .map(|(robot, poses)| {
            let shape = footprint(robot.as_ref())
                .unwrap_or_else(|| Arc::new(Ball::new(DEFAULT_ROBOT_RADIUS)));
            (Trajectory { poses }, shape)
        })
        .unzip();
    MapfResult {
        trajectories,
        footprints,
        discretization_timestep: timestep,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_env::rmf_prototype_msgs::msg::{PlanId, TrafficDependency, Waypoint};

    fn plan(uuid_byte: u8, coords: &[[f32; 2]]) -> Plan {
        let mut plan_id = PlanId {
            plan_version: 1,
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

    #[test]
    fn owned_and_borrowed_plans_reconstruct_the_same_timeline() {
        let a = plan(1, &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
        let mut b = plan(2, &[[5.0, 0.0], [5.0, 1.0]]);
        b.waypoints[0].departure_blockers.push(TrafficDependency {
            name: "a".into(),
            plan_id: a.plan_id.clone(),
            required_progress: 2.0,
        });
        let owned = BTreeMap::from([("a".to_string(), a), ("b".to_string(), b)]);
        let borrowed: BTreeMap<_, _> = owned
            .iter()
            .map(|(robot, plan)| (robot.clone(), plan))
            .collect();

        let times = reconstruct_waypoint_times(&owned);
        assert_eq!(times, reconstruct_waypoint_times(&borrowed));
        assert_eq!(times.get(&("a".to_string(), 2)), Some(&(2, 2)));
        assert_eq!(times.get(&("b".to_string(), 0)), Some(&(0, 2)));
        assert_eq!(times.get(&("b".to_string(), 1)), Some(&(3, 3)));

        let reconstructed = reconstruct_plan("b", &owned["b"], &times);
        assert_eq!(reconstructed.arrival_steps, vec![0, 3]);
        assert_eq!(reconstructed.step_to_local_wp, vec![0, 0, 0, 1]);
        let coords: Vec<_> = reconstructed
            .poses
            .iter()
            .map(|p| [p.translation.x, p.translation.y])
            .collect();
        assert_eq!(coords, vec![[5.0, 0.0], [5.0, 0.0], [5.0, 0.0], [5.0, 1.0]]);
    }

    #[test]
    fn ignores_missing_stale_and_empty_blocker_plans() {
        let a = plan(1, &[[0.0, 0.0], [1.0, 0.0]]);
        let mut stale_id = a.plan_id.clone();
        stale_id.plan_version += 1;
        let empty = plan(3, &[]);
        let mut b = plan(2, &[[5.0, 0.0], [5.0, 1.0]]);
        b.waypoints[0].departure_blockers = vec![
            TrafficDependency {
                name: "a".into(),
                plan_id: stale_id,
                required_progress: 1.0,
            },
            TrafficDependency {
                name: "missing".into(),
                plan_id: a.plan_id.clone(),
                required_progress: 1.0,
            },
            TrafficDependency {
                name: "empty".into(),
                plan_id: empty.plan_id.clone(),
                required_progress: 1.0,
            },
        ];
        let plans = BTreeMap::from([
            ("a".to_string(), a),
            ("b".to_string(), b),
            ("empty".to_string(), empty),
        ]);

        let times = reconstruct_waypoint_times(&plans);
        assert_eq!(times.get(&("b".to_string(), 0)), Some(&(0, 0)));
        assert_eq!(times.get(&("b".to_string(), 1)), Some(&(1, 1)));
    }

    #[test]
    fn cyclic_dependencies_terminate() {
        let mut a = plan(1, &[[0.0, 0.0]]);
        let mut b = plan(2, &[[1.0, 0.0]]);
        a.waypoints[0].departure_blockers.push(TrafficDependency {
            name: "b".into(),
            plan_id: b.plan_id.clone(),
            required_progress: 0.0,
        });
        b.waypoints[0].departure_blockers.push(TrafficDependency {
            name: "a".into(),
            plan_id: a.plan_id.clone(),
            required_progress: 0.0,
        });

        let plans = BTreeMap::from([("a".to_string(), a), ("b".to_string(), b)]);
        let times = reconstruct_waypoint_times(&plans);
        assert_eq!(times.get(&("a".to_string(), 0)), Some(&(0, 0)));
        assert_eq!(times.get(&("b".to_string(), 0)), Some(&(0, 0)));
    }

    #[test]
    fn long_dependency_chain_does_not_overflow_the_stack() {
        const LEN: usize = 100_000;
        let blocker = plan(1, &vec![[0.0, 0.0]; LEN]);
        let mut waiting = plan(2, &[[1.0, 0.0]]);
        waiting.waypoints[0]
            .departure_blockers
            .push(TrafficDependency {
                name: "z".into(),
                plan_id: blocker.plan_id.clone(),
                required_progress: (LEN - 1) as f32,
            });

        // "a" is resolved first, which walks the whole plan of "z" in one chain.
        let plans = BTreeMap::from([("a".to_string(), waiting), ("z".to_string(), blocker)]);
        let times = reconstruct_waypoint_times(&plans);
        assert_eq!(times.get(&("a".to_string(), 0)), Some(&(0, LEN - 1)));
    }

    #[test]
    fn empty_plan_has_no_timeline_or_poses() {
        let plans = BTreeMap::from([("empty".to_string(), plan(1, &[]))]);
        let times = reconstruct_waypoint_times(&plans);
        assert!(times.is_empty());
        let reconstructed = reconstruct_plan("empty", &plans["empty"], &times);
        assert!(reconstructed.poses.is_empty());
        assert!(reconstructed.arrival_steps.is_empty());
        assert!(reconstructed.step_to_local_wp.is_empty());
        assert!(reconstruct_plans(&plans).is_empty());
    }

    #[test]
    fn padding_preserves_waypoint_arrivals_and_active_end() {
        let plans = BTreeMap::from([
            ("short".to_string(), plan(1, &[[0.0, 0.0], [1.0, 0.0]])),
            (
                "long".to_string(),
                plan(2, &[[2.0, 0.0], [3.0, 0.0], [4.0, 0.0]]),
            ),
            ("empty".to_string(), plan(3, &[])),
        ]);
        let mut reconstructed = reconstruct_plans(&plans);
        assert_eq!(reconstructed.len(), 2);
        assert_eq!(pad_to_longest(&mut reconstructed, 0), 3);
        let short = reconstructed.get_mut("short").unwrap();
        assert_eq!(short.poses.len(), 3);
        assert_eq!(short.poses[2], short.poses[1]);
        assert_eq!(short.step_to_local_wp, vec![0, 1, 1]);
        assert_eq!(short.arrival_steps, vec![0, 1]);
        assert_eq!(short.active_end_step, 1);

        short.pad_to(5);
        short.pad_to(2);
        assert_eq!(short.poses.len(), 5);
        assert_eq!(short.step_to_local_wp, vec![0, 1, 1, 1, 1]);
        assert_eq!(short.arrival_steps, vec![0, 1]);
        assert_eq!(short.active_end_step, 1);
    }

    #[test]
    fn empty_active_set_keeps_execution_minimum_length() {
        let mut plans = BTreeMap::new();
        assert_eq!(pad_to_longest(&mut plans, 0), 0);
        assert_eq!(pad_to_longest(&mut plans, 1), 1);
        let pos = Isometry2::new(Vector2::new(1.0, 0.0), 0.0);
        let stationary = ReconstructedPlan::stationary(pos, 1);
        assert_eq!(stationary.poses, vec![pos]);
        assert!(stationary.arrival_steps.is_empty());
        assert!(stationary.step_to_local_wp.is_empty());
    }

    #[test]
    fn newly_planned_trajectory_keeps_prefix_and_active_end() {
        let start = Isometry2::new(Vector2::new(2.0, 0.0), 0.0);
        let end = Isometry2::new(Vector2::new(3.0, 0.0), 0.0);
        let mut reconstructed = ReconstructedPlan::from_trajectory(&[start, end], 2);
        assert_eq!(reconstructed.poses, vec![start, start, start, end]);
        assert_eq!(reconstructed.arrival_steps, vec![2, 3]);
        assert_eq!(reconstructed.step_to_local_wp, vec![0, 0, 0, 1]);
        reconstructed.pad_to(6);
        assert_eq!(
            reconstructed.poses,
            vec![start, start, start, end, end, end]
        );
        assert_eq!(reconstructed.active_end_step, 3);
        assert_eq!(reconstructed.step_to_local_wp, vec![0, 0, 0, 1, 1, 1]);
    }

    #[test]
    fn result_builder_preserves_order_and_supplied_footprints() {
        let first = Isometry2::new(Vector2::new(1.0, 0.0), 0.0);
        let second = Isometry2::new(Vector2::new(2.0, 0.0), 0.0);
        let supplied: Arc<dyn Shape> = Arc::new(Ball::new(0.2));
        let result = build_mapf_result([("b", vec![first]), ("a", vec![second])], 0.25, |robot| {
            (robot == "a").then(|| supplied.clone())
        });

        assert_eq!(result.trajectories[0].poses, vec![first]);
        assert_eq!(result.trajectories[1].poses, vec![second]);
        assert_eq!(result.footprints.len(), 2);
        assert!(!Arc::ptr_eq(&result.footprints[0], &supplied));
        assert!(Arc::ptr_eq(&result.footprints[1], &supplied));
        assert_eq!(result.discretization_timestep, 0.25);
    }
}
