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
use mapf_post::na::{Isometry2, Vector2};
use ros_env::rmf_prototype_msgs::msg::Plan;
use std::{
    borrow::Borrow,
    collections::{BTreeMap, HashMap, HashSet},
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
    let mut visiting = HashSet::new();

    for (robot, plan) in plans {
        let plan: &Plan = plan.borrow();
        for wp_idx in 0..plan.waypoints.len() {
            resolve_waypoint(plans, robot, wp_idx, &mut memo, &mut visiting);
        }
    }

    memo
}

fn resolve_waypoint<P: Borrow<Plan>>(
    plans: &BTreeMap<String, P>,
    robot: &str,
    wp_idx: usize,
    memo: &mut WaypointTimes,
    visiting: &mut HashSet<(String, usize)>,
) -> (usize, usize) {
    let key = (robot.to_string(), wp_idx);
    if let Some(&times) = memo.get(&key) {
        return times;
    }
    if !visiting.insert(key.clone()) {
        // Cycle guard: break any malformed cyclic dependency gracefully.
        return (0, 0);
    }

    let arrival = if wp_idx == 0 {
        0
    } else {
        let (_prev_arr, prev_dep) = resolve_waypoint(plans, robot, wp_idx - 1, memo, visiting);
        prev_dep + 1
    };

    let mut departure = arrival;
    if let Some(plan) = plans.get(robot) {
        let plan: &Plan = plan.borrow();
        if let Some(wp) = plan.waypoints.get(wp_idx) {
            for blocker in &wp.departure_blockers {
                if let Some(blocker_plan) = plans.get(&blocker.name) {
                    let blocker_plan: &Plan = blocker_plan.borrow();
                    if blocker_plan.plan_id == blocker.plan_id
                        && !blocker_plan.waypoints.is_empty()
                    {
                        let dep_wp_idx = required_waypoint_index(
                            &blocker_plan.waypoints,
                            blocker.required_progress,
                            |w| w.progress,
                        );
                        let (blocker_arrival, _blocker_departure) =
                            resolve_waypoint(plans, &blocker.name, dep_wp_idx, memo, visiting);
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

/// Expand each waypoint into its stationary hold steps. The caller receives the
/// local waypoint index, arrival step and hold length to build its own mapping.
pub(crate) fn reconstruct_poses(
    robot: &str,
    plan: &Plan,
    memo: &WaypointTimes,
    mut on_waypoint: impl FnMut(usize, usize, usize),
) -> Vec<Isometry2<f32>> {
    let mut poses = Vec::new();
    for (wp_idx, wp) in plan.waypoints.iter().enumerate() {
        let (arr, dep) = memo
            .get(&(robot.to_string(), wp_idx))
            .copied()
            .unwrap_or((poses.len(), poses.len()));
        let hold_steps = dep.saturating_sub(arr) + 1;
        on_waypoint(wp_idx, arr, hold_steps);
        let pose = Isometry2::new(Vector2::new(wp.position[0], wp.position[1]), 0.0);
        poses.extend(std::iter::repeat_n(pose, hold_steps));
    }
    poses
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

        let mut holds = Vec::new();
        let poses = reconstruct_poses("b", &owned["b"], &times, |wp, arr, hold| {
            holds.push((wp, arr, hold));
        });
        assert_eq!(holds, vec![(0, 0, 3), (1, 3, 1)]);
        let coords: Vec<_> = poses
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
    fn empty_plan_has_no_timeline_or_poses() {
        let plans = BTreeMap::from([("empty".to_string(), plan(1, &[]))]);
        let times = reconstruct_waypoint_times(&plans);
        assert!(times.is_empty());
        let poses = reconstruct_poses("empty", &plans["empty"], &times, |_, _, _| {
            panic!("an empty plan has no waypoints");
        });
        assert!(poses.is_empty());
    }
}
