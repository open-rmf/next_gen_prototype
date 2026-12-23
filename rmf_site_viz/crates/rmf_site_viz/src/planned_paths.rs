/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

use bevy::prelude::*;
use rmf_site_msgs::rmf_prototype_msgs::msg::Plan;
use roslibrust::rosbridge::ClientHandle;
use std::collections::{hash_map::Entry, HashMap};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use tokio::sync::mpsc::UnboundedSender;

use rmf_site_editor::interaction::CategoryVisibility;
use rmf_site_editor::layers::ZLayer;

use super::gizmos::{
    draw_crosshair_symbol, draw_dashed_line, draw_path_arrowhead, draw_path_start_point,
    draw_path_waiting_point,
};
use super::network_client::{
    run_subscription_loop, spawn_network_task, LiveStreamHandler, VisualizationStreamChannel,
};
use super::robot_state::{LiveEventProgress, LiveRobotsState, PlanIdKey};

const PLANNED_PATH_COLOR: Color = Color::srgb(0.0, 1.0, 0.0);

const DEPENDENCY_LINE_COLOR: Color = Color::srgb(1.0, 0.5, 0.0);
const DEPENDENCY_WAITING_POINT_COLOR: Color = Color::srgb(1.0, 0.85, 0.0);
const DEPENDENCY_DASH_LENGTH: f32 = 0.15;
const DEPENDENCY_GAP_LENGTH: f32 = 0.1;
const DEPENDENCY_LINE_SPEED: f32 = 0.5;
const DEPENDENCY_ARROW_SIZE: f32 = 0.1;

const PATH_POINT_OUTER_RADIUS: f32 = 0.05;
const PATH_POINT_INNER_RADIUS: f32 = 0.02;
const PATH_POINT_CROSS_RADIUS: f32 = 0.02;

#[derive(Component, Clone, Debug)]
pub struct PlannedPathMarker;

#[derive(Component, Clone, Debug)]
pub struct PathDependencyMarker;

#[derive(Debug, Clone, PartialEq)]
struct LiveBlocker {
    name: String,
    required_progress: f32,
}

#[derive(Debug, Clone, PartialEq)]
struct LiveWaypoint {
    position: Vec3,
    progress: f32,
    departure_blockers: Vec<LiveBlocker>,
}

#[derive(Debug, Clone)]
pub struct LiveEventPlan {
    name: String,
    plan_id: PlanIdKey,
    waypoints: Vec<LiveWaypoint>,
}

impl LiveStreamHandler for LiveEventPlan {
    fn spawn_stream(
        robot_name: String,
        client: ClientHandle,
        sender: UnboundedSender<Self>,
        connection_requested: Arc<AtomicBool>,
        connection_active: Arc<AtomicBool>,
    ) {
        let topic_name = format!("/{}/plan", robot_name);

        let task = async move {
            match client.subscribe_transient_local::<Plan>(&topic_name).await {
                Ok(plan_sub) => {
                    run_subscription_loop(
                        plan_sub,
                        sender,
                        connection_requested,
                        connection_active,
                        |plan_msg| {
                            let waypoints: Vec<LiveWaypoint> = plan_msg
                                .waypoints
                                .iter()
                                .map(|wp| {
                                    let blockers = wp
                                        .departure_blockers
                                        .iter()
                                        .map(|b| LiveBlocker {
                                            name: b.name.clone(),
                                            required_progress: b.required_progress,
                                        })
                                        .collect();

                                    LiveWaypoint {
                                        position: Vec3::new(
                                            wp.position[0],
                                            wp.position[1],
                                            ZLayer::PlannedPath.to_z(),
                                        ),
                                        progress: wp.progress,
                                        departure_blockers: blockers,
                                    }
                                })
                                .collect();

                            LiveEventPlan {
                                name: robot_name.clone(),
                                plan_id: PlanIdKey::from_msg(&plan_msg.plan_id),
                                waypoints,
                            }
                        },
                    )
                    .await;
                }
                Err(err) => {
                    warn!("Failed to subscribe to {}: {}", topic_name, err);
                }
            }
        };
        spawn_network_task(task);
    }

    fn cleanup(world: &mut World) {
        if world
            .get_resource::<LivePathsState>()
            .is_none_or(|s| s.0.is_empty())
        {
            return;
        }
        let _ = world.run_system_cached(|mut path_state: ResMut<LivePathsState>| {
            path_state.0.clear();
        });
    }
}

#[derive(Default, Resource)]
pub struct LivePathsState(pub HashMap<String, PlannedPathData>);

#[derive(Debug, Clone, Copy)]
struct ProgressSnapshot {
    plan_id: PlanIdKey,
    target_waypoint: usize,
    completed_waypoint: usize,
    progress: f32,
}

pub struct PlannedPathData {
    plan_id: Option<PlanIdKey>,
    latest_progress: Option<ProgressSnapshot>,
    waypoints: Vec<LiveWaypoint>,
}

impl PlannedPathData {
    pub fn clear_waypoints(&mut self) {
        self.plan_id = None;
        self.waypoints.clear();
    }

    /// Progress along the currently active plan. Per `Progress.msg`, if the
    /// latest progress belongs to a different `PlanId`, progress is `0.0`.
    pub fn effective_progress(&self) -> f32 {
        match (self.plan_id, self.latest_progress) {
            (Some(plan_id), Some(snap)) if plan_id == snap.plan_id => snap.progress,
            _ => 0.0,
        }
    }

    fn effective_completed_waypoint(&self) -> usize {
        match (self.plan_id, self.latest_progress) {
            (Some(plan_id), Some(snap)) if plan_id == snap.plan_id => snap.completed_waypoint,
            _ => 0,
        }
    }

    pub fn is_completed(&self) -> bool {
        self.waypoints.is_empty()
            || self
                .waypoints
                .last()
                .is_some_and(|last_wp| self.effective_progress() >= last_wp.progress)
    }

    pub fn final_waypoint(&self) -> Option<Vec2> {
        self.waypoints
            .last()
            .map(|wp| Vec2::new(wp.position.x, wp.position.y))
    }

    #[cfg(test)]
    pub(crate) fn for_status_test(completed: bool) -> Self {
        let plan_id = PlanIdKey {
            destination_session: [7u8; 16],
            plan_version: 1,
        };
        Self {
            plan_id: Some(plan_id),
            latest_progress: Some(ProgressSnapshot {
                plan_id,
                target_waypoint: 1,
                completed_waypoint: usize::from(completed),
                progress: if completed { 1.0 } else { 0.25 },
            }),
            waypoints: vec![
                LiveWaypoint {
                    position: Vec3::ZERO,
                    progress: 0.0,
                    departure_blockers: Vec::new(),
                },
                LiveWaypoint {
                    position: Vec3::new(1.0, 0.0, 0.0),
                    progress: 1.0,
                    departure_blockers: Vec::new(),
                },
            ],
        }
    }
}

impl LivePathsState {
    pub fn apply_progress(&mut self, event: &LiveEventProgress) {
        if event.plan_id.is_empty() {
            return;
        }

        let robot_path = if let Some(existing) = self.0.get_mut(&event.name) {
            existing
        } else {
            self.0.entry(event.name.clone()).or_insert(PlannedPathData {
                plan_id: None,
                latest_progress: None,
                waypoints: Vec::new(),
            })
        };

        let completed_waypoint = match robot_path.latest_progress {
            Some(prev) if prev.plan_id == event.plan_id => {
                if event.target_waypoint > prev.target_waypoint {
                    prev.target_waypoint.min(event.reached_waypoint)
                } else if event.target_waypoint < prev.target_waypoint {
                    0
                } else {
                    prev.completed_waypoint
                }
            }
            _ => 0,
        };

        robot_path.latest_progress = Some(ProgressSnapshot {
            plan_id: event.plan_id,
            target_waypoint: event.target_waypoint,
            completed_waypoint,
            progress: event.progress,
        });
    }

    fn apply_plan(&mut self, event: LiveEventPlan) {
        match self.0.entry(event.name) {
            Entry::Occupied(mut entry) => {
                let robot_path = entry.get_mut();
                if robot_path.plan_id != Some(event.plan_id)
                    || robot_path.waypoints != event.waypoints
                {
                    robot_path.waypoints = event.waypoints;
                    robot_path.plan_id = Some(event.plan_id);
                }
            }
            Entry::Vacant(entry) => {
                entry.insert(PlannedPathData {
                    plan_id: Some(event.plan_id),
                    latest_progress: None,
                    waypoints: event.waypoints,
                });
            }
        }
    }
}

pub fn update_live_paths(
    time: Res<Time>,
    mut plan_channel: ResMut<VisualizationStreamChannel<LiveEventPlan>>,
    mut path_state: ResMut<LivePathsState>,
    robot_map: Res<LiveRobotsState>,
    planned_path_vis: Res<CategoryVisibility<PlannedPathMarker>>,
    dependency_vis: Res<CategoryVisibility<PathDependencyMarker>>,
    mut gizmos: Gizmos,
) {
    while let Ok(event) = plan_channel.receiver.try_recv() {
        path_state.apply_plan(event);
    }

    for (name, path_data) in path_state.0.iter() {
        if path_data.is_completed() || !robot_map.contains(name) {
            continue;
        }

        if planned_path_vis.0 {
            draw_planned_path(path_data, &mut gizmos);
        }
        if dependency_vis.0 {
            draw_path_dependencies(path_data, &path_state, &time, &mut gizmos);
        }
    }
}

fn draw_planned_path(path_data: &PlannedPathData, gizmos: &mut Gizmos) {
    let start_idx = path_data
        .effective_completed_waypoint()
        .min(path_data.waypoints.len().saturating_sub(1));
    let remaining = &path_data.waypoints[start_idx..];
    if remaining.len() <= 1 {
        return;
    }

    gizmos.linestrip(remaining.iter().map(|wp| wp.position), PLANNED_PATH_COLOR);

    draw_path_start_point(
        gizmos,
        remaining[0]
            .position
            .with_z(ZLayer::PlannedPathPoint.to_z()),
        PATH_POINT_INNER_RADIUS,
        PATH_POINT_CROSS_RADIUS,
        PLANNED_PATH_COLOR,
    );

    if let Some(final_wp) = remaining.last() {
        draw_crosshair_symbol(
            gizmos,
            final_wp.position.with_z(ZLayer::PlannedPathPoint.to_z()),
            Quat::IDENTITY,
            PATH_POINT_OUTER_RADIUS,
            PATH_POINT_INNER_RADIUS,
            PATH_POINT_CROSS_RADIUS,
            PLANNED_PATH_COLOR,
        );
    }
}

fn find_clearance_position(
    blocking_path: &PlannedPathData,
    required_progress: f32,
) -> Option<Vec3> {
    let idx = blocking_path
        .waypoints
        .partition_point(|wp| wp.progress < required_progress);
    blocking_path.waypoints.get(idx).map(|wp| {
        Vec3::new(
            wp.position.x,
            wp.position.y,
            ZLayer::PlannedPathPoint.to_z(),
        )
    })
}

fn draw_path_dependencies(
    path_data: &PlannedPathData,
    path_state: &LivePathsState,
    time: &Time,
    gizmos: &mut Gizmos,
) {
    let current_progress = path_data.effective_progress();

    for (i, wp) in path_data.waypoints.iter().enumerate() {
        if current_progress >= wp.progress {
            continue;
        }

        let start_pos = Vec3::new(
            wp.position.x,
            wp.position.y,
            ZLayer::PlannedPathPoint.to_z(),
        );
        let wait_wp = if i > 0 {
            &path_data.waypoints[i - 1]
        } else {
            wp
        };
        let waiting_pos = Vec3::new(
            wait_wp.position.x,
            wait_wp.position.y,
            ZLayer::PlannedPathPoint.to_z(),
        );

        for blocker in &wp.departure_blockers {
            let Some(blocking_path) = path_state.0.get(&blocker.name) else {
                continue;
            };
            if blocking_path.effective_progress() >= blocker.required_progress {
                continue;
            }
            if let Some(end_pos) = find_clearance_position(blocking_path, blocker.required_progress)
            {
                draw_dependency_line(start_pos, end_pos, waiting_pos, time, gizmos);
            }
        }
    }
}

fn draw_dependency_line(
    start_pos: Vec3,
    end_pos: Vec3,
    waiting_pos: Vec3,
    time: &Time,
    gizmos: &mut Gizmos,
) {
    let delta = end_pos - start_pos;
    let distance = delta.length();

    if distance > 0.0 {
        draw_dashed_line(
            gizmos,
            start_pos,
            end_pos,
            DEPENDENCY_DASH_LENGTH,
            DEPENDENCY_GAP_LENGTH,
            time.elapsed_secs() * DEPENDENCY_LINE_SPEED,
            DEPENDENCY_LINE_COLOR,
        );
        draw_path_waiting_point(
            gizmos,
            waiting_pos,
            PATH_POINT_OUTER_RADIUS,
            PATH_POINT_INNER_RADIUS,
            DEPENDENCY_WAITING_POINT_COLOR,
        );
        draw_path_arrowhead(
            gizmos,
            end_pos,
            delta / distance,
            DEPENDENCY_ARROW_SIZE,
            DEPENDENCY_LINE_COLOR,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_plan_id(version: u64) -> PlanIdKey {
        PlanIdKey {
            destination_session: [1u8; 16],
            plan_version: version,
        }
    }

    fn sample_plan(name: &str, version: u64) -> LiveEventPlan {
        LiveEventPlan {
            name: name.to_string(),
            plan_id: sample_plan_id(version),
            waypoints: vec![
                LiveWaypoint {
                    position: Vec3::new(0.0, 0.0, 0.0),
                    progress: 0.0,
                    departure_blockers: Vec::new(),
                },
                LiveWaypoint {
                    position: Vec3::new(1.0, 0.0, 0.0),
                    progress: 1.0,
                    departure_blockers: Vec::new(),
                },
                LiveWaypoint {
                    position: Vec3::new(2.0, 0.0, 0.0),
                    progress: 2.0,
                    departure_blockers: Vec::new(),
                },
            ],
        }
    }

    fn sample_progress(
        name: &str,
        version: u64,
        reached_waypoint: usize,
        target_waypoint: usize,
        progress: f32,
    ) -> LiveEventProgress {
        LiveEventProgress {
            name: name.to_string(),
            pose: None,
            mode: 1,
            reached_waypoint,
            target_waypoint,
            progress,
            plan_id: sample_plan_id(version),
        }
    }

    #[test]
    fn ignores_stale_progress_from_previous_plan_version() {
        let mut state = LivePathsState::default();
        state.apply_plan(sample_plan("robot0", 2));
        state.apply_progress(&sample_progress("robot0", 1, 2, 2, 2.0));

        let path = state.0.get("robot0").unwrap();
        assert_eq!(path.effective_progress(), 0.0);
        assert!(!path.is_completed());
    }

    #[test]
    fn preserves_progress_when_progress_arrives_before_matching_plan() {
        let mut state = LivePathsState::default();
        state.apply_progress(&sample_progress("robot0", 3, 1, 2, 1.5));
        state.apply_plan(sample_plan("robot0", 3));

        let path = state.0.get("robot0").unwrap();
        assert_eq!(path.effective_progress(), 1.5);
        assert!(!path.is_completed());
    }

    #[test]
    fn retains_new_plan_progress_when_progress_v2_arrives_before_plan_v2() {
        let mut state = LivePathsState::default();
        state.apply_plan(sample_plan("robot0", 1));
        state.apply_progress(&sample_progress("robot0", 1, 1, 2, 1.0));

        // Progress for v2 arrives before Plan v2
        state.apply_progress(&sample_progress("robot0", 2, 1, 2, 1.5));
        assert_eq!(state.0.get("robot0").unwrap().effective_progress(), 0.0);

        state.apply_plan(sample_plan("robot0", 2));
        let path = state.0.get("robot0").unwrap();
        assert_eq!(path.effective_progress(), 1.5);
        assert!(!path.is_completed());
    }

    #[test]
    fn empty_plan_id_progress_is_noop() {
        let mut state = LivePathsState::default();
        state.apply_plan(sample_plan("robot0", 1));
        state.apply_progress(&sample_progress("robot0", 1, 1, 2, 1.0));
        state.apply_progress(&LiveEventProgress {
            name: "robot0".to_string(),
            pose: None,
            mode: 0,
            reached_waypoint: 0,
            target_waypoint: 0,
            progress: 0.0,
            plan_id: PlanIdKey {
                destination_session: [0u8; 16],
                plan_version: 0,
            },
        });
        assert_eq!(state.0.get("robot0").unwrap().effective_progress(), 1.0);
    }

    #[test]
    fn tracks_completed_waypoint_advancement_regression_and_completion() {
        let mut state = LivePathsState::default();
        state.apply_plan(sample_plan("robot0", 1));

        state.apply_progress(&sample_progress("robot0", 1, 0, 1, 0.5));
        assert_eq!(
            state
                .0
                .get("robot0")
                .unwrap()
                .effective_completed_waypoint(),
            0
        );

        state.apply_progress(&sample_progress("robot0", 1, 1, 2, 1.2));
        assert_eq!(
            state
                .0
                .get("robot0")
                .unwrap()
                .effective_completed_waypoint(),
            1
        );

        // Regression resets completed_waypoint to 0
        state.apply_progress(&sample_progress("robot0", 1, 0, 1, 0.5));
        assert_eq!(
            state
                .0
                .get("robot0")
                .unwrap()
                .effective_completed_waypoint(),
            0
        );

        // Reaching final progress marks plan completed
        state.apply_progress(&sample_progress("robot0", 1, 2, 2, 2.0));
        assert!(state.0.get("robot0").unwrap().is_completed());

        // Duplicate plan delivery preserves existing progress
        state.apply_plan(sample_plan("robot0", 1));
        assert!(state.0.get("robot0").unwrap().is_completed());
    }
}
