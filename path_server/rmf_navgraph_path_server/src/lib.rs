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

use mapf_post::na::{Isometry2, Vector2};
use rmf_path_server::{Map, MapfPlanner};
use rmf_site_nav_adapter::{
    extract_guided_graph, load_site,
    mapf::{
        graph::SharedGraph,
        motion::{
            se2::{DifferentialDriveLineFollow, GoalSE2, Orientation, StartSE2, WaypointSE2},
            CircularProfile, Motion, TimePoint, Trajectory,
        },
        negotiation::{negotiate_graph, NegotiationAgent, NegotiationOptions},
        planner::halt::Cancellation,
    },
    masking::segment_to_polyline_distance_sq,
    CommittedPath, ExtractedGuidedGraph, GuidedGraphFilter, OccupancyGridView,
};
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region, TargetNode};
use std::collections::HashMap;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

#[derive(Clone, Debug)]
pub struct NavGraphCcbsConfig {
    /// Default robot linear speed (m/s).
    pub default_speed: f64,
    /// Default robot angular speed (rad/s).
    pub default_spin: f64,
    /// Fallback robot footprint radius (m) when not present in `footprints`.
    pub default_radius: f64,
    /// Fixed timestep (s) used to resample continuous `Trajectory<WaypointSE2>` into discrete poses.
    pub resample_dt: f64,
    /// Optional low-level SIPP queue length limit.
    pub queue_length_limit: Option<usize>,
    /// Focal suboptimality weight for high-level CBS (`>= 1.0`).
    pub focal_weight: f64,
    /// Maximum number of high-level CBS iterations per negotiation group.
    pub max_iterations: usize,
    /// Maximum distance (m) from the nearest nav-graph vertex within which a `HINT_POINT`
    /// goal is clamped to its exact `[x, y]` coordinates when the final segment is clear.
    /// TODO: allow per-robot snap distance overrides in a future PR.
    pub max_snap_distance: f64,
}

impl Default for NavGraphCcbsConfig {
    fn default() -> Self {
        Self {
            default_speed: 1.0,
            default_spin: 1.0,
            default_radius: 0.49,
            resample_dt: 1.0,
            queue_length_limit: Some(20_000),
            focal_weight: 1.0,
            max_iterations: 1_000,
            max_snap_distance: 1.0,
        }
    }
}

/// `MapfPlanner` implementation backed by `open-rmf/mapf` nav-graph CCBS (`negotiate_graph`)
/// over a guided nav-graph extracted from an `rmf_site_format` `.site.json` file.
pub struct NavGraphCcbsPlanner {
    extracted: ExtractedGuidedGraph,
    config: NavGraphCcbsConfig,
}

impl NavGraphCcbsPlanner {
    pub fn from_site_file(
        path: impl AsRef<Path>,
        filter: &GuidedGraphFilter,
        config: NavGraphCcbsConfig,
    ) -> Result<Self, Box<dyn std::error::Error>> {
        let site = load_site(path)?;
        let extracted = extract_guided_graph(&site, filter)?;
        if extracted.graph.vertices.is_empty() {
            return Err("site file contains no guided nav-graph vertices matching filter".into());
        }
        Ok(Self::from_extracted(extracted, config))
    }

    pub fn from_extracted(extracted: ExtractedGuidedGraph, config: NavGraphCcbsConfig) -> Self {
        Self { extracted, config }
    }

    pub fn vertex_count(&self) -> usize {
        self.extracted.graph.vertices.len()
    }

    pub fn location_count(&self) -> usize {
        self.extracted.locations.len()
    }

    fn resolve_target_node(&self, node: &TargetNode) -> Option<usize> {
        if let Some(name) = node.key.name.first() {
            let name_str = name.to_string();
            if let Some(loc) = self.extracted.find_location(&name_str) {
                return Some(loc.vertex_index);
            }
        }
        if let Some(&key_id) = node.key.key.first() {
            if let Ok(key_u32) = u32::try_from(key_id) {
                if let Some(loc) = self
                    .extracted
                    .locations
                    .iter()
                    .find(|l| l.location_id == key_u32 || l.anchor_id == key_u32)
                {
                    return Some(loc.vertex_index);
                }
                if let Some(&v_idx) = self.extracted.anchor_to_vertex.get(&key_u32) {
                    return Some(v_idx);
                }
            }
        }
        None
    }

    fn resolve_goal(
        &self,
        agent_id: &str,
        dest: &Destination,
    ) -> Result<(usize, Option<[f32; 2]>), Box<dyn std::error::Error>> {
        for node in &dest.constraints.nodes {
            if let Some(v_idx) = self.resolve_target_node(node) {
                return Ok((v_idx, None));
            }
        }

        if let Some(region) = dest.constraints.regions.first() {
            let (gx, gy) = if region.region.hint == Region::HINT_AXIS_ALIGNED_RECTANGLE
                && region.region.points.len() == 4
            {
                (
                    0.5 * (region.region.points[0] + region.region.points[2]),
                    0.5 * (region.region.points[1] + region.region.points[3]),
                )
            } else if region.region.points.len() >= 2 {
                (region.region.points[0], region.region.points[1])
            } else {
                return Err(
                    format!("Destination for agent {agent_id} has invalid region points").into(),
                );
            };
            let (v_idx, _) = self
                .extracted
                .nearest_vertex([gx as f64, gy as f64])
                .ok_or_else(|| format!("Nav-graph is empty when resolving goal for {agent_id}"))?;
            let clamp =
                if region.region.hint == Region::HINT_POINT && region.region.points.len() == 2 {
                    Some([gx, gy])
                } else {
                    None
                };
            return Ok((v_idx, clamp));
        }

        Err(format!(
            "Destination for agent {agent_id} has neither matching target nodes nor target regions"
        )
        .into())
    }
}

fn footprint_radius(shape: &dyn mapf_post::shape::Shape) -> f64 {
    if let Some(ball) = shape.as_ball() {
        (ball.radius as f64).max(0.0)
    } else {
        (shape.compute_local_bounding_sphere().radius as f64).max(0.0)
    }
}

fn yaw_from_quaternion(x: f64, y: f64, z: f64, w: f64) -> f64 {
    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    if siny_cosp.abs() < 1e-12 && cosy_cosp.abs() < 1e-12 {
        0.0
    } else {
        siny_cosp.atan2(cosy_cosp)
    }
}

fn clamp_goal_pose(
    poses: &mut Vec<Isometry2<f32>>,
    target: [f32; 2],
    max_snap_distance: f64,
    robot_radius: f32,
    grid_view: Option<&OccupancyGridView<'_>>,
    committed: &[CommittedPath<'_>],
) {
    let Some(last_pose) = poses.last().copied() else {
        return;
    };
    let from = [
        last_pose.translation.vector[0],
        last_pose.translation.vector[1],
    ];
    let dist = ((target[0] - from[0]) as f64).hypot((target[1] - from[1]) as f64);
    if !max_snap_distance.is_finite()
        || max_snap_distance < 0.0
        || !dist.is_finite()
        || dist > max_snap_distance
        || dist <= 1e-6
    {
        return;
    }

    let hit_grid =
        grid_view.is_some_and(|g| g.segment_hits_occupied_cell(from, target, robot_radius, &[]));
    if hit_grid {
        return;
    }

    let hit_committed = committed.iter().any(|c| {
        let committed_r = if c.radius.is_finite() {
            c.radius.max(0.0)
        } else {
            0.0
        };
        let combined_r = committed_r + robot_radius;
        segment_to_polyline_distance_sq(from, target, c.points) <= combined_r * combined_r
    });
    if hit_committed {
        return;
    }

    if dist <= 1e-3 {
        if let Some(last_mut) = poses.last_mut() {
            last_mut.translation.vector[0] = target[0];
            last_mut.translation.vector[1] = target[1];
        }
    } else {
        let yaw = (target[1] - from[1]).atan2(target[0] - from[0]);
        poses.push(Isometry2::new(Vector2::new(target[0], target[1]), yaw));
    }
}

/// Resamples a continuous `Trajectory<WaypointSE2>` at fixed `dt_secs` intervals up to
/// `total_duration_secs`, holding at the trajectory's finish pose once complete.
pub fn resample_trajectory(
    trajectory: &Trajectory<WaypointSE2>,
    dt_secs: f64,
    total_duration_secs: f64,
) -> Result<Vec<Isometry2<f32>>, Box<dyn std::error::Error>> {
    let dt = if dt_secs.is_finite() && dt_secs > 0.0 {
        dt_secs
    } else {
        1.0
    };
    let start_s = trajectory.initial_motion_time().as_secs_f64();
    let finish_s = trajectory.finish_motion_time().as_secs_f64();
    let horizon_s = total_duration_secs.max(finish_s).max(start_s);
    let num_steps = (((horizon_s - start_s) / dt).ceil().max(1.0)) as usize;

    let motion = trajectory.motion();
    let mut poses = Vec::with_capacity(num_steps + 1);
    for step in 0..=num_steps {
        let t_s = (start_s + step as f64 * dt).clamp(start_s, finish_s);
        let pos = motion
            .compute_position(&TimePoint::from_secs_f64(t_s))
            .map_err(|err| format!("failed to sample trajectory at t={t_s:.3}s: {err:?}"))?;
        poses.push(Isometry2::new(
            Vector2::new(pos.translation.x as f32, pos.translation.y as f32),
            pos.rotation.angle() as f32,
        ));
    }
    Ok(poses)
}

impl MapfPlanner for NavGraphCcbsPlanner {
    fn plan(
        &self,
        starts: &HashMap<String, Progress>,
        goals: &HashMap<String, Destination>,
        footprints: &HashMap<String, Arc<dyn mapf_post::shape::Shape>>,
        robot_ids: &[String],
        map: &Map,
        cancellation: Arc<AtomicBool>,
    ) -> Result<Vec<Vec<Isometry2<f32>>>, Box<dyn std::error::Error>> {
        if robot_ids.is_empty() {
            return Ok(Vec::new());
        }
        if cancellation.load(Ordering::Relaxed) {
            return Err("nav-graph CCBS planning cancelled".into());
        }

        let mut start_vertices = Vec::with_capacity(robot_ids.len());
        let mut start_yaws = Vec::with_capacity(robot_ids.len());
        let mut goal_vertices = Vec::with_capacity(robot_ids.len());
        let mut clamp_targets = Vec::with_capacity(robot_ids.len());
        let mut radii = Vec::with_capacity(robot_ids.len());

        for id in robot_ids {
            let status = starts
                .get(id)
                .ok_or_else(|| format!("Missing start status for agent {id}"))?;
            let dest = goals
                .get(id)
                .ok_or_else(|| format!("Missing goal destination for agent {id}"))?;

            let (start_v, _) = self
                .extracted
                .nearest_vertex([status.pose.pose.position.x, status.pose.pose.position.y])
                .ok_or_else(|| format!("Nav-graph is empty when resolving start for {id}"))?;
            let q = &status.pose.pose.orientation;
            let yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w);

            let (goal_v, clamp) = self.resolve_goal(id, dest)?;
            let radius = footprints
                .get(id)
                .map(|s| footprint_radius(s.as_ref()))
                .unwrap_or(self.config.default_radius)
                .max(1e-3);

            start_vertices.push(start_v);
            start_yaws.push(yaw);
            goal_vertices.push(goal_v);
            clamp_targets.push(clamp);
            radii.push(radius);
        }

        let grid_view = map.is_usable().then(|| OccupancyGridView {
            width: map.grid.info.width as usize,
            height: map.grid.info.height as usize,
            resolution: map.grid.info.resolution,
            origin: [
                map.grid.info.origin.position.x as f32,
                map.grid.info.origin.position.y as f32,
            ],
            data: &map.grid.data,
        });

        let fallback_radius = self.default_footprint_radius();
        let committed: Vec<CommittedPath<'_>> = map
            .committed_paths
            .iter()
            .map(|(committed_id, points)| CommittedPath {
                points,
                radius: footprints
                    .get(committed_id)
                    .map(|shape| footprint_radius(shape.as_ref()) as f32)
                    .unwrap_or(fallback_radius),
            })
            .collect();

        let max_robot_radius = radii.iter().copied().fold(0.0_f64, f64::max) as f32;

        let masked = self.extracted.masked_graph(
            grid_view.as_ref(),
            &committed,
            max_robot_radius,
            &start_vertices,
        );
        let shared_graph = SharedGraph::new(masked);

        let mut agents = Vec::with_capacity(robot_ids.len());
        for (idx, id) in robot_ids.iter().enumerate() {
            let profile = CircularProfile::new(radii[idx], 0.0, 0.0)
                .map_err(|err| format!("Invalid circular profile for {id}: {err:?}"))?;
            let extrapolator = DifferentialDriveLineFollow::new(
                self.config.default_speed,
                self.config.default_spin,
            )
            .map_err(|err| format!("Invalid kinematic extrapolator for {id}: {err:?}"))?;
            agents.push(NegotiationAgent::new(
                id.clone(),
                shared_graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: start_vertices[idx],
                    orientation: Orientation::from_angle(start_yaws[idx]),
                },
                GoalSE2::new(goal_vertices[idx]),
                profile,
                extrapolator,
            ));
        }

        let options = NegotiationOptions::default()
            .with_queue_length_limit(self.config.queue_length_limit)
            .with_focal_weight(self.config.focal_weight)
            .with_max_iterations(self.config.max_iterations)
            .with_cancellation(Cancellation(cancellation));

        let (sol_node, _arena, _name_map) = negotiate_graph(&agents, &options)
            .map_err(|err| format!("nav-graph CCBS negotiation failed: {err}"))?;

        let mut trajectories = Vec::with_capacity(robot_ids.len());
        for (idx, id) in robot_ids.iter().enumerate() {
            let proposal = sol_node
                .proposals
                .get(&idx)
                .ok_or_else(|| format!("Missing CCBS proposal for agent {id}"))?;
            let finish_s = proposal.meta.trajectory.finish_motion_time().as_secs_f64();
            let mut poses =
                resample_trajectory(&proposal.meta.trajectory, self.config.resample_dt, finish_s)?;
            if let Some(target) = clamp_targets[idx] {
                clamp_goal_pose(
                    &mut poses,
                    target,
                    self.config.max_snap_distance,
                    radii[idx] as f32,
                    grid_view.as_ref(),
                    &committed,
                );
            }
            trajectories.push(poses);
        }

        Ok(trajectories)
    }

    fn timestep(&self) -> f32 {
        if self.config.resample_dt.is_finite() && self.config.resample_dt > 0.0 {
            self.config.resample_dt as f32
        } else {
            1.0
        }
    }

    fn default_footprint_radius(&self) -> f32 {
        if self.config.default_radius.is_finite() {
            self.config.default_radius.max(1e-3) as f32
        } else {
            0.49
        }
    }
}
