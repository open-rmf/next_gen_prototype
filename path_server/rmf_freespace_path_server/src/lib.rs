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
use rmf_site_nav_adapter::mapf::{
    motion::{se2::WaypointSE2, Motion, TimePoint, Trajectory},
    negotiation::{negotiate_with_options, Agent, NegotiationOptions, Scenario},
    planner::halt::Cancellation,
};
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// Configuration for the experimental free-space CCBS planner.
#[derive(Clone, Debug)]
pub struct FreeSpaceCcbsConfig {
    /// Minimum grid cell size (m) used by `mapf`'s `SparseGrid` / `AccessibilityGraph`.
    pub min_cell_size: f64,
    /// Default robot linear speed (m/s).
    pub default_speed: f64,
    /// Default robot angular speed (rad/s).
    pub default_spin: f64,
    /// Fallback robot circular footprint radius (m) when not present in `footprints`.
    pub default_radius: f64,
    /// Fixed timestep (s) used to resample continuous `Trajectory<WaypointSE2>` into discrete poses.
    pub resample_dt: f64,
    /// Optional low-level SIPP queue length limit.
    pub queue_length_limit: Option<usize>,
    /// Focal suboptimality weight for high-level CBS (`>= 1.0`).
    pub focal_weight: f64,
    /// Maximum number of high-level CBS iterations per negotiation group.
    pub max_iterations: usize,
}

impl Default for FreeSpaceCcbsConfig {
    fn default() -> Self {
        Self {
            min_cell_size: 1.0,
            default_speed: 1.0,
            default_spin: 1.0,
            default_radius: 0.45,
            resample_dt: 1.0,
            queue_length_limit: Some(20_000),
            focal_weight: 1.0,
            max_iterations: 1_000,
        }
    }
}

/// Experimental `MapfPlanner` implementation backed by `mapf::negotiation::negotiate_with_options`
/// over `/map` occupancy grids and `map.committed_paths`.
#[derive(Clone, Debug, Default)]
pub struct FreeSpaceCcbsPlanner {
    pub config: FreeSpaceCcbsConfig,
}

impl FreeSpaceCcbsPlanner {
    pub fn new(config: FreeSpaceCcbsConfig) -> Self {
        Self { config }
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

fn distance_to_cell_box(point: [f64; 2], min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> f64 {
    let dx = if point[0] < min_x {
        min_x - point[0]
    } else if point[0] > max_x {
        point[0] - max_x
    } else {
        0.0
    };
    let dy = if point[1] < min_y {
        min_y - point[1]
    } else if point[1] > max_y {
        point[1] - max_y
    } else {
        0.0
    };
    dx.hypot(dy)
}

fn mark_committed_point_cells(
    occupied: &mut HashSet<(i64, i64)>,
    local_point: [f64; 2],
    radius: f64,
    cell_size: f64,
) {
    if radius <= 0.0 {
        let cx = (local_point[0] / cell_size).floor() as i64;
        let cy = (local_point[1] / cell_size).floor() as i64;
        occupied.insert((cx, cy));
        return;
    }

    let min_cx = ((local_point[0] - radius) / cell_size).floor() as i64;
    let max_cx = ((local_point[0] + radius) / cell_size).floor() as i64;
    let min_cy = ((local_point[1] - radius) / cell_size).floor() as i64;
    let max_cy = ((local_point[1] + radius) / cell_size).floor() as i64;

    for cy in min_cy..=max_cy {
        let cmin_y = cy as f64 * cell_size;
        let cmax_y = cmin_y + cell_size;
        for cx in min_cx..=max_cx {
            let cmin_x = cx as f64 * cell_size;
            let cmax_x = cmin_x + cell_size;
            if distance_to_cell_box(local_point, cmin_x, cmin_y, cmax_x, cmax_y) <= radius {
                occupied.insert((cx, cy));
            }
        }
    }
}

fn mark_committed_path_cells(
    occupied: &mut HashSet<(i64, i64)>,
    path: &[[f32; 2]],
    origin: [f64; 2],
    radius: f64,
    cell_size: f64,
) {
    let Some(first) = path.first() else {
        return;
    };
    let radius = if radius.is_finite() {
        radius.max(0.0)
    } else {
        0.0
    };

    mark_committed_point_cells(
        occupied,
        [first[0] as f64 - origin[0], first[1] as f64 - origin[1]],
        radius,
        cell_size,
    );

    for pair in path.windows(2) {
        let a = [pair[0][0] as f64 - origin[0], pair[0][1] as f64 - origin[1]];
        let b = [pair[1][0] as f64 - origin[0], pair[1][1] as f64 - origin[1]];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let steps = ((dx.hypot(dy) / (cell_size * 0.25)).ceil() as usize).max(1);
        for step in 1..=steps {
            let t = step as f64 / steps as f64;
            mark_committed_point_cells(occupied, [a[0] + dx * t, a[1] + dy * t], radius, cell_size);
        }
    }
}

/// Resamples a continuous `Trajectory<WaypointSE2>` at fixed `dt_secs` intervals up to
/// `total_duration_secs`, adding `origin` back to convert from grid-local coordinates to world coordinates.
pub fn resample_trajectory(
    trajectory: &Trajectory<WaypointSE2>,
    dt_secs: f64,
    total_duration_secs: f64,
    origin: [f64; 2],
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
            Vector2::new(
                (pos.translation.x + origin[0]) as f32,
                (pos.translation.y + origin[1]) as f32,
            ),
            pos.rotation.angle() as f32,
        ));
    }
    Ok(poses)
}

impl MapfPlanner for FreeSpaceCcbsPlanner {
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
            return Err("free-space CCBS planning cancelled".into());
        }

        let (origin, cell_size) = if map.is_usable() {
            (
                [
                    map.grid.info.origin.position.x,
                    map.grid.info.origin.position.y,
                ],
                (map.grid.info.resolution as f64).max(self.config.min_cell_size),
            )
        } else {
            ([0.0, 0.0], self.config.min_cell_size.max(1e-3))
        };

        let mut agents = BTreeMap::new();
        let mut start_world_poses = Vec::with_capacity(robot_ids.len());
        let mut clamp_targets = Vec::with_capacity(robot_ids.len());
        let mut protected_cells: HashSet<(i64, i64)> = HashSet::new();

        for id in robot_ids {
            let status = starts
                .get(id)
                .ok_or_else(|| format!("Missing start status for agent {id}"))?;
            let dest = goals
                .get(id)
                .ok_or_else(|| format!("Missing goal destination for agent {id}"))?;

            let sx = ((status.pose.pose.position.x - origin[0]) / cell_size).floor() as i64;
            let sy = ((status.pose.pose.position.y - origin[1]) / cell_size).floor() as i64;
            protected_cells.insert((sx, sy));

            let region = dest
                .constraints
                .regions
                .first()
                .ok_or_else(|| format!("Destination for agent {id} has no target regions"))?;
            let (gx_f, gy_f) = if region.region.hint == Region::HINT_AXIS_ALIGNED_RECTANGLE
                && region.region.points.len() == 4
            {
                (
                    0.5 * (region.region.points[0] + region.region.points[2]),
                    0.5 * (region.region.points[1] + region.region.points[3]),
                )
            } else if region.region.points.len() >= 2 {
                (region.region.points[0], region.region.points[1])
            } else {
                return Err(format!("Destination for agent {id} has invalid region points").into());
            };
            let gx = ((gx_f as f64 - origin[0]) / cell_size).floor() as i64;
            let gy = ((gy_f as f64 - origin[1]) / cell_size).floor() as i64;

            let clamp =
                if region.region.hint == Region::HINT_POINT && region.region.points.len() == 2 {
                    Some([gx_f, gy_f])
                } else {
                    None
                };
            clamp_targets.push(clamp);

            let q = &status.pose.pose.orientation;
            let yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w);
            start_world_poses.push(Isometry2::new(
                Vector2::new(
                    status.pose.pose.position.x as f32,
                    status.pose.pose.position.y as f32,
                ),
                yaw as f32,
            ));
            let radius = footprints
                .get(id)
                .map(|s| footprint_radius(s.as_ref()))
                .unwrap_or(self.config.default_radius)
                .max(1e-3);

            agents.insert(
                id.clone(),
                Agent {
                    start: [sx, sy],
                    yaw,
                    goal: [gx, gy],
                    radius,
                    speed: self.config.default_speed,
                    spin: self.config.default_spin,
                },
            );
        }

        let mut occupied_cells: HashSet<(i64, i64)> = HashSet::new();
        if map.is_usable() {
            let src_w = map.grid.info.width as usize;
            let src_h = map.grid.info.height as usize;
            let src_res = map.grid.info.resolution as f64;
            for src_y in 0..src_h {
                for src_x in 0..src_w {
                    let val = map
                        .grid
                        .data
                        .get(src_y * src_w + src_x)
                        .copied()
                        .unwrap_or(-1);
                    if val > 50 {
                        let cx = ((src_x as f64 + 0.5) * src_res / cell_size).floor() as i64;
                        let cy = ((src_y as f64 + 0.5) * src_res / cell_size).floor() as i64;
                        occupied_cells.insert((cx, cy));
                    }
                }
            }
        }

        for (committed_id, path) in &map.committed_paths {
            let radius = footprints
                .get(committed_id)
                .map(|s| footprint_radius(s.as_ref()))
                .unwrap_or(self.config.default_radius);
            mark_committed_path_cells(&mut occupied_cells, path, origin, radius, cell_size);
        }

        for cell in &protected_cells {
            occupied_cells.remove(cell);
        }

        let mut occupancy: HashMap<i64, Vec<i64>> = HashMap::new();
        for (cx, cy) in occupied_cells {
            occupancy.entry(cy).or_default().push(cx);
        }
        for row in occupancy.values_mut() {
            row.sort_unstable();
        }

        let scenario = Scenario {
            agents,
            obstacles: Vec::new(),
            occupancy,
            cell_size,
            camera_bounds: None,
        };

        let options = NegotiationOptions::default()
            .with_queue_length_limit(self.config.queue_length_limit)
            .with_focal_weight(self.config.focal_weight)
            .with_max_iterations(self.config.max_iterations)
            .with_cancellation(Cancellation(cancellation));

        let (sol_node, _arena, name_map) = negotiate_with_options(&scenario, &options)
            .map_err(|err| format!("free-space CCBS negotiation failed: {err}"))?;

        let name_to_idx: HashMap<&str, usize> = name_map
            .iter()
            .map(|(&idx, name)| (name.as_str(), idx))
            .collect();

        let makespan_s = sol_node
            .proposals
            .values()
            .map(|p| p.meta.trajectory.finish_motion_time().as_secs_f64())
            .fold(0.0_f64, f64::max);

        let mut trajectories = Vec::with_capacity(robot_ids.len());
        for (i, id) in robot_ids.iter().enumerate() {
            let &agent_idx = name_to_idx
                .get(id.as_str())
                .ok_or_else(|| format!("Missing agent index for {id} in CCBS name_map"))?;
            let proposal = sol_node
                .proposals
                .get(&agent_idx)
                .ok_or_else(|| format!("Missing CCBS proposal for agent {id}"))?;
            let mut poses = resample_trajectory(
                &proposal.meta.trajectory,
                self.config.resample_dt,
                makespan_s,
                origin,
            )?;
            let is_stationary = poses.first().is_some_and(|first| {
                poses.iter().all(|p| {
                    (p.translation.x - first.translation.x)
                        .hypot(p.translation.y - first.translation.y)
                        < 1e-3
                })
            });
            if is_stationary {
                // Keep resting robots at their exact current pose (or exact clamped goal)
                // instead of hopping to the coarse grid cell center and back.
                let mut rest_pose = start_world_poses[i];
                if let Some([gx, gy]) = clamp_targets[i] {
                    if (rest_pose.translation.x - gx).hypot(rest_pose.translation.y - gy) <= 0.1 {
                        rest_pose.translation.vector[0] = gx;
                        rest_pose.translation.vector[1] = gy;
                    }
                }
                for pose in &mut poses {
                    *pose = rest_pose;
                }
            } else if let Some([gx, gy]) = clamp_targets[i] {
                if let Some(last_pose) = poses.last_mut() {
                    last_pose.translation.vector[0] = gx;
                    last_pose.translation.vector[1] = gy;
                }
            }
            trajectories.push(poses);
        }

        Ok(trajectories)
    }
}
