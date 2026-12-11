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

use mapf_post::na::Isometry2;
use rmf_path_server::{Map, MapfPlanner};
use rmf_site_nav_adapter::{
    extract_polygon_nav,
    hetpibt::{DistanceMetric, LaCAMOverNavGraph, NavGraph},
    load_site, CommittedPath, ExtractedPolygonNav, OccupancyGridView, PolygonNavFilter,
};
use ros_env::rmf_prototype_msgs::msg::{Destination, Progress, Region};
use std::collections::HashMap;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

#[derive(Clone, Debug)]
pub struct NavMeshLacamConfig {
    pub max_iterations: usize,
    pub anytime_budget: Option<Duration>,
    pub metric: DistanceMetric,
    pub bitmap_resolution: f32,
    pub snap_distance: f32,
    pub seed: u64,
}

impl Default for NavMeshLacamConfig {
    fn default() -> Self {
        Self {
            max_iterations: 200_000,
            anytime_budget: None,
            metric: DistanceMetric::Euclidean,
            bitmap_resolution: 0.5,
            snap_distance: 0.5,
            seed: 42,
        }
    }
}

/// `MapfPlanner` implementation backed by `hetpibt::LaCAMOverNavGraph` over a polygon nav-mesh
/// loaded from an `rmf_site_format` `.site.json` file.
pub struct NavMeshLacamPlanner {
    extracted: ExtractedPolygonNav,
    solver: Mutex<LaCAMOverNavGraph>,
    config: NavMeshLacamConfig,
}

impl NavMeshLacamPlanner {
    pub fn from_site_file(
        path: impl AsRef<Path>,
        filter: &PolygonNavFilter,
        config: NavMeshLacamConfig,
    ) -> Result<Self, Box<dyn std::error::Error>> {
        let site = load_site(path)?;
        let extracted = extract_polygon_nav(&site, filter)?;
        if extracted.nav_graph.polygons.is_empty() {
            return Err("site file contains no polygon navigation cells matching filter".into());
        }
        Ok(Self::from_extracted(extracted, config))
    }

    pub fn from_extracted(extracted: ExtractedPolygonNav, config: NavMeshLacamConfig) -> Self {
        let mut solver = LaCAMOverNavGraph::init_with_bitmap_resolution(
            extracted.nav_graph.clone(),
            config.metric,
            config.bitmap_resolution,
        );
        solver.set_snap_distance(config.snap_distance);
        solver.set_seed(config.seed);
        Self {
            extracted,
            solver: Mutex::new(solver),
            config,
        }
    }

    pub fn from_nav_graph(nav_graph: NavGraph, config: NavMeshLacamConfig) -> Self {
        let cell_indices = (0..nav_graph.polygons.len()).collect();
        Self::from_extracted(
            ExtractedPolygonNav {
                nav_graph,
                cell_indices,
            },
            config,
        )
    }

    pub fn polygon_count(&self) -> usize {
        self.extracted.nav_graph.polygons.len()
    }
}

fn footprint_radius(shape: &dyn mapf_post::shape::Shape) -> f32 {
    if let Some(ball) = shape.as_ball() {
        ball.radius.max(0.0)
    } else {
        shape.compute_local_bounding_sphere().radius.max(0.0)
    }
}

impl MapfPlanner for NavMeshLacamPlanner {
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
            return Err("nav-mesh LaCAM planning cancelled".into());
        }

        let mut start_points = Vec::with_capacity(robot_ids.len());
        let mut goal_points = Vec::with_capacity(robot_ids.len());
        let mut clamp_targets: Vec<Option<[f32; 2]>> = Vec::with_capacity(robot_ids.len());

        for id in robot_ids {
            let status = starts
                .get(id)
                .ok_or_else(|| format!("Missing start status for agent {id}"))?;
            let dest = goals
                .get(id)
                .ok_or_else(|| format!("Missing goal destination for agent {id}"))?;

            start_points.push((
                status.pose.pose.position.x as f32,
                status.pose.pose.position.y as f32,
            ));

            let region = dest
                .constraints
                .regions
                .first()
                .ok_or_else(|| format!("Destination for agent {id} has no target regions"))?;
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
                return Err(format!("Destination for agent {id} has invalid region points").into());
            };
            goal_points.push((gx, gy));

            if region.region.hint == Region::HINT_POINT && region.region.points.len() == 2 {
                clamp_targets.push(Some([gx, gy]));
            } else {
                clamp_targets.push(None);
            }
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

        let committed: Vec<CommittedPath<'_>> = map
            .committed_paths
            .iter()
            .map(|(committed_id, points)| CommittedPath {
                points,
                radius: footprints
                    .get(committed_id)
                    .map(|shape| footprint_radius(shape.as_ref()))
                    .unwrap_or(0.0),
            })
            .collect();

        let blocked =
            self.extracted
                .compute_blocked_mask(grid_view.as_ref(), &committed, &start_points);

        let mut solver = self
            .solver
            .lock()
            .map_err(|_| "nav-mesh LaCAM solver mutex poisoned")?;

        let solution = solver
            .solve_with_options(
                &start_points,
                &goal_points,
                self.config.max_iterations,
                self.config.anytime_budget,
                Some(&blocked),
                Some(cancellation.as_ref()),
            )
            .map_err(|err| format!("nav-mesh point-to-polygon lookup failed: {err}"))?
            .ok_or_else(|| {
                if cancellation.load(Ordering::Relaxed) {
                    "nav-mesh LaCAM planning cancelled".to_string()
                } else {
                    "nav-mesh LaCAM failed to find a solution".to_string()
                }
            })?;

        let mut trajectories =
            vec![Vec::with_capacity(solution.trajectories.len()); robot_ids.len()];
        for tick in &solution.trajectories {
            for (agent_idx, &(x, y)) in tick.iter().enumerate() {
                trajectories[agent_idx].push(Isometry2::translation(x, y));
            }
        }

        for (agent_idx, clamp_target) in clamp_targets.into_iter().enumerate() {
            if let Some([gx, gy]) = clamp_target {
                if let Some(last_pose) = trajectories[agent_idx].last_mut() {
                    last_pose.translation.vector[0] = gx;
                    last_pose.translation.vector[1] = gy;
                }
            }
        }

        Ok(trajectories)
    }
}
