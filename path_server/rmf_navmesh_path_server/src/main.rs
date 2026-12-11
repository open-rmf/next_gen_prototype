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

use rclrs::{Context, CreateBasicExecutor, SpinOptions};
use rmf_navmesh_path_server::{NavMeshLacamConfig, NavMeshLacamPlanner};
use rmf_path_server::start_path_server_with_site_file;
use rmf_site_nav_adapter::PolygonNavFilter;
use std::sync::Arc;
use std::time::Duration;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = Arc::new(executor.create_node("path_server")?);

    let site_file = node
        .declare_parameter::<Arc<str>>("site_file")
        .default(Arc::from(""))
        .description("Path to .site.json containing PolygonNav cells")
        .mandatory()?
        .get()
        .to_string();

    if site_file.trim().is_empty() {
        return Err("Parameter 'site_file' must be set to a valid .site.json path".into());
    }

    let level_name = node
        .declare_parameter::<Arc<str>>("level_name")
        .default(Arc::from(""))
        .description("Optional level name filter for polygon nav-mesh")
        .mandatory()?
        .get()
        .to_string();

    let graph_name = node
        .declare_parameter::<Arc<str>>("graph_name")
        .default(Arc::from(""))
        .description("Optional nav-graph name filter for polygon nav-mesh")
        .mandatory()?
        .get()
        .to_string();

    let max_iterations = node
        .declare_parameter::<i64>("max_iterations")
        .default(200_000)
        .description("Maximum LaCAM search iterations")
        .mandatory()?
        .get()
        .max(1) as usize;

    let anytime_budget_ms = node
        .declare_parameter::<i64>("anytime_budget_ms")
        .default(0)
        .description("Optional LaCAM* anytime refinement budget in ms (0 disables)")
        .mandatory()?
        .get();

    let bitmap_resolution = node
        .declare_parameter::<f64>("bitmap_resolution")
        .default(0.5)
        .description("Spatial lookup bitmap grid resolution in meters")
        .mandatory()?
        .get() as f32;

    let snap_distance = node
        .declare_parameter::<f64>("snap_distance")
        .default(0.5)
        .description("Maximum nearest-polygon snap distance in meters")
        .mandatory()?
        .get() as f32;

    let filter = PolygonNavFilter {
        level_name: (!level_name.trim().is_empty()).then_some(level_name),
        graph_id: None,
        graph_name: (!graph_name.trim().is_empty()).then_some(graph_name),
    };

    let config = NavMeshLacamConfig {
        max_iterations,
        anytime_budget: (anytime_budget_ms > 0)
            .then(|| Duration::from_millis(anytime_budget_ms as u64)),
        bitmap_resolution,
        snap_distance,
        ..Default::default()
    };

    let planner = NavMeshLacamPlanner::from_site_file(site_file.trim(), &filter, config)?;
    let poly_count = planner.polygon_count();

    let _path_server_guard =
        start_path_server_with_site_file(Arc::clone(&node), planner, Some(site_file.clone()))?;

    rclrs::log!(
        node.logger(),
        "Nav-mesh LaCAM path server started with {} polygons from '{}'. Spinning...",
        poly_count,
        site_file.trim()
    );
    executor.spin(SpinOptions::default());
    Ok(())
}
