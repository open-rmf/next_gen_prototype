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
use rmf_navgraph_path_server::{NavGraphCcbsConfig, NavGraphCcbsPlanner};
use rmf_path_server::start_path_server_with_site_file;
use rmf_site_nav_adapter::GuidedGraphFilter;
use std::sync::Arc;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = Arc::new(executor.create_node("path_server")?);

    let site_file = node
        .declare_parameter::<Arc<str>>("site_file")
        .default(Arc::from(""))
        .description("Path to .site.json containing a guided nav-graph")
        .mandatory()?
        .get()
        .to_string();

    if site_file.trim().is_empty() {
        return Err("Parameter 'site_file' must be set to a valid .site.json path".into());
    }

    let level_name = node
        .declare_parameter::<Arc<str>>("level_name")
        .default(Arc::from(""))
        .description("Optional level name filter for guided nav-graph")
        .mandatory()?
        .get()
        .to_string();

    let graph_name = node
        .declare_parameter::<Arc<str>>("graph_name")
        .default(Arc::from(""))
        .description("Optional nav-graph name filter")
        .mandatory()?
        .get()
        .to_string();

    let default_speed = node
        .declare_parameter::<f64>("default_speed")
        .default(1.0)
        .description("Default robot linear speed (m/s)")
        .mandatory()?
        .get();

    let default_spin = node
        .declare_parameter::<f64>("default_spin")
        .default(1.0)
        .description("Default robot angular speed (rad/s)")
        .mandatory()?
        .get();

    let default_radius = node
        .declare_parameter::<f64>("default_radius")
        .default(0.49)
        .description("Default robot circular footprint radius (m)")
        .mandatory()?
        .get();

    let resample_dt = node
        .declare_parameter::<f64>("resample_dt")
        .default(1.0)
        .description("Fixed timestep (s) used to resample CCBS trajectories")
        .mandatory()?
        .get();

    let focal_weight = node
        .declare_parameter::<f64>("focal_weight")
        .default(1.0)
        .description("CBS focal suboptimality weight (>= 1.0)")
        .mandatory()?
        .get();

    let max_iterations = node
        .declare_parameter::<i64>("max_iterations")
        .default(1_000)
        .description("Maximum high-level CBS iterations")
        .mandatory()?
        .get()
        .max(1) as usize;

    let max_snap_distance = node
        .declare_parameter::<f64>("max_snap_distance")
        .default(1.0)
        .description("Max distance (m) from nearest vertex to clamp HINT_POINT goals")
        .mandatory()?
        .get();

    let filter = GuidedGraphFilter {
        level_name: (!level_name.trim().is_empty()).then_some(level_name),
        graph_id: None,
        graph_name: (!graph_name.trim().is_empty()).then_some(graph_name),
    };

    let config = NavGraphCcbsConfig {
        default_speed,
        default_spin,
        default_radius,
        resample_dt,
        focal_weight,
        max_iterations,
        max_snap_distance,
        ..Default::default()
    };

    let planner = NavGraphCcbsPlanner::from_site_file(site_file.trim(), &filter, config)?;
    let v_count = planner.vertex_count();
    let loc_count = planner.location_count();

    let _path_server_guard =
        start_path_server_with_site_file(Arc::clone(&node), planner, Some(site_file.clone()))?;

    rclrs::log!(
        node.logger(),
        "Nav-graph CCBS path server started with {} vertices and {} locations from '{}'. Spinning...",
        v_count,
        loc_count,
        site_file.trim()
    );
    executor.spin(SpinOptions::default());
    Ok(())
}
