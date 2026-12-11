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
use rmf_freespace_path_server::{FreeSpaceCcbsConfig, FreeSpaceCcbsPlanner};
use rmf_path_server::start_path_server;
use std::sync::Arc;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = Arc::new(executor.create_node("path_server")?);

    let min_cell_size = node
        .declare_parameter::<f64>("min_cell_size")
        .default(1.0)
        .description("Minimum occupancy cell size in meters for free-space CCBS")
        .mandatory()?
        .get();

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
        .default(0.45)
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

    let planner = FreeSpaceCcbsPlanner::new(FreeSpaceCcbsConfig {
        min_cell_size,
        default_speed,
        default_spin,
        default_radius,
        resample_dt,
        focal_weight,
        max_iterations,
        ..Default::default()
    });

    let _path_server_guard = start_path_server(Arc::clone(&node), planner)?;

    rclrs::log!(
        node.logger(),
        "Experimental free-space CCBS path server started (min_cell_size={}m). Spinning...",
        min_cell_size
    );
    executor.spin(SpinOptions::default());
    Ok(())
}
