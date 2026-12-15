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

use rclrs::{Context, CreateBasicExecutor, IntoPrimitiveOptions, ParameterRange, SpinOptions};
use rmf_plan_executor::{PlanExecutorConfig, PlanExecutorRosNode};
use ros_env::geometry_msgs::msg::Pose;
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{
    ParticipantList, Plan, ProcessError, ProcessProgress, Progress, SessionRefresh,
};
use std::collections::HashMap;
use std::env;
use std::time::Duration;

struct RobotConnections {
    _progress_subscription: rclrs::WorkerSubscription<Progress, PlanExecutorRosNode>,
    _process_progress_subscription: rclrs::WorkerSubscription<ProcessProgress, PlanExecutorRosNode>,
    _process_error_subscription: rclrs::WorkerSubscription<ProcessError, PlanExecutorRosNode>,
    _process_session_refresh_subscription:
        rclrs::WorkerSubscription<SessionRefresh, PlanExecutorRosNode>,
    _plan_subscription: rclrs::WorkerSubscription<Plan, PlanExecutorRosNode>,
}

struct ExecutorDiscoveryServer {
    node: rclrs::Node,
    active_robots: HashMap<String, RobotConnections>,
    executor_worker: rclrs::Worker<PlanExecutorRosNode>,
}

impl ExecutorDiscoveryServer {
    fn new(node: rclrs::Node, executor_worker: rclrs::Worker<PlanExecutorRosNode>) -> Self {
        Self {
            node,
            active_robots: HashMap::new(),
            executor_worker,
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = Context::default_from_env().unwrap();
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("plan_executor")?;

    let param_grid_width = node
        .declare_parameter("grid_width")
        .default(20i64)
        .mandatory()
        .map(|p| u32::try_from(p.get()).expect("grid_width must be a non-negative u32"))
        .unwrap_or(20);

    let param_grid_height = node
        .declare_parameter("grid_height")
        .default(20i64)
        .mandatory()
        .map(|p| u32::try_from(p.get()).expect("grid_height must be a non-negative u32"))
        .unwrap_or(20);

    let param_grid_resolution = node
        .declare_parameter("grid_resolution")
        .default(1.0f64)
        .mandatory()
        .map(|p| p.get() as f32)
        .unwrap_or(1.0);

    let param_grid_size = node
        .declare_parameter("grid_size")
        .default(1.0f64)
        .mandatory()
        .map(|p| p.get() as f32)
        .unwrap_or(1.0);

    let param_grid_origin_x = node
        .declare_parameter("grid_origin_x")
        .default(0.0f64)
        .mandatory()
        .map(|p| p.get())
        .unwrap_or(0.0);

    let param_grid_origin_y = node
        .declare_parameter("grid_origin_y")
        .default(0.0f64)
        .mandatory()
        .map(|p| p.get())
        .unwrap_or(0.0);

    let param_grid_subdivision = node
        .declare_parameter("grid_subdivision")
        .default(1i64)
        .range(ParameterRange {
            lower: Some(1),
            upper: Some(64),
            step: None,
        })
        .description("Subdivision factor applied to /map cells for SafeZone Voronoi allocation")
        .read_only()?
        .get() as u32;

    let param_blur_radius = node
        .declare_parameter("blur_radius")
        .default(1.0f64)
        .range(ParameterRange {
            lower: Some(0.0),
            upper: Some(f32::MAX as f64),
            step: None,
        })
        .description(
            "Footprint dilation / blur radius in subdivided grid cells for SafeZone Voronoi allocation",
        )
        .read_only()?
        .get() as f32;

    let args: Vec<String> = env::args().collect();
    let get_cli_arg = |flag: &str| -> Option<String> {
        args.iter()
            .position(|arg| arg == flag)
            .and_then(|i| args.get(i + 1).cloned())
            .or_else(|| {
                let prefix = format!("{}=", flag);
                args.iter()
                    .find_map(|arg| arg.strip_prefix(&prefix).map(String::from))
            })
    };

    let grid_width = get_cli_arg("--grid-width")
        .and_then(|s| s.parse::<u32>().ok())
        .filter(|&v| v > 0)
        .unwrap_or(param_grid_width);

    let grid_height = get_cli_arg("--grid-height")
        .and_then(|s| s.parse::<u32>().ok())
        .filter(|&v| v > 0)
        .unwrap_or(param_grid_height);

    let grid_resolution = get_cli_arg("--grid-resolution")
        .or_else(|| get_cli_arg("--grid-size"))
        .and_then(|s| s.parse::<f32>().ok())
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or_else(|| {
            if param_grid_size != 1.0 && param_grid_resolution == 1.0 {
                param_grid_size
            } else {
                param_grid_resolution
            }
        });

    let grid_origin_x = get_cli_arg("--grid-origin-x")
        .and_then(|s| s.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(param_grid_origin_x);

    let grid_origin_y = get_cli_arg("--grid-origin-y")
        .and_then(|s| s.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(param_grid_origin_y);

    let grid_subdivision = get_cli_arg("--grid-subdivision")
        .and_then(|s| s.parse::<u32>().ok())
        .map(|v| v.clamp(1, 64))
        .unwrap_or(param_grid_subdivision);

    let blur_radius = get_cli_arg("--blur-radius")
        .and_then(|s| s.parse::<f32>().ok())
        .filter(|v| v.is_finite())
        .map(|v| v.max(0.0))
        .unwrap_or(param_blur_radius);

    let mut origin = Pose::default();
    origin.position.x = grid_origin_x;
    origin.position.y = grid_origin_y;
    origin.orientation.w = 1.0;

    let config = PlanExecutorConfig::new(grid_width, grid_height, grid_resolution, origin)
        .with_subdivision(grid_subdivision)
        .with_blur_radius(blur_radius);

    rclrs::log!(
        node.logger(),
        "PlanExecutor initialized with grid: width={}, height={}, resolution={}, origin=({}, {}), subdivision={}, blur_radius={}",
        config.grid_width,
        config.grid_height,
        config.grid_resolution,
        config.grid_origin.position.x,
        config.grid_origin.position.y,
        config.grid_subdivision,
        config.blur_radius
    );

    // Create the executor worker
    let executor_worker =
        node.create_worker(PlanExecutorRosNode::with_config(node.clone(), config));

    // Subscribe to map to auto-reconfigure grid size, resolution, and origin
    let _map_subscription = executor_worker.create_subscription::<OccupancyGrid, _>(
        "/map".transient_local().reliable(),
        move |executor: &mut PlanExecutorRosNode, msg: OccupancyGrid| {
            executor.handle_map(msg);
        },
    )?;

    // Create the discovery worker
    let discovery_worker = node.create_worker(ExecutorDiscoveryServer::new(
        node.clone(),
        executor_worker.clone(),
    ));

    // 1. Subscribe to discovery on the executor_worker manually to handle state and footprints
    let mut tracker = rmf_participant_discovery::ParticipantTracker::new();
    let _footprints_subscription = executor_worker.create_subscription::<ParticipantList, _>(
        "/destination/discovery"
            .transient_local()
            .reliable()
            .keep_last(10),
        move |executor: &mut PlanExecutorRosNode, msg: ParticipantList| {
            let (added, removed) = tracker.update(&msg);
            for robot_id in removed {
                executor.handle_robot_removed(&robot_id);
            }
            for p in msg.participants {
                if added.contains(&p.name) {
                    executor.handle_robot_added(&p.name, 0.49);
                }
            }
        },
    )?;

    // 2. Subscribe to discovery on the discovery worker to manage odom/plan subscriptions
    let _discovery_subscription = rmf_participant_discovery::create_discovery_subscription(
        &discovery_worker,
        "/destination/discovery",
        |server: &mut ExecutorDiscoveryServer, robot_id: &str| {
            if !server.active_robots.contains_key(robot_id) {
                rclrs::log!(
                    server.node.logger(),
                    "Discovered new participant for execution: {}",
                    robot_id
                );

                let register_id = robot_id.to_string();
                std::mem::drop(server.executor_worker.run(
                    move |executor: &mut PlanExecutorRosNode| {
                        executor.handle_robot_added(&register_id, 0.49);
                    },
                ));

                let robot_id_clone = robot_id.to_string();
                let robot_id_clone2 = robot_id.to_string();
                let robot_id_clone3 = robot_id.to_string();
                let robot_id_clone4 = robot_id.to_string();
                let robot_id_clone5 = robot_id.to_string();
                let progress_topic = robot_id.to_string() + "/plan/progress";
                let process_progress_topic = robot_id.to_string() + "/plan/process/progress";
                let process_error_topic = robot_id.to_string() + "/plan/process/error";
                let process_session_refresh_topic =
                    robot_id.to_string() + "/plan/process/session_refresh";
                let plan_topic = robot_id.to_string() + "/plan";

                let progress_sub = match server.executor_worker.create_subscription::<Progress, _>(
                    progress_topic.as_str().transient_local().reliable(),
                    move |executor: &mut PlanExecutorRosNode, msg: Progress| {
                        executor.handle_progress(&robot_id_clone, msg);
                    },
                ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create progress subscription on executor_worker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let process_progress_sub = match server
                    .executor_worker
                    .create_subscription::<ProcessProgress, _>(
                        process_progress_topic.as_str().transient_local().reliable(),
                        move |executor: &mut PlanExecutorRosNode, msg: ProcessProgress| {
                            executor.handle_process_progress(&robot_id_clone3, msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create process progress subscription on executor_worker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let process_error_sub = match server
                    .executor_worker
                    .create_subscription::<ProcessError, _>(
                        process_error_topic.as_str().transient_local().reliable(),
                        move |executor: &mut PlanExecutorRosNode, msg: ProcessError| {
                            executor.handle_process_error(&robot_id_clone4, msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create process error subscription on executor_worker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let process_session_refresh_sub = match server
                    .executor_worker
                    .create_subscription::<SessionRefresh, _>(
                        process_session_refresh_topic
                            .as_str()
                            .transient_local()
                            .reliable(),
                        move |executor: &mut PlanExecutorRosNode, msg: SessionRefresh| {
                            executor.handle_process_session_refresh(&robot_id_clone5, msg);
                        },
                    ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create process session_refresh subscription on executor_worker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                let plan_sub = match server.executor_worker.create_subscription::<Plan, _>(
                    plan_topic.as_str().transient_local().reliable(),
                    move |executor: &mut PlanExecutorRosNode, msg: Plan| {
                        executor.handle_plan(&robot_id_clone2, msg);
                    },
                ) {
                    Ok(sub) => sub,
                    Err(err) => {
                        rclrs::log_error!(
                            server.node.logger(),
                            "Failed to create plan subscription on executor_worker for {}: {:?}",
                            robot_id,
                            err
                        );
                        return;
                    }
                };

                server.active_robots.insert(
                    robot_id.to_string(),
                    RobotConnections {
                        _progress_subscription: progress_sub,
                        _process_progress_subscription: process_progress_sub,
                        _process_error_subscription: process_error_sub,
                        _process_session_refresh_subscription: process_session_refresh_sub,
                        _plan_subscription: plan_sub,
                    },
                );
            }
        },
        |server: &mut ExecutorDiscoveryServer, robot_id: &str| {
            if server.active_robots.remove(robot_id).is_some() {
                rclrs::log!(
                    server.node.logger(),
                    "Participant left execution tracking: {}",
                    robot_id
                );
            }
        },
    )?;

    let _process_timeout_timer = executor_worker.create_timer_repeating(
        Duration::from_millis(200),
        |executor: &mut PlanExecutorRosNode| {
            executor.check_process_timeouts();
        },
    )?;

    rclrs::log!(node.logger(), "Plan executor started. Spinning...");
    executor.spin(SpinOptions::default());
    Ok(())
}
