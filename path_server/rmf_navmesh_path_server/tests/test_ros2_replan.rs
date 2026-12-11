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

use rclrs::{Context, CreateBasicExecutor, InitOptions, IntoPrimitiveOptions, SpinOptions};
use rmf_navmesh_path_server::{NavMeshLacamConfig, NavMeshLacamPlanner};
use rmf_path_server::start_path_server;
use rmf_site_nav_adapter::hetpibt::{GuidePreference, NavGraph};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{
    Destination, Participant, ParticipantList, Plan, Progress, Region, TargetRegion,
};
use std::net::TcpListener;
use std::ops::Deref;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

const DOMAIN_COORDINATOR_PORT_BASE: u16 = 32768;
static NEXT_OFFSET: AtomicUsize = AtomicUsize::new(0);

struct IsolatedContext {
    context: Context,
    _port_lock: TcpListener,
}

impl Deref for IsolatedContext {
    type Target = Context;
    fn deref(&self) -> &Self::Target {
        &self.context
    }
}

fn isolated_context() -> Result<IsolatedContext, Box<dyn std::error::Error>> {
    let pid_seed = std::process::id() as usize;
    let offset = NEXT_OFFSET.fetch_add(1, Ordering::Relaxed);
    for i in 0..100 {
        let domain_id = ((pid_seed + offset + i) % 100) + 1;
        let port = DOMAIN_COORDINATOR_PORT_BASE + domain_id as u16;
        if let Ok(listener) = TcpListener::bind(("0.0.0.0", port)) {
            let context = Context::from_env(InitOptions::new().with_domain_id(Some(domain_id)))?;
            return Ok(IsolatedContext {
                context,
                _port_lock: listener,
            });
        }
    }
    Err("Failed to reserve a unique ROS_DOMAIN_ID in 1..=100".into())
}

fn make_3x2_nav_graph() -> NavGraph {
    let mut g = NavGraph::default();
    let n0 = g.add_rectangle(0.0, 0.0, 2.0, 2.0);
    let n1 = g.add_rectangle(2.0, 0.0, 2.0, 2.0);
    let n2 = g.add_rectangle(4.0, 0.0, 2.0, 2.0);
    let n3 = g.add_rectangle(0.0, 2.0, 2.0, 2.0);
    let n4 = g.add_rectangle(2.0, 2.0, 2.0, 2.0);
    let n5 = g.add_rectangle(4.0, 2.0, 2.0, 2.0);
    for (u, v) in [
        (n0, n1),
        (n1, n2),
        (n3, n4),
        (n4, n5),
        (n0, n3),
        (n1, n4),
        (n2, n5),
    ] {
        g.add_edge(u, v, GuidePreference::NONE);
    }
    g
}

#[test]
fn ros2_navmesh_replans_around_action_mode_robot() -> Result<(), Box<dyn std::error::Error>> {
    let context = isolated_context()?;
    let mut executor = context.create_basic_executor();
    let test_node = Arc::new(executor.create_node("test_navmesh_replan_node")?);
    let server_node = Arc::new(executor.create_node("navmesh_path_server_test")?);

    let planner =
        NavMeshLacamPlanner::from_nav_graph(make_3x2_nav_graph(), NavMeshLacamConfig::default());
    let path_server_guard = start_path_server(Arc::clone(&server_node), planner)?;

    let discovery_pub = test_node.create_publisher::<ParticipantList>(
        "/destination/discovery".transient_local().reliable(),
    )?;
    let map_pub =
        test_node.create_publisher::<OccupancyGrid>("/map".transient_local().reliable())?;

    let r1_progress_pub = test_node
        .create_publisher::<Progress>("robot1/plan/progress".transient_local().reliable())?;
    let r2_progress_pub = test_node
        .create_publisher::<Progress>("robot2/plan/progress".transient_local().reliable())?;
    let r1_dest_pub = test_node
        .create_publisher::<Destination>("robot1/destination".transient_local().reliable())?;
    let r2_dest_pub = test_node
        .create_publisher::<Destination>("robot2/destination".transient_local().reliable())?;

    let r1_plans: Arc<Mutex<Vec<Plan>>> = Arc::new(Mutex::new(Vec::new()));
    let r1_plans_clone = Arc::clone(&r1_plans);
    let _r1_plan_sub = test_node.create_subscription::<Plan, _>(
        "robot1/plan".transient_local().reliable(),
        move |msg: Plan| {
            r1_plans_clone.lock().unwrap().push(msg);
        },
    )?;

    let r2_plans: Arc<Mutex<Vec<Plan>>> = Arc::new(Mutex::new(Vec::new()));
    let r2_plans_clone = Arc::clone(&r2_plans);
    let _r2_plan_sub = test_node.create_subscription::<Plan, _>(
        "robot2/plan".transient_local().reliable(),
        move |msg: Plan| {
            r2_plans_clone.lock().unwrap().push(msg);
        },
    )?;

    // Publish clear 6x4 occupancy grid
    let mut map_msg = OccupancyGrid::default();
    map_msg.info.resolution = 1.0;
    map_msg.info.width = 6;
    map_msg.info.height = 4;
    map_msg.data = vec![0; 24];
    map_pub.publish(&map_msg)?;

    let mut discovery_msg = ParticipantList::default();
    for id in ["robot1", "robot2"] {
        discovery_msg.participants.push(Participant {
            name: id.to_string(),
            components: vec![],
        });
    }
    discovery_pub.publish(&discovery_msg)?;

    // robot1 starts at (1, 1) and plans to (3, 1); robot2 sits at (1, 3)
    let mut r1_progress = Progress::default();
    r1_progress.pose.pose.position.x = 1.0;
    r1_progress.pose.pose.position.y = 1.0;
    r1_progress.mode = Progress::MODE_IDLE;

    let mut r2_progress = Progress::default();
    r2_progress.pose.pose.position.x = 1.0;
    r2_progress.pose.pose.position.y = 1.0;
    r2_progress.mode = Progress::MODE_IDLE;

    let mut r1_dest = Destination::default();
    r1_dest.session.uuid = [1; 16];
    r1_dest.constraints.regions.push(TargetRegion {
        region: Region {
            points: vec![3.0, 1.0],
            hint: Region::HINT_POINT,
        },
        ..Default::default()
    });
    r1_dest_pub.publish(&r1_dest)?;

    let timeout = std::time::Duration::from_secs(5);
    let start = std::time::Instant::now();
    let mut r1_initial_plan = None;
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        r2_progress_pub.publish(&r2_progress)?;
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(100)));
        if let Some(plan) = r1_plans.lock().unwrap().first().cloned() {
            r1_initial_plan = Some(plan);
            break;
        }
    }
    let r1_initial_plan = r1_initial_plan.expect("Timeout waiting for robot1 initial navmesh plan");

    // robot1 arrives at (3, 1) and enters MODE_ACTION
    let last_wp_idx = (r1_initial_plan.waypoints.len().saturating_sub(1)) as u64;
    r1_progress.pose.pose.position.x = 3.0;
    r1_progress.pose.pose.position.y = 1.0;
    r1_progress.mode = Progress::MODE_ACTION;
    r1_progress.reached_waypoint = last_wp_idx;
    r1_progress.target_waypoint = last_wp_idx;
    r1_progress.plan_id = r1_initial_plan.plan_id.clone();

    let observed_action = Arc::new(AtomicBool::new(false));
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        let obs = Arc::clone(&observed_action);
        let _ = path_server_guard.destinations_worker.run(move |server| {
            if server.is_executing_process("robot1") {
                obs.store(true, Ordering::Relaxed);
            }
        });
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(50)));
        if observed_action.load(Ordering::Relaxed) {
            break;
        }
    }
    assert!(
        observed_action.load(Ordering::Relaxed),
        "Timeout waiting for server to observe robot1 MODE_ACTION"
    );

    // Send robot2 from (1, 1) to (5, 1) -> must detour around robot1 at (3, 1)
    let mut r2_dest = Destination::default();
    r2_dest.session.uuid = [2; 16];
    r2_dest.constraints.regions.push(TargetRegion {
        region: Region {
            points: vec![5.0, 1.0],
            hint: Region::HINT_POINT,
        },
        ..Default::default()
    });
    r2_dest_pub.publish(&r2_dest)?;

    let start = std::time::Instant::now();
    let mut r2_plan = None;
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        r2_progress_pub.publish(&r2_progress)?;
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(100)));
        if let Some(plan) = r2_plans.lock().unwrap().first().cloned() {
            r2_plan = Some(plan);
            break;
        }
    }
    let r2_plan = r2_plan.expect("Timeout waiting for robot2 navmesh plan");

    assert_eq!(
        r1_plans.lock().unwrap().len(),
        1,
        "robot1 in MODE_ACTION should not be replanned"
    );
    assert!(
        r2_plan
            .waypoints
            .iter()
            .all(|wp| (wp.position[0] - 3.0).hypot(wp.position[1] - 1.0) > 0.5),
        "robot2 drove through robot1's committed polygon at (3, 1): {:?}",
        r2_plan.waypoints
    );
    assert!(
        r2_plan.waypoints.iter().any(|wp| wp.position[1] > 2.5),
        "robot2 should detour through upper row (y > 2.5): {:?}",
        r2_plan.waypoints
    );

    Ok(())
}
