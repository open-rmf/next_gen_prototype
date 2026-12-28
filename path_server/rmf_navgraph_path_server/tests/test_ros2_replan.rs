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
use rmf_navgraph_path_server::{NavGraphCcbsConfig, NavGraphCcbsPlanner};
use rmf_path_server::start_path_server;
use rmf_site_nav_adapter::{
    extract_guided_graph,
    rmf_site_format::{
        Anchor, AssociatedGraphs, Edge, Lane, Location, Motion, NameInSite, Point, ReverseLane,
        Site,
    },
    GuidedGraphFilter,
};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::msg::{
    Destination, Participant, ParticipantList, Plan, Progress, TargetNode,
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

fn make_3x2_guided_site() -> Site {
    let mut site = Site::blank_L1("guided_ros2_test".to_string());
    let level = site.levels.get_mut(&1).unwrap();
    level.anchors.insert(10, Anchor::Translate2D([0.0, 0.0]));
    level.anchors.insert(11, Anchor::Translate2D([4.0, 0.0]));
    level.anchors.insert(12, Anchor::Translate2D([8.0, 0.0]));
    level.anchors.insert(13, Anchor::Translate2D([0.0, 4.0]));
    level.anchors.insert(14, Anchor::Translate2D([4.0, 4.0]));
    level.anchors.insert(15, Anchor::Translate2D([8.0, 4.0]));

    for (lane_id, (a, b)) in [
        (1, (10, 11)),
        (2, (11, 12)),
        (3, (13, 14)),
        (4, (14, 15)),
        (5, (10, 13)),
        (6, (11, 14)),
        (7, (12, 15)),
    ] {
        site.navigation.guided.lanes.insert(
            lane_id,
            Lane {
                anchors: Edge::new(a, b),
                forward: Motion::default(),
                reverse: ReverseLane::Same,
                mutex: Default::default(),
                graphs: AssociatedGraphs::All,
                marker: Default::default(),
            },
        );
    }

    for (id, anchor, name) in [(100, 10, "west"), (101, 11, "mid"), (102, 12, "east")] {
        site.navigation.guided.locations.insert(
            id,
            Location {
                anchor: Point(anchor),
                tags: Default::default(),
                name: NameInSite(name.to_string()),
                mutex: Default::default(),
                graphs: AssociatedGraphs::All,
            },
        );
    }
    site
}

fn make_named_dest(uuid_byte: u8, name: &str) -> Destination {
    let mut dest = Destination::default();
    dest.session.uuid = [uuid_byte; 16];
    let mut node = TargetNode::default();
    node.key.name = vec![name.into()].try_into().unwrap();
    dest.constraints.nodes.push(node);
    dest
}

#[test]
fn ros2_navgraph_replans_around_action_mode_robot() -> Result<(), Box<dyn std::error::Error>> {
    let context = isolated_context()?;
    let mut executor = context.create_basic_executor();
    let test_node = Arc::new(executor.create_node("test_navgraph_replan_node")?);
    let server_node = Arc::new(executor.create_node("navgraph_path_server_test")?);

    let site = make_3x2_guided_site();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default())?;
    let planner = NavGraphCcbsPlanner::from_extracted(extracted, NavGraphCcbsConfig::default());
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

    let mut map_msg = OccupancyGrid::default();
    map_msg.info.resolution = 1.0;
    map_msg.info.width = 10;
    map_msg.info.height = 6;
    map_msg.info.origin.position.x = -1.0;
    map_msg.info.origin.position.y = -1.0;
    map_msg.data = vec![0; 60];
    map_pub.publish(&map_msg)?;

    let mut discovery_msg = ParticipantList::default();
    for id in ["robot1", "robot2"] {
        discovery_msg.participants.push(Participant {
            name: id.to_string(),
            components: vec![],
        });
    }
    discovery_pub.publish(&discovery_msg)?;

    let mut r1_progress = Progress::default();
    r1_progress.pose.pose.position.x = 0.0;
    r1_progress.pose.pose.position.y = 0.0;
    r1_progress.pose.pose.orientation.w = 1.0;
    r1_progress.mode = Progress::MODE_IDLE;

    let mut r2_progress = Progress::default();
    r2_progress.pose.pose.position.x = 0.0;
    r2_progress.pose.pose.position.y = 0.0;
    r2_progress.pose.pose.orientation.w = 1.0;
    r2_progress.mode = Progress::MODE_IDLE;

    // robot1 plans to "mid" at (4.0, 0.0)
    r1_dest_pub.publish(&make_named_dest(1, "mid"))?;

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
    let r1_initial_plan =
        r1_initial_plan.expect("Timeout waiting for robot1 initial navgraph plan");

    // robot1 enters MODE_ACTION at (4.0, 0.0)
    let last_wp_idx = (r1_initial_plan.waypoints.len().saturating_sub(1)) as u64;
    r1_progress.pose.pose.position.x = 4.0;
    r1_progress.pose.pose.position.y = 0.0;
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
            if server.is_executing_action("robot1") {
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

    // Send robot2 from (0, 0) to "east" (8, 0) -> must detour around robot1 at (4, 0)
    r2_dest_pub.publish(&make_named_dest(2, "east"))?;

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
    let r2_plan = r2_plan.expect("Timeout waiting for robot2 navgraph plan");

    assert_eq!(
        r1_plans.lock().unwrap().len(),
        1,
        "robot1 in MODE_ACTION should not be replanned"
    );
    assert!(
        r2_plan
            .waypoints
            .iter()
            .all(|wp| (wp.position[0] - 4.0).hypot(wp.position[1] - 0.0) > 0.5),
        "robot2 drove through robot1 at (4, 0): {:?}",
        r2_plan.waypoints
    );
    assert!(
        r2_plan.waypoints.iter().any(|wp| wp.position[1] > 3.0),
        "robot2 should detour through upper corridor (y > 3.0): {:?}",
        r2_plan.waypoints
    );

    Ok(())
}

#[test]
fn ros2_navgraph_propagates_resample_dt_and_default_radius(
) -> Result<(), Box<dyn std::error::Error>> {
    let context = isolated_context()?;
    let mut executor = context.create_basic_executor();
    let test_node = Arc::new(executor.create_node("test_navgraph_params_node")?);
    let server_node = Arc::new(executor.create_node("navgraph_params_server_test")?);

    let site = make_3x2_guided_site();
    let extracted = extract_guided_graph(&site, &GuidedGraphFilter::default())?;
    let config = NavGraphCcbsConfig {
        default_radius: 0.30,
        resample_dt: 0.5,
        ..Default::default()
    };
    let planner = NavGraphCcbsPlanner::from_extracted(extracted, config);
    let path_server_guard = start_path_server(Arc::clone(&server_node), planner)?;

    let discovery_pub = test_node.create_publisher::<ParticipantList>(
        "/destination/discovery".transient_local().reliable(),
    )?;
    let r1_progress_pub = test_node
        .create_publisher::<Progress>("robot1/plan/progress".transient_local().reliable())?;
    let r1_dest_pub = test_node
        .create_publisher::<Destination>("robot1/destination".transient_local().reliable())?;

    let r1_plans: Arc<Mutex<Vec<Plan>>> = Arc::new(Mutex::new(Vec::new()));
    let r1_plans_clone = Arc::clone(&r1_plans);
    let _r1_plan_sub = test_node.create_subscription::<Plan, _>(
        "robot1/plan".transient_local().reliable(),
        move |msg: Plan| {
            r1_plans_clone.lock().unwrap().push(msg);
        },
    )?;

    let mut discovery_msg = ParticipantList::default();
    discovery_msg.participants.push(Participant {
        name: "robot1".to_string(),
        components: vec![],
    });
    discovery_pub.publish(&discovery_msg)?;

    let mut r1_progress = Progress::default();
    r1_progress.pose.pose.position.x = 0.0;
    r1_progress.pose.pose.position.y = 0.0;
    r1_progress.pose.pose.orientation.w = 1.0;
    r1_progress.mode = Progress::MODE_IDLE;
    r1_dest_pub.publish(&make_named_dest(7, "mid"))?;

    let timeout = std::time::Duration::from_secs(5);
    let start = std::time::Instant::now();
    let mut plan = None;
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(100)));
        if let Some(p) = r1_plans.lock().unwrap().first().cloned() {
            plan = Some(p);
            break;
        }
    }
    let plan = plan.expect("Timeout waiting for robot1 plan with custom resample_dt");
    assert!(
        plan.waypoints.len() >= 3,
        "expected >= 3 waypoints, got {}",
        plan.waypoints.len()
    );
    let dt = plan.waypoints[1].progress - plan.waypoints[0].progress;
    assert!(
        (dt - 0.5).abs() < 1e-4,
        "expected Waypoint.progress step of 0.5s, got {dt}"
    );

    let observed_radius = Arc::new(Mutex::new(None));
    let obs_clone = Arc::clone(&observed_radius);
    let _ = path_server_guard.destinations_worker.run(move |server| {
        if let Ok(map) = server.footprints.lock() {
            *obs_clone.lock().unwrap() = map.get("robot1").copied();
        }
    });
    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_secs(2) {
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(50)));
        if observed_radius.lock().unwrap().is_some() {
            break;
        }
    }
    let radius = observed_radius
        .lock()
        .unwrap()
        .expect("robot1 should have footprint radius recorded");
    assert!(
        (radius - 0.30).abs() < 1e-4,
        "expected default_radius 0.30m in PlanServer.footprints, got {radius}"
    );

    Ok(())
}
