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

mod common;

use mapf_post::na::{Isometry2, Vector2};
use rclrs::{CreateBasicExecutor, IntoPrimitiveOptions, SpinOptions};
use rmf_path_server::{start_path_server, Map, MapfPlanner};
use ros_env::nav_msgs::msg::OccupancyGrid;
use ros_env::rmf_prototype_msgs::{
    self,
    msg::{Destination, Participant, ParticipantList, Progress},
};
use std::collections::HashMap;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};

struct TestPlanner {
    received_map: Arc<Mutex<Option<Map>>>,
}

impl MapfPlanner for TestPlanner {
    fn plan(
        &self,
        _starts: &HashMap<String, Progress>,
        _goals: &HashMap<String, Destination>,
        _footprints: &HashMap<String, Arc<dyn mapf_post::shape::Shape>>,
        robot_ids: &[String],
        map: &Map,
        _cancellation: Arc<AtomicBool>,
    ) -> Result<Vec<Vec<Isometry2<f32>>>, Box<dyn std::error::Error>> {
        if let Ok(mut guard) = self.received_map.lock() {
            *guard = Some(map.clone());
        }
        let mut plan = Vec::new();
        for id in robot_ids {
            if id == "robot1" {
                // robot1 moves horizontally: (0, 3) -> (1, 3) -> (2, 3)
                plan.push(vec![
                    Isometry2::new(Vector2::new(0.0, 3.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 3.0), 0.0),
                    Isometry2::new(Vector2::new(2.0, 3.0), 0.0),
                ]);
            } else {
                // robot2 moves vertically across (1, 3): (1, 2) -> (1, 3) -> (1, 4)
                plan.push(vec![
                    Isometry2::new(Vector2::new(1.0, 2.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 3.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 4.0), 0.0),
                ]);
            }
        }
        Ok(plan)
    }
}

#[test]
fn test_action_mode_robot_excluded_from_replan_and_cross_plan_dependencies_computed(
) -> Result<(), Box<dyn std::error::Error>> {
    let context = common::isolated_context()?;
    let mut executor = context.create_basic_executor();
    let test_node = Arc::new(executor.create_node("test_action_mode_node")?);
    let server_node = Arc::new(executor.create_node("path_server_action_mode")?);

    let received_map = Arc::new(Mutex::new(None));
    let planner = TestPlanner {
        received_map: Arc::clone(&received_map),
    };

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

    let r1_plans = Arc::new(Mutex::new(Vec::new()));
    let r1_plans_clone = Arc::clone(&r1_plans);
    let _r1_plan_sub = test_node.create_subscription::<rmf_prototype_msgs::msg::Plan, _>(
        "robot1/plan".transient_local().reliable(),
        move |msg: rmf_prototype_msgs::msg::Plan| {
            r1_plans_clone.lock().unwrap().push(msg);
        },
    )?;

    let r2_plans = Arc::new(Mutex::new(Vec::new()));
    let r2_plans_clone = Arc::clone(&r2_plans);
    let _r2_plan_sub = test_node.create_subscription::<rmf_prototype_msgs::msg::Plan, _>(
        "robot2/plan".transient_local().reliable(),
        move |msg: rmf_prototype_msgs::msg::Plan| {
            r2_plans_clone.lock().unwrap().push(msg);
        },
    )?;

    let mut map_msg = OccupancyGrid::default();
    map_msg.info.resolution = 1.0;
    map_msg.info.width = 10;
    map_msg.info.height = 10;
    map_msg.info.origin.position.x = -0.5;
    map_msg.info.origin.position.y = -0.5;
    map_msg.data = vec![0; 100];
    map_pub.publish(&map_msg)?;

    let mut discovery_msg = ParticipantList::default();
    for id in ["robot1", "robot2"] {
        discovery_msg.participants.push(Participant {
            name: id.to_string(),
            components: vec![],
        });
    }
    discovery_pub.publish(&discovery_msg)?;

    // Session 1: robot1 is IDLE at (0.0, 3.0) and receives its initial plan to (2.0, 3.0)
    let mut r1_progress = Progress::default();
    r1_progress.pose.pose.position.x = 0.0;
    r1_progress.pose.pose.position.y = 3.0;
    r1_progress.mode = Progress::MODE_IDLE;
    r1_progress_pub.publish(&r1_progress)?;

    let mut r2_progress = Progress::default();
    r2_progress.pose.pose.position.x = 1.0;
    r2_progress.pose.pose.position.y = 2.0;
    r2_progress.mode = Progress::MODE_IDLE;
    r2_progress_pub.publish(&r2_progress)?;

    let mut r1_dest = Destination::default();
    r1_dest.session.uuid = [1; 16];
    r1_dest
        .constraints
        .regions
        .push(rmf_prototype_msgs::msg::TargetRegion {
            region: rmf_prototype_msgs::msg::Region {
                points: vec![2.0, 3.0],
                ..Default::default()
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
    let r1_initial_plan = r1_initial_plan.expect("Timeout waiting for robot1 initial plan");
    assert_eq!(r1_initial_plan.plan_id.destination_session.uuid, [1; 16]);
    assert_eq!(r1_initial_plan.plan_id.plan_version, 0);

    // Session 2: robot1 enters MODE_ACTION at (2.0, 3.0).
    // Wait until the server has observed robot1's MODE_ACTION progress before sending new destinations.
    r1_progress.pose.pose.position.x = 2.0;
    r1_progress.pose.pose.position.y = 3.0;
    r1_progress.mode = Progress::MODE_ACTION;
    r1_progress.reached_waypoint = 2;
    r1_progress.target_waypoint = 2;
    r1_progress.plan_id = r1_initial_plan.plan_id.clone();
    let observed_action_mode = Arc::new(AtomicBool::new(false));
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        let observed_clone = Arc::clone(&observed_action_mode);
        let _ = path_server_guard.destinations_worker.run(move |server| {
            if server.is_executing_process("robot1") {
                observed_clone.store(true, std::sync::atomic::Ordering::Relaxed);
            }
        });
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(50)));
        if observed_action_mode.load(std::sync::atomic::Ordering::Relaxed) {
            break;
        }
    }
    assert!(
        observed_action_mode.load(std::sync::atomic::Ordering::Relaxed),
        "Timeout waiting for server to observe robot1 MODE_ACTION"
    );

    let mut r1_dest_deferred = Destination::default();
    r1_dest_deferred.session.uuid = [11; 16];
    r1_dest_deferred
        .constraints
        .regions
        .push(rmf_prototype_msgs::msg::TargetRegion {
            region: rmf_prototype_msgs::msg::Region {
                points: vec![2.0, 4.0],
                ..Default::default()
            },
            ..Default::default()
        });
    r1_dest_pub.publish(&r1_dest_deferred)?;

    let mut r2_dest = Destination::default();
    r2_dest.session.uuid = [2; 16];
    r2_dest
        .constraints
        .regions
        .push(rmf_prototype_msgs::msg::TargetRegion {
            region: rmf_prototype_msgs::msg::Region {
                points: vec![1.0, 4.0],
                ..Default::default()
            },
            ..Default::default()
        });
    r2_dest_pub.publish(&r2_dest)?;

    let start = std::time::Instant::now();
    let mut r2_planned = false;
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        r2_progress_pub.publish(&r2_progress)?;
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(100)));

        if let Some(r2_plan) = r2_plans.lock().unwrap().first().cloned() {
            // robot1 is in MODE_ACTION so it must still only have its 1st plan
            assert_eq!(
                r1_plans.lock().unwrap().len(),
                1,
                "robot1 in MODE_ACTION should not be replanned"
            );
            // Cell (2, 3) should be marked occupied (100) in the map passed to the planner
            let map = received_map.lock().unwrap().clone().unwrap();
            assert_eq!(map.grid.data[3 * 10 + 2], 100);
            assert!(
                map.committed_paths
                    .iter()
                    .any(|(id, path)| id == "robot1" && !path.is_empty()),
                "expected robot1 in map.committed_paths, got {:?}",
                map.committed_paths
            );

            // And robot2's plan must have cross-plan traffic dependencies on robot1's Session 1 plan!
            let blockers = &r2_plan.waypoints[0].departure_blockers;
            assert!(
                !blockers.is_empty(),
                "Expected cross-plan departure_blockers on robot2 waypoint 0"
            );
            assert!(
                blockers.iter().any(|b| {
                    b.name == "robot1"
                        && b.plan_id == r1_initial_plan.plan_id
                        && (b.required_progress - 2.0).abs() < 1e-5
                }),
                "Expected robot2 to depend on robot1 plan {:?} reaching progress 2.0, got: {:?}",
                r1_initial_plan.plan_id,
                blockers
            );

            r2_planned = true;
            break;
        }
    }
    assert!(r2_planned, "Timeout waiting for robot2 plan");

    // Once robot1 finishes its action and reports MODE_IDLE, its deferred destination should be planned
    r1_progress.mode = Progress::MODE_IDLE;
    let start = std::time::Instant::now();
    while start.elapsed() < timeout {
        r1_progress_pub.publish(&r1_progress)?;
        r2_progress_pub.publish(&r2_progress)?;
        executor.spin(SpinOptions::spin_once().timeout(std::time::Duration::from_millis(100)));

        if r1_plans.lock().unwrap().len() >= 2 {
            return Ok(());
        }
    }

    Err("Timeout waiting for deferred robot1 plan after leaving MODE_ACTION".into())
}

#[test]
fn test_cancelled_snapshot_preserves_in_flight_destination(
) -> Result<(), Box<dyn std::error::Error>> {
    let context = common::isolated_context()?;
    let executor = context.create_basic_executor();
    let server_node = executor.create_node("path_server_cancel_race")?;

    let received_map = Arc::new(Mutex::new(None));
    let planner = TestPlanner { received_map };
    let footprints = Arc::new(Mutex::new(HashMap::new()));
    let mut server = rmf_path_server::PlanServer::new(server_node, planner, footprints);

    let mut progress = Progress::default();
    progress.mode = Progress::MODE_IDLE;
    server.handle_progress("robot1", progress.clone());
    server.handle_progress("robot2", progress);

    let mut dest1 = Destination::default();
    dest1.session.uuid = [21; 16];
    server.handle_destination("robot1", dest1);

    // Take the first snapshot (simulating the 100ms timer firing right after robot1's destination)
    let snapshot1 = server
        .take_snapshot()
        .expect("Expected snapshot for robot1");
    assert_eq!(snapshot1.goals.len(), 1);
    assert_eq!(snapshot1.goals["robot1"].session.uuid, [21; 16]);

    // Before snapshot1 finishes, robot2's destination arrives and cancels snapshot1
    let mut dest2 = Destination::default();
    dest2.session.uuid = [22; 16];
    server.handle_destination("robot2", dest2);
    assert!(snapshot1
        .cancellation
        .load(std::sync::atomic::Ordering::Relaxed));

    // The next snapshot must still include robot1's destination [21; 16] as well as robot2's [22; 16]
    let snapshot2 = server
        .take_snapshot()
        .expect("Expected snapshot2 after cancellation");
    assert_eq!(snapshot2.goals.len(), 2);
    assert_eq!(snapshot2.goals["robot1"].session.uuid, [21; 16]);
    assert_eq!(snapshot2.goals["robot2"].session.uuid, [22; 16]);

    Ok(())
}

#[test]
fn test_process_progress_status_running_blocks_replan_until_succeeded(
) -> Result<(), Box<dyn std::error::Error>> {
    use ros_env::rmf_prototype_msgs::msg::{PlanId, ProcessId, ProcessProgress};

    let context = common::isolated_context()?;
    let executor = context.create_basic_executor();
    let server_node = executor.create_node("path_server_process_progress")?;

    let received_map = Arc::new(Mutex::new(None));
    let planner = TestPlanner { received_map };
    let footprints = Arc::new(Mutex::new(HashMap::new()));
    let mut server = rmf_path_server::PlanServer::new(server_node, planner, footprints);

    // Note: Progress.mode stays MODE_IDLE (no fleet-adapter MODE_ACTION);
    // replan prevention comes strictly from ProcessProgress::STATUS_RUNNING.
    let mut progress = Progress::default();
    progress.mode = Progress::MODE_IDLE;
    server.handle_progress("robot1", progress.clone());
    server.handle_progress("robot2", progress);

    server.handle_process_progress(
        "robot1",
        ProcessProgress {
            process_id: ProcessId {
                plan_id: PlanId::default(),
                waypoint_id: 1,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            status: ProcessProgress::STATUS_RUNNING,
        },
    );
    assert!(server.is_executing_process("robot1"));

    // Send destinations for both robot1 (executing arrival_process) and robot2
    let mut dest1 = Destination::default();
    dest1.session.uuid = [31; 16];
    server.handle_destination("robot1", dest1);

    let mut dest2 = Destination::default();
    dest2.session.uuid = [32; 16];
    server.handle_destination("robot2", dest2);

    // Snapshot while robot1's ProcessProgress is STATUS_RUNNING must exclude robot1!
    let snapshot_running = server
        .take_snapshot()
        .expect("Expected snapshot for robot2 while robot1 is STATUS_RUNNING");
    assert_eq!(snapshot_running.robot_ids, vec!["robot2".to_string()]);
    assert!(!snapshot_running.goals.contains_key("robot1"));

    // Once rmf_process_executor reports STATUS_SUCCEEDED, robot1 is no longer blocked
    server.is_planning = false;
    server.handle_process_progress(
        "robot1",
        ProcessProgress {
            process_id: ProcessId {
                plan_id: PlanId::default(),
                waypoint_id: 1,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            status: ProcessProgress::STATUS_SUCCEEDED,
        },
    );
    assert!(!server.is_executing_process("robot1"));

    let snapshot_done = server
        .take_snapshot()
        .expect("Expected snapshot including robot1 after STATUS_SUCCEEDED");
    assert!(snapshot_done.goals.contains_key("robot1"));

    Ok(())
}

#[test]
fn test_process_progress_status_failed_halts_replan_until_new_destination(
) -> Result<(), Box<dyn std::error::Error>> {
    use ros_env::rmf_prototype_msgs::msg::{PlanId, ProcessId, ProcessProgress};

    let context = common::isolated_context()?;
    let executor = context.create_basic_executor();
    let server_node = executor.create_node("path_server_process_failed")?;

    let received_map = Arc::new(Mutex::new(None));
    let planner = TestPlanner { received_map };
    let footprints = Arc::new(Mutex::new(HashMap::new()));
    let mut server = rmf_path_server::PlanServer::new(server_node, planner, footprints);

    let mut progress = Progress::default();
    progress.mode = Progress::MODE_IDLE;
    server.handle_progress("robot1", progress.clone());
    server.handle_progress("robot2", progress);

    let mut dest1 = Destination::default();
    dest1.session.uuid = [41; 16];
    server.handle_destination("robot1", dest1);

    // robot1's process fails on destination [41; 16]
    server.handle_process_progress(
        "robot1",
        ProcessProgress {
            process_id: ProcessId {
                plan_id: PlanId::default(),
                waypoint_id: 1,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            status: ProcessProgress::STATUS_FAILED,
        },
    );
    assert!(server.has_failed_process("robot1"));

    // While robot1 is halted on its failed process, robot2 requests a plan:
    // robot1 must be excluded from replanning its failed destination!
    let mut dest2 = Destination::default();
    dest2.session.uuid = [42; 16];
    server.handle_destination("robot2", dest2);

    let snapshot_while_failed = server
        .take_snapshot()
        .expect("Expected snapshot for robot2 while robot1 is halted on STATUS_FAILED");
    assert_eq!(snapshot_while_failed.robot_ids, vec!["robot2".to_string()]);
    assert!(!snapshot_while_failed.goals.contains_key("robot1"));

    // Sending a NEW destination session [43; 16] to robot1 clears its failed state and replans it
    server.is_planning = false;
    let mut dest1_new = Destination::default();
    dest1_new.session.uuid = [43; 16];
    server.handle_destination("robot1", dest1_new);
    assert!(!server.has_failed_process("robot1"));

    let snapshot_recovered = server
        .take_snapshot()
        .expect("Expected snapshot including robot1 after new destination session");
    assert!(snapshot_recovered.goals.contains_key("robot1"));
    assert_eq!(snapshot_recovered.goals["robot1"].session.uuid, [43; 16]);

    Ok(())
}

#[test]
fn test_process_progress_status_failed_with_on_error_continue_does_not_halt_replan(
) -> Result<(), Box<dyn std::error::Error>> {
    use ros_env::rmf_prototype_msgs::msg::{
        Plan, PlanId, ProcessId, ProcessProgress, ProcessSpec, Waypoint,
    };

    let context = common::isolated_context()?;
    let executor = context.create_basic_executor();
    let server_node = executor.create_node("path_server_process_continue")?;

    let received_map = Arc::new(Mutex::new(None));
    let planner = TestPlanner { received_map };
    let footprints = Arc::new(Mutex::new(HashMap::new()));
    let mut server = rmf_path_server::PlanServer::new(server_node, planner, footprints);

    let mut progress = Progress::default();
    progress.mode = Progress::MODE_IDLE;
    server.handle_progress("robot1", progress);

    let mut dest1 = Destination::default();
    dest1.session.uuid = [51; 16];
    server.handle_destination("robot1", dest1);

    let mut plan = Plan::default();
    plan.plan_id = PlanId {
        destination_session: ros_env::unique_identifier_msgs::msg::UUID { uuid: [51; 16] },
        plan_version: 1,
    };
    let wp0 = Waypoint::default();
    let mut wp1 = Waypoint::default();
    wp1.arrival_process = ProcessSpec {
        body: "optional_chime".to_string(),
        on_error: ProcessSpec::ON_ERROR_CONTINUE,
        ..Default::default()
    };
    let wp2 = Waypoint::default();
    plan.waypoints = vec![wp0, wp1, wp2];
    server
        .plan_registry
        .insert_plan("robot1".to_string(), plan.clone());

    // Process fails with ON_ERROR_CONTINUE: no PlanError is emitted and robot1 must NOT be halted.
    server.handle_process_progress(
        "robot1",
        ProcessProgress {
            process_id: ProcessId {
                plan_id: plan.plan_id.clone(),
                waypoint_id: 1,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            status: ProcessProgress::STATUS_FAILED,
        },
    );
    assert!(!server.has_failed_process("robot1"));

    let snapshot = server
        .take_snapshot()
        .expect("Expected snapshot including robot1 after ON_ERROR_CONTINUE failure");
    assert!(snapshot.goals.contains_key("robot1"));
    assert_eq!(snapshot.goals["robot1"].session.uuid, [51; 16]);

    Ok(())
}
