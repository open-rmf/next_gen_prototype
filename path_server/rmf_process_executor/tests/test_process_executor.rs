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

use bevy::prelude::*;
use bevy_ros2::RclrsExecutorCommands;
use crossflow::prelude::*;
use futures::FutureExt;
use rclrs::{Context, CreateBasicExecutor, IntoPrimitiveOptions, SpinOptions};
use rmf_process_executor::{
    JsonMessage, JsonSchema, ProcessExecution, ProcessExecutorAppExt, ProcessExecutorConfig,
    ProcessExecutorPlugin, ProcessRequest,
};
use ros_env::rmf_prototype_msgs::msg::{
    Participant, ParticipantList, PlanId, Process, ProcessError, ProcessId, ProcessProgress,
    ProcessSpec, SessionRefresh,
};
use serde::{Deserialize, Serialize};
use std::future::Future;
use std::sync::{
    atomic::{AtomicUsize, Ordering},
    Arc, Mutex,
};
use std::time::{Duration, Instant};

#[derive(Resource, Clone)]
struct CustomProcessCounter(Arc<AtomicUsize>);

fn custom_conveyor_process(
    Async { request, .. }: Async<ProcessRequest>,
    counter: Res<CustomProcessCounter>,
    executor_commands: Res<RclrsExecutorCommands>,
) -> impl Future<Output = ProcessExecution> {
    counter.0.fetch_add(1, Ordering::SeqCst);
    let req_clone = request.clone();
    executor_commands
        .run(async move {
            let (tx, rx) = tokio::sync::oneshot::channel::<()>();
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(120));
                let _ = tx.send(());
            });
            let _ = rx.await;
            req_clone.succeed()
        })
        .map(move |res| res.unwrap_or_else(|_| request.succeed()))
}

#[test]
fn test_custom_and_builtin_crossflow_processes_emit_running_and_succeeded() {
    let custom_counter = Arc::new(AtomicUsize::new(0));
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    app.insert_resource(CustomProcessCounter(Arc::clone(&custom_counter)));
    app.add_plugins(ProcessExecutorPlugin::with_config(ProcessExecutorConfig {
        default_process_duration_sec: 0.1,
        discovery_topic: "/test_proc_exec_1/discovery".to_string(),
        ..Default::default()
    }));

    let custom_service = app.spawn_service(custom_conveyor_process);
    app.register_process("custom_conveyor", custom_service);

    let context = Context::default_from_env().unwrap();
    let mut ros_exec = context.create_basic_executor();
    let test_node = ros_exec.create_node("test_process_executor_node").unwrap();

    let discovery_pub = test_node
        .create_publisher::<ParticipantList>(
            "/test_proc_exec_1/discovery".transient_local().reliable(),
        )
        .unwrap();
    let process_pub = test_node
        .create_publisher::<Process>("robot_proc_1/plan/process".transient_local().reliable())
        .unwrap();

    let observed_statuses = Arc::new(Mutex::new(Vec::<ProcessProgress>::new()));
    let observed_clone = Arc::clone(&observed_statuses);
    let _progress_sub = test_node
        .create_subscription::<ProcessProgress, _>(
            "robot_proc_1/plan/process/progress"
                .transient_local()
                .reliable(),
            move |msg: ProcessProgress| {
                observed_clone.lock().unwrap().push(msg);
            },
        )
        .unwrap();

    let discovery_msg = ParticipantList {
        participants: vec![Participant {
            name: "robot_proc_1".to_string(),
            components: vec![],
        }],
    };
    discovery_pub.publish(&discovery_msg).unwrap();

    let mut plan_id = PlanId::default();
    plan_id.destination_session.uuid = [42; 16];
    plan_id.plan_version = 1;

    // 1. Trigger custom_conveyor arrival process on waypoint 1
    let arrival_process = Process {
        process_id: ProcessId {
            plan_id: plan_id.clone(),
            waypoint_id: 1,
            phase: ProcessId::PHASE_ARRIVAL,
            process_version: 0,
        },
        spec: ProcessSpec {
            executor_type: "crossflow".to_string(),
            body: "custom_conveyor:station_A".to_string(),
            interruptible: false,
            ..Default::default()
        },
    };
    process_pub.publish(&arrival_process).unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut arrival_succeeded = false;
    while Instant::now() < deadline {
        discovery_pub.publish(&discovery_msg).unwrap();
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));

        let statuses = observed_statuses.lock().unwrap();
        if statuses.iter().any(|s| {
            s.process_id.waypoint_id == 1
                && s.process_id.phase == ProcessId::PHASE_ARRIVAL
                && s.status == ProcessProgress::STATUS_SUCCEEDED
        }) {
            arrival_succeeded = true;
            break;
        }
    }

    assert!(
        arrival_succeeded,
        "Timeout waiting for custom_conveyor arrival_process to succeed"
    );
    assert_eq!(custom_counter.load(Ordering::SeqCst), 1);
    {
        let statuses = observed_statuses.lock().unwrap();
        assert!(
            statuses.iter().any(|s| {
                s.process_id.waypoint_id == 1
                    && s.process_id.phase == ProcessId::PHASE_ARRIVAL
                    && s.status == ProcessProgress::STATUS_RUNNING
            }),
            "Expected STATUS_RUNNING before STATUS_SUCCEEDED"
        );
    }

    // 2. Trigger built-in wait departure process on waypoint 1
    let departure_process = Process {
        process_id: ProcessId {
            plan_id: plan_id.clone(),
            waypoint_id: 1,
            phase: ProcessId::PHASE_DEPARTURE,
            process_version: 0,
        },
        spec: ProcessSpec {
            executor_type: "crossflow".to_string(),
            body: r#"{"category": "wait", "duration_sec": 0.1}"#.to_string(),
            interruptible: false,
            ..Default::default()
        },
    };
    process_pub.publish(&departure_process).unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut departure_succeeded = false;
    while Instant::now() < deadline {
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));

        let statuses = observed_statuses.lock().unwrap();
        if statuses.iter().any(|s| {
            s.process_id.waypoint_id == 1
                && s.process_id.phase == ProcessId::PHASE_DEPARTURE
                && s.status == ProcessProgress::STATUS_SUCCEEDED
        }) {
            departure_succeeded = true;
            break;
        }
    }

    assert!(
        departure_succeeded,
        "Timeout waiting for wait departure_process to succeed"
    );

    // 3. Processes with empty or non-crossflow executor_type must be ignored
    let count_before = observed_statuses.lock().unwrap().len();
    for (wp_id, exec_type) in [(2, ""), (3, "bt_cpp")] {
        let ignored_process = Process {
            process_id: ProcessId {
                plan_id: plan_id.clone(),
                waypoint_id: wp_id,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            spec: ProcessSpec {
                executor_type: exec_type.to_string(),
                body: "wait:0.05".to_string(),
                interruptible: false,
                ..Default::default()
            },
        };
        process_pub.publish(&ignored_process).unwrap();
    }

    let ignore_deadline = Instant::now() + Duration::from_millis(300);
    while Instant::now() < ignore_deadline {
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));
    }
    assert_eq!(
        observed_statuses.lock().unwrap().len(),
        count_before,
        "Non-crossflow and empty executor_type processes must be ignored"
    );
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema)]
struct StepNodeConfig {
    step_name: String,
}

fn record_diagram_step(
    Blocking {
        request: (cfg, mut msg),
        ..
    }: Blocking<(StepNodeConfig, JsonMessage)>,
    counter: Res<CustomProcessCounter>,
) -> JsonMessage {
    counter.0.fetch_add(1, Ordering::SeqCst);
    if let Some(obj) = msg.as_object_mut() {
        obj.insert(
            "last_step".to_string(),
            serde_json::Value::String(cfg.step_name),
        );
    }
    msg
}

#[test]
fn test_crossflow_json_diagram_over_the_wire_executes_multi_step_workflow() {
    let step_counter = Arc::new(AtomicUsize::new(0));
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    app.insert_resource(CustomProcessCounter(Arc::clone(&step_counter)));
    app.add_plugins(ProcessExecutorPlugin::with_config(ProcessExecutorConfig {
        default_process_duration_sec: 0.1,
        discovery_topic: "/test_proc_exec_2/discovery".to_string(),
        ..Default::default()
    }));

    let step_service = app.spawn_service(record_diagram_step);
    app.register_diagram_node("record_step", step_service);

    let context = Context::default_from_env().unwrap();
    let mut ros_exec = context.create_basic_executor();
    let test_node = ros_exec
        .create_node("test_process_executor_diagram_node")
        .unwrap();

    let discovery_pub = test_node
        .create_publisher::<ParticipantList>(
            "/test_proc_exec_2/discovery".transient_local().reliable(),
        )
        .unwrap();
    let process_pub = test_node
        .create_publisher::<Process>("robot_diag_1/plan/process".transient_local().reliable())
        .unwrap();

    let observed_statuses = Arc::new(Mutex::new(Vec::<ProcessProgress>::new()));
    let observed_clone = Arc::clone(&observed_statuses);
    let _progress_sub = test_node
        .create_subscription::<ProcessProgress, _>(
            "robot_diag_1/plan/process/progress"
                .transient_local()
                .reliable(),
            move |msg: ProcessProgress| {
                observed_clone.lock().unwrap().push(msg);
            },
        )
        .unwrap();

    let discovery_msg = ParticipantList {
        participants: vec![Participant {
            name: "robot_diag_1".to_string(),
            components: vec![],
        }],
    };
    discovery_pub.publish(&discovery_msg).unwrap();

    let mut plan_id = PlanId::default();
    plan_id.destination_session.uuid = [77; 16];
    plan_id.plan_version = 1;

    // Multi-node Crossflow JSON Diagram sent directly over Process.spec.body:
    // step_a -> wait_step -> step_b -> terminate
    let diagram_json = r#"{
        "version": "0.1.0",
        "start": "step_a",
        "ops": {
            "step_a": {
                "type": "node",
                "builder": "record_step",
                "config": { "step_name": "load_pallet" },
                "next": "wait_step"
            },
            "wait_step": {
                "type": "node",
                "builder": "wait",
                "config": { "duration_sec": 0.08 },
                "next": "step_b"
            },
            "step_b": {
                "type": "node",
                "builder": "record_step",
                "config": { "step_name": "verify_latch" },
                "next": { "builtin": "terminate" }
            }
        }
    }"#;

    process_pub
        .publish(&Process {
            process_id: ProcessId {
                plan_id,
                waypoint_id: 2,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            spec: ProcessSpec {
                executor_type: "crossflow".to_string(),
                body: diagram_json.to_string(),
                interruptible: false,
                ..Default::default()
            },
        })
        .unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut diagram_succeeded = false;
    while Instant::now() < deadline {
        discovery_pub.publish(&discovery_msg).unwrap();
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));

        let statuses = observed_statuses.lock().unwrap();
        if statuses.iter().any(|s| {
            s.process_id.waypoint_id == 2
                && s.process_id.phase == ProcessId::PHASE_ARRIVAL
                && s.status == ProcessProgress::STATUS_SUCCEEDED
        }) {
            diagram_succeeded = true;
            break;
        }
    }

    assert!(
        diagram_succeeded,
        "Timeout waiting for Crossflow JSON Diagram process to succeed"
    );
    assert_eq!(
        step_counter.load(Ordering::SeqCst),
        2,
        "Expected both step_a and step_b nodes in the JSON diagram to execute"
    );
}

#[test]
fn test_interruptible_process_returns_unsupported_error() {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    app.add_plugins(ProcessExecutorPlugin::with_config(ProcessExecutorConfig {
        default_process_duration_sec: 0.1,
        discovery_topic: "/test_proc_exec_3/discovery".to_string(),
        ..Default::default()
    }));

    let context = Context::default_from_env().unwrap();
    let mut ros_exec = context.create_basic_executor();
    let test_node = ros_exec
        .create_node("test_process_executor_interruptible_node")
        .unwrap();

    let discovery_pub = test_node
        .create_publisher::<ParticipantList>(
            "/test_proc_exec_3/discovery".transient_local().reliable(),
        )
        .unwrap();
    let process_pub = test_node
        .create_publisher::<Process>("robot_int_1/plan/process".transient_local().reliable())
        .unwrap();

    let observed_statuses = Arc::new(Mutex::new(Vec::<ProcessProgress>::new()));
    let observed_clone = Arc::clone(&observed_statuses);
    let _progress_sub = test_node
        .create_subscription::<ProcessProgress, _>(
            "robot_int_1/plan/process/progress"
                .transient_local()
                .reliable(),
            move |msg: ProcessProgress| {
                observed_clone.lock().unwrap().push(msg);
            },
        )
        .unwrap();

    let observed_errors = Arc::new(Mutex::new(Vec::<ProcessError>::new()));
    let observed_err_clone = Arc::clone(&observed_errors);
    let _error_sub = test_node
        .create_subscription::<ProcessError, _>(
            "robot_int_1/plan/process/error"
                .transient_local()
                .reliable(),
            move |msg: ProcessError| {
                observed_err_clone.lock().unwrap().push(msg);
            },
        )
        .unwrap();

    let discovery_msg = ParticipantList {
        participants: vec![Participant {
            name: "robot_int_1".to_string(),
            components: vec![],
        }],
    };
    discovery_pub.publish(&discovery_msg).unwrap();

    let mut plan_id = PlanId::default();
    plan_id.destination_session.uuid = [88; 16];
    plan_id.plan_version = 1;

    process_pub
        .publish(&Process {
            process_id: ProcessId {
                plan_id,
                waypoint_id: 1,
                phase: ProcessId::PHASE_ARRIVAL,
                process_version: 0,
            },
            spec: ProcessSpec {
                executor_type: "crossflow".to_string(),
                body: "wait:0.1".to_string(),
                interruptible: true,
                ..Default::default()
            },
        })
        .unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut unsupported_failed = false;
    while Instant::now() < deadline {
        discovery_pub.publish(&discovery_msg).unwrap();
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));

        let statuses = observed_statuses.lock().unwrap();
        let errors = observed_errors.lock().unwrap();
        if statuses.iter().any(|s| {
            s.process_id.waypoint_id == 1
                && s.process_id.phase == ProcessId::PHASE_ARRIVAL
                && s.status == ProcessProgress::STATUS_FAILED
        }) && errors.iter().any(|e| {
            e.process_id.waypoint_id == 1
                && e.process_id.phase == ProcessId::PHASE_ARRIVAL
                && e.error.code == ProcessError::CODE_UNSUPPORTED
        }) {
            unsupported_failed = true;
            break;
        }
    }

    assert!(
        unsupported_failed,
        "Expected STATUS_FAILED on ~/plan/process/progress and CODE_UNSUPPORTED on ~/plan/process/error"
    );
}

#[test]
fn test_process_executor_publishes_session_refresh_on_discovery() {
    let mut app = App::new();
    app.add_plugins(ProcessExecutorPlugin::with_config(ProcessExecutorConfig {
        default_process_duration_sec: 0.1,
        discovery_topic: "/test_proc_exec_4/discovery".to_string(),
        executor_type: "crossflow".to_string(),
    }));

    let context = Context::default_from_env().unwrap();
    let mut ros_exec = context.create_basic_executor();
    let test_node = ros_exec
        .create_node("test_process_executor_session_refresh_driver")
        .unwrap();

    let discovery_pub = test_node
        .create_publisher::<ParticipantList>(
            "/test_proc_exec_4/discovery".transient_local().reliable(),
        )
        .unwrap();

    let observed_refreshes = Arc::new(Mutex::new(Vec::<SessionRefresh>::new()));
    let observed_clone = Arc::clone(&observed_refreshes);
    let _refresh_sub = test_node
        .create_subscription::<SessionRefresh, _>(
            "robot_sr_1/plan/process/session_refresh"
                .transient_local()
                .reliable(),
            move |msg: SessionRefresh| {
                observed_clone.lock().unwrap().push(msg);
            },
        )
        .unwrap();

    let discovery_msg = ParticipantList {
        participants: vec![Participant {
            name: "robot_sr_1".to_string(),
            components: vec![],
        }],
    };
    discovery_pub.publish(&discovery_msg).unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut got_refresh = false;
    while Instant::now() < deadline {
        discovery_pub.publish(&discovery_msg).unwrap();
        app.update();
        ros_exec.spin(SpinOptions::spin_once().timeout(Duration::from_millis(20)));

        let refreshes = observed_refreshes.lock().unwrap();
        if refreshes
            .iter()
            .any(|r| r.requested_by == "crossflow" && !r.reason.is_empty())
        {
            got_refresh = true;
            break;
        }
    }

    assert!(
        got_refresh,
        "Expected SessionRefresh with requested_by='crossflow' on ~/plan/process/session_refresh"
    );
}
