# Nav2 Integration for Next-Gen RMF

![image](./docs/images/nav2_traffic_demo.gif)

This folder contains the various packages required for Nav2 integration and demonstrates how Next Gen prototype messages and traffic management design is used for multi-robot coordination. The core `rmf_nav2_traffic` plugin manages incoming navigation requests and plans produced by the path server, and publishes action goals to the Nav2 server accordingly. We also incorporate [spatio_temporal_partition_layer](https://github.com/arjo129/spatio_temporal_partitioning) into the `rmf_nav2_traffic` plugin, where safe zone data is used to update the Nav2 costmap and provide partitions to facilitate path-planning.

## `Nav2TrafficTickWorkflow` & `AgentNavState` Architecture

Each managed robot entity owns a single `AgentNavState` component (in `rmf_nav2_traffic/src/state.rs`) that serves as the source of truth for its navigation lifecycle, active outer `NavigateToPose` request, active `PlanId`, costmap handshake, and a bounded ring buffer of inactive (completed, cancelled, or superseded) `destination_session` UUIDs.

Per-tick processing is scheduled deterministically by a single Crossflow workflow (`Nav2TrafficTickWorkflow`) driven on `Update`, replacing separate `PreUpdate` / `Update` / `PostUpdate` systems and the former `NavigationServices` continuous workflow. Inner Nav2 action feedback (`InnerNavigationFeedback`) is forwarded directly to the active outer request in `on_inner_navigation_feedback`.

### `Nav2TrafficTickWorkflow` Diagram

```mermaid
graph TD
    Start(["scope.start ()"]) --> Discovery[publish_discovery_service]
    Discovery --> Amcl[update_amcl_pose_service]
    Amcl --> Requests[process_nav_requests_and_cancellations_service]
    Requests --> SafeZones[process_plans_and_safe_zones_service]
    SafeZones --> Completion[reconcile_navigation_completion_service]
    Completion --> Terminate(["scope.terminate ()"])
```

- **`publish_discovery_service`**: Publishes `/destination/discovery` and `/plan/discovery` participant lists when agents are added.
- **`update_amcl_pose_service`**: Drains `/<robot>/inner/amcl_pose`, updates `AgentPose`, publishes `/<robot>/odom`, and emits `/<robot>/plan/progress` updates using `AgentNavState`.
- **`process_nav_requests_and_cancellations_service`**: Single site for polling client cancellations on the active outer request and accepting new outer `/<robot>/navigate_to_pose` goals (recording superseded/cancelled sessions as inactive and triggering `InnerNavigationServices::cancel_agent`).
- **`process_plans_and_safe_zones_service`**: Drains `/<robot>/plan`, costmap acks (`costmap_updated`), and `/<robot>/plan/safe_zone`. Enforces monotonic `SafeZone` versions (`safe_zone_version` within a `plan_id`; `plan_version` within a `destination_session`) and, when a `~/plan` publisher is active, joins each `SafeZone` with its matching `Plan` before publishing the costmap and promoting to `InnerNavigationServices::dispatch_target`.
- **`reconcile_navigation_completion_service`**: Completes the active outer `NavigateToPose` action once `AgentNavState::is_ready_to_complete()` holds (an inner goal for the active `destination_session` succeeded), `!client.has_active_goal()`, and the robot is within `threshold` of the target—recording the session inactive and publishing final `MODE_IDLE` progress.

### `AgentNavState` Lifecycle

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> WaitingForSafeZone: accept_new_request
    Idle --> WaitingForCostmapAck: SafeZone accepted (direct)
    WaitingForSafeZone --> WaitingForCostmapAck: matching (Plan, SafeZone) accepted
    WaitingForCostmapAck --> Executing: costmap seq acked (dispatch_target)
    Executing --> WaitingForCostmapAck: newer SafeZone accepted
    Executing --> Idle: complete_active_request / fail_session
    WaitingForSafeZone --> Idle: client cancel / fail_session
    WaitingForCostmapAck --> Idle: client cancel / fail_session
```

Key invariants:
- **Session isolation**: Completed, cancelled, and superseded `destination_session` UUIDs are recorded in `inactive_sessions` (bounded ring buffer, capacity 128) so trailing `SafeZone` or `Plan` messages from prior goals are ignored rather than preempting a newly submitted goal.
- **`(Plan, SafeZone)` join**: When `~/plan` has an active publisher, `SafeZone`s that arrive before their matching `Plan` are held in `pending_safe_zone_for_plan` (without disturbing the current phase or prematurely calling `NavigateToPose`) and dispatched once the matching `Plan` arrives. When `~/plan` has no publishers (direct `SafeZone`-only mode), `SafeZone`s proceed directly with monotonic version enforcement.
- **Monotonicity**: Within the same `plan_id`, `safe_zone_version` must strictly increase; within the same `destination_session`, `plan_version` must strictly increase.

## InnerNavigationServices Workflow Diagrams

This document describes the two one-shot Crossflow workflows in `InnerNavigationServices`: `dispatch_target` (goal dispatch with `opennav_docking` and `NavigateToPose` branches) and `cancel_agent` (external cancellation). Active ROS 2 goal handles are tracked generically via the `NavActionStrategy` trait (`GoalClient<A>`).

### `dispatch_target` Workflow Diagram

```mermaid
graph TD
    Start(["scope.start (InnerNavigationTarget)"]) --> Prepare[preempt_and_prepare_goal]

    Prepare -->|None| Dispose([dispose_on_none])
    Prepare -->|Some| ForkDock{fork_result}

    ForkDock -->|Ok: Dock| ExecDock[execute_dock_robot]
    ForkDock -->|Err| ForkUndock{fork_result}

    ForkUndock -->|Ok: Undock| ExecUndock[execute_undock_robot]
    ForkUndock -->|Err: Navigate| ExecNav[execute_navigate_to_pose]

    ExecDock --> Reconcile[reconcile_goal_outcome]
    ExecUndock --> Reconcile
    ExecNav --> Reconcile

    Reconcile --> Terminate([scope.terminate])
```

### `cancel_agent` Workflow Diagram

```mermaid
graph TD
    CancelStart(["scope.start (Entity)"]) --> PrepCancel[prepare_external_cancellation]
    PrepCancel -->|None| CancelDispose([dispose_on_none])
    PrepCancel -->|Some| ExecCancel[execute_external_cancellation]
    ExecCancel --> FinishCancel[finish_external_cancellation]
    FinishCancel --> CancelTerminate([scope.terminate])
```

### Node Descriptions

- **`preempt_and_prepare_goal`**: Blocking service that checks whether the incoming `InnerNavigationTarget` supersedes the active goal (newer `SafeZoneId` or action upgrade on the same `SafeZoneId`), allocates a monotonic sequence number, captures any prior `NavActionStrategy` handle to cancel when switching action types, and routes into a `Dock`, `Undock`, or `NavigateToPose` payload.
- **`execute_dock_robot`**: Async service that cancels any prior goal if required, sends `DockRobot` to `/<robot>/inner/dock_robot`, registers (or immediately cancels if superseded) the `NavActionStrategy` handle, and returns `GoalOutcomeStatus::{Succeeded, Cancelled, DockingFailed}`.
- **`execute_undock_robot`**: Async service that cancels any prior goal if required, sends `UndockRobot` to `/<robot>/inner/undock_robot`, registers (or cancels if superseded) the handle, and returns `GoalOutcomeStatus::{Succeeded, Cancelled, UndockingFailed}`.
- **`execute_navigate_to_pose`**: Async service that cancels any prior goal if required, sends `NavigateToPose` to `/<robot>/inner/navigate_to_pose`, streams `InnerNavigationFeedback` events back into Bevy, and returns `GoalOutcomeStatus::{Succeeded, Cancelled, Aborted}`.
- **`reconcile_goal_outcome`**: Blocking service that ignores outcomes from superseded goals, retries `NavigateToPose` up to `MAX_TARGET_POSE_RETRIES` (3) if target pose/orientation is not yet satisfied, marks target reached in `ProgressTracker` and `AgentNavState::mark_inner_goal_completed` on success, publishes `PlanError` with `CODE_PATH_BLOCKED` on navigation abort, and calls `AgentNavState::fail_session` + releases holds + publishes `PlanError` with `CODE_UNSPECIFIED_ERROR` (without triggering a replan) on docking or undocking failure.
- **`prepare_external_cancellation` / `execute_external_cancellation` / `finish_external_cancellation`**: One-shot workflow triggered on cancellation or preemption that advances `cancelled_up_to_seq`, calls `cancel_all_goals()` for `NavigateToPose` (or cancels the active `NavActionStrategy` handle for `DockRobot` / `UndockRobot`), clears stale active-goal state, and marks `CancellingInnerNavigation.success = true`.


## Try out the demo


### Setup

Do a fresh update & upgrade:
```
sudo apt update && sudo apt upgrade -y
```

Set up a fresh workspace
```
mkdir ~/nav2_traffic_ws/src -p
cd ~/nav2_traffic_ws/src
git clone https://github.com/open-rmf/next_gen_prototype.git
```

Deps
```
# Install Rust (see https://rustup.rs/)
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh

# Install required system packages
sudo apt install -y git libclang-dev python3-pip

# Install colcon plugins for Rust
sudo apt install python3-colcon-cargo
pip3 install --break-system-packages colcon-ros-cargo
```

```
rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -yr
```

Build
```
colcon build --packages-up-to sp_demo_nav2_bringup rmf_nav2_traffic rmf_path_server_demo rmf_path_server_test
```

### Configuration

`nav2_traffic` requires a YAML configuration file passed via `-c` / `--config <path>` listing the Nav2 robot namespaces it manages under `agents:`:

```yaml
agents:
  robot0:
  robot1:
```

A default configuration is installed at `rmf_nav2_traffic/config/config.yaml` and is passed automatically by `demo_nav2.launch.py` and `demo_corridor_nav2.launch.py`. When launching `nav2_traffic` directly, pass `--config /path/to/config.yaml`.

### Run

With the workspace built and sourced, run the following nodes:

Spin up the Nav2 simulation:
```
ros2 launch sp_demo_nav2_bringup cloned_multi_tb3_simulation_launch.py robots:="robot0={x: 0.0, y: 5.0, yaw: 0.0}; robot1={x: 3.0, y: 5.0, yaw: 0.0};"
```

In a separate terminal, run the demo launch file containing the path server, plan executor, destination server, path visualizer and Nav2 traffic nodes:
```
ros2 launch rmf_path_server_demo demo_nav2.launch.py
```

Send action goals to the robots:

```
ros2 action send_goal robot0/navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {
      stamp: {sec: 0, nanosec: 0},
      frame_id: 'map'
    },
    pose: {
      position: {x: 5.0, y: 5.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}"
```

```
ros2 action send_goal robot1/navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {
      stamp: {sec: 0, nanosec: 0},
      frame_id: 'map'
    },
    pose: {
      position: {x: 0.0, y: 3.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}"
```

Alternate navigation goals:

```
ros2 action send_goal robot0/navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {
      stamp: {sec: 0, nanosec: 0},
      frame_id: 'map'
    },
    pose: {
      position: {x: 9.0, y: 3.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}"
```

```
ros2 action send_goal robot1/navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {
      stamp: {sec: 0, nanosec: 0},
      frame_id: 'map'
    },
    pose: {
      position: {x: 9.0, y: 6.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}"
```
