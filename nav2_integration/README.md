# Nav2 Integration for Next-Gen RMF

![image](./docs/images/nav2_traffic_demo.gif)

This folder contains the various packages required for Nav2 integration and demonstrates how Next Gen prototype messages and traffic management design is used for multi-robot coordination. The core `rmf_nav2_traffic` plugin manages incoming navigation requests and plans produced by the path server, and publishes action goals to the Nav2 server accordingly. We also incorporate [spatio_temporal_partition_layer](https://github.com/arjo129/spatio_temporal_partitioning) into the `rmf_nav2_traffic` plugin, where safe zone data is used to update the Nav2 costmap and provide partitions to facilitate path-planning.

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
- **`reconcile_goal_outcome`**: Blocking service that ignores outcomes from superseded goals, retries `NavigateToPose` if target pose/orientation is not yet satisfied, marks target reached in `ProgressTracker` on success, publishes `PlanError` with `CODE_PATH_BLOCKED` on navigation abort, and releases holds / cancels the session / publishes `PlanError` with `CODE_UNSPECIFIED_ERROR` (without triggering a replan) on docking or undocking failure.
- **`prepare_external_cancellation` / `execute_external_cancellation` / `finish_external_cancellation`**: One-shot workflow triggered by `CancelInnerForAgent` events that advances `cancelled_up_to_seq`, cancels the active `NavActionStrategy` handle (or falls back to `cancel_all_goals`), clears stale active-goal state, and marks `CancellingInnerNavigation.success = true`.

## NavigationServices Workflow Diagram

This document describes the workflow in `NavigationServices`, implemented using Crossflow.

### Workflow Diagram

```mermaid
graph TD
    Start([scope.start]) --> ForkClone{Fork Clone}
    
    ForkClone --> MonitorClients[Monitor Clients]
    ForkClone --> MonitorFeedback[Monitor Feedback]
    
    MonitorFeedback -- streams --> FeedbackBuffer[(Feedback Buffer)]
    
    MonitorClients -- streams --> BufferAccess[Buffer Access]
    FeedbackBuffer -.-> BufferAccess
    
    BufferAccess --> PublishFeedback[Publish Feedback]
    
    MonitorClients -- output --> Terminate([scope.terminate])
```

### Node Descriptions

- **`monitor_inner_navigation_clients`**: A continuous service that manages incoming navigation requests and responds to orders when the entire navigation is completed.
- **`monitor_inner_navigation_feedback`**: A continuous service that monitors feedback from inner navigation clients.
- **`FeedbackBuffer`**: A buffer that keeps the last 10 `InnerNavigationFeedback` items.
- **`Buffer Access`**: Accesses the `FeedbackBuffer` to retrieve feedback for requests coming from `monitor_inner_navigation_clients`.
- **`publish_navigation_feedback`**: A service that publishes the navigation feedback.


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
