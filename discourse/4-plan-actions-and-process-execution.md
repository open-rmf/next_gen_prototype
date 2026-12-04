[Draft for Discourse]

# Plan Actions and Process Execution for the Next Generation

This post proposes the `~/plan/action` component for the Next Generation of Open-RMF, extending the `~/plan` topic family introduced in [Traffic Management Interfaces for the Next Generation](https://discourse.openrobotics.org/t/traffic-management-interfaces-for-the-next-generation/44414), and introduces a `Process` message alongside a decoupled, swappable process execution node with a Crossflow-based reference implementation.

# Quick Summary

* Introduces [`Process.msg`](../rmf_prototype_msgs/msg/Process.msg) with:
  * `string executor_type`: identifies the executor formalism/engine expected to run the process (e.g. `"crossflow"`, `"bt_cpp"`, `"state_machine"`)
  * `string body`: the process definition payload (e.g. Crossflow JSON diagram, structured JSON action, or action identifier)
  * `bool interruptible`: whether the process can be safely interrupted/preempted (currently returns `ActionError.CODE_UNSUPPORTED` in the reference executor)
  * `uint8 on_error`: declares the local failure behavior (`ON_ERROR_CANCEL_TRAJECTORY` or `ON_ERROR_CONTINUE`); higher-level fleet reactions (such as stalling other robots or diverting to parking) can be implemented by external listeners subscribing to `~/plan/action/error` or `~/plan/error`
  * `builtin_interfaces/Duration progress_timeout`: liveness watchdog; if no `ActionProgress` heartbeat is received within this duration (e.g., no matching executor is listening or the executor crashed), the Plan Executor itself emits `ActionError.CODE_PROGRESS_TIMEOUT` and applies `on_error`
* Introduces [`ActionId.msg`](../rmf_prototype_msgs/msg/ActionId.msg) (`plan_id`, `waypoint_id`, `phase`, `action_version`), parallel to `PlanId` and `SafeZoneId`
* Adds three component topics under `~/plan`:
  * `~/plan/action` ([`Action.msg`](../rmf_prototype_msgs/msg/Action.msg)) — published by the Plan Executor to trigger a waypoint's `arrival_action` or `departure_action`
  * `~/plan/action/progress` ([`ActionProgress.msg`](../rmf_prototype_msgs/msg/ActionProgress.msg)) — published by a Process Executor to report running, succeeded, or failed lifecycle status
  * `~/plan/action/error` ([`ActionError.msg`](../rmf_prototype_msgs/msg/ActionError.msg)) — published by a Process Executor with structured error details when an action fails or cannot be executed
* Decouples workflow/process execution from traffic release management (`rmf_plan_executor`), allowing deployments to swap in or run multiple process executors side-by-side
* Supports populating waypoint actions either on `DestinationConstraints` or from the site navigation graph (`site.json`)
* Provides a reference `rmf_process_executor` built on `bevy_ros2` and `crossflow` that can run full Crossflow JSON diagrams and custom registered nodes

# Background & Motivation

In [`Waypoint.msg`](../rmf_prototype_msgs/msg/Waypoint.msg), each waypoint in a robot's plan can specify an `arrival_action` and a `departure_action`—for example, opening a door, calling a lift, coordinating a conveyor transfer, or triggering a workcell handoff.

Previously, traffic execution followed this loop:

```mermaid
flowchart TD
    A[rmf_path_server] -->|~/plan| B[rmf_plan_executor]
    B -->|~/plan/release, ~/plan/safe_zone| C[fleet_adapter]
    C -->|~/plan/progress| B
```

One option for executing waypoint actions would be to extend `Progress.msg` and have the robot's fleet adapter report action status directly. That works when an action is purely local to a single robot, but breaks down when an action orchestrates multiple devices centrally (e.g., synchronizing a robot's roller deck with a stationary conveyor, or coordinating doors and lifts).

Instead, we introduce a dedicated `~/plan/action` component and a separate Process Executor node:

```mermaid
flowchart TD
    A[rmf_path_server] -->|~/plan| B[rmf_plan_executor]
    B -->|~/plan/release, ~/plan/safe_zone| C[fleet_adapter]
    C -->|~/plan/progress| B
    B -->|~/plan/action| D[rmf_process_executor]
    D -->|~/plan/action/progress, ~/plan/action/error| B
```

Separating process execution into its own node provides two main benefits:
1. **Swappable execution formalisms**: Crossflow is used as the default reference executor, but integrators who prefer Behavior Trees, state machines, or proprietary workflow engines are not locked into Crossflow—any node implementing `~/plan/action`, `~/plan/action/progress`, and `~/plan/action/error` can be dropped in, and `Process.executor_type` allows multiple executors to coexist on the same topic.
2. **Debugging and extensibility**: Actions can be inspected, mocked, or extended with custom domain nodes independently of traffic release logic.

# Topic & Message Interface

Following the [interface taxonomy](https://discourse.openrobotics.org/t/taxonomy-of-interfaces-for-the-next-generation/44310), all three topics are per-agent components under `~/plan` and use `RELIABLE` + `TRANSIENT_LOCAL` QoS:

* [`ActionId.msg`](../rmf_prototype_msgs/msg/ActionId.msg):
  * `PlanId plan_id`: Identifies the plan session/version this action belongs to.
  * `uint64 waypoint_id`: Index of the waypoint within the plan.
  * `uint8 phase`: `PHASE_ARRIVAL` (`1`) or `PHASE_DEPARTURE` (`2`).
  * `uint64 action_version`: Starts at `0` and increments if an action at the same waypoint/phase is retried.
* [`Process.msg`](../rmf_prototype_msgs/msg/Process.msg):
  * `string executor_type`: Formalism/engine identifier (e.g. `"crossflow"`). Each process executor only handles actions matching its configured `executor_type`.
  * `string body`: Process definition payload. An empty `body` indicates no process is attached.
  * `bool interruptible`: Whether this process may be safely interrupted or preempted (for example during a replan). Currently unsupported by the reference executor, which publishes `ActionError.CODE_UNSUPPORTED` on `~/plan/action/error` and `ActionProgress.STATUS_FAILED` on `~/plan/action/progress`.
  * `uint8 on_error`: Local failure behavior for the Plan Executor:
    * `ON_ERROR_CANCEL_TRAJECTORY` (`0`, default): Abort the remainder of the current trajectory for this agent and emit `PlanError` on `~/plan/error` so it waits safely for a new `Destination`. Higher-level supervisors can listen to `~/plan/action/error` or `~/plan/error` to stall cooperating robots, divert to parking, or escalate to operators.
    * `ON_ERROR_CONTINUE` (`1`): Record/publish `~/plan/action/error` without publishing `PlanError` on `~/plan/error`, bypass the failed action, and continue executing the rest of the plan (useful for non-critical actions such as telemetry or audio chimes).
  * `builtin_interfaces/Duration progress_timeout`: Maximum duration the Plan Executor will wait without `ActionProgress` feedback before raising `ActionError.CODE_PROGRESS_TIMEOUT` and triggering `on_error`. A zero duration disables the timeout.
* `~/plan/action` — [`Action.msg`](../rmf_prototype_msgs/msg/Action.msg): `ActionId action_id`, `Process process`.
* `~/plan/action/progress` — [`ActionProgress.msg`](../rmf_prototype_msgs/msg/ActionProgress.msg): `ActionId action_id`, `uint8 status` (`STATUS_RUNNING = 1`, `STATUS_SUCCEEDED = 2`, `STATUS_FAILED = 3`). Process executors periodically re-publish `STATUS_RUNNING` as a heartbeat for long-running actions so healthy processes keep resetting `progress_timeout`.
* `~/plan/action/error` — [`ActionError.msg`](../rmf_prototype_msgs/msg/ActionError.msg): `Error error`, `ActionId action_id`, with codes `CODE_UNSUPPORTED = 3001`, `CODE_PARSE_ERROR = 3002`, `CODE_EXECUTION_FAILED = 3003`, and `CODE_PROGRESS_TIMEOUT = 3004`.

Both [`Waypoint.msg`](../rmf_prototype_msgs/msg/Waypoint.msg) and [`DestinationConstraints.msg`](../rmf_prototype_msgs/msg/DestinationConstraints.msg) use `Process` for their `arrival_action` and `departure_action` fields.

# Execution Lifecycle

For each waypoint along a robot's plan, the Plan Executor gates `~/plan/release` in the following order:

1. **Arrival**: Once the robot reaches waypoint `i`, if `arrival_action.body` is non-empty and not yet completed, the Plan Executor holds `~/plan/release` at `i` and publishes `Action(PHASE_ARRIVAL)` immediately—without waiting for `departure_blockers`.
2. **Traffic dependencies**: After `ActionProgress(STATUS_SUCCEEDED)` is received for `PHASE_ARRIVAL` (or if there is no `arrival_action`), the Plan Executor waits until all `departure_blockers` on waypoint `i` are satisfied.
3. **Departure**: If `departure_action.body` is non-empty and not yet completed, the Plan Executor continues holding `~/plan/release` at `i` and publishes `Action(PHASE_DEPARTURE)`.
4. **Release / Completion**: Once `ActionProgress(STATUS_SUCCEEDED)` is received for `PHASE_DEPARTURE`, `~/plan/release` advances past waypoint `i`. On the final waypoint, `departure_action` is still executed before the plan is considered complete (e.g., for cleanup such as closing a door).

When a process fails, the Process Executor publishes structured error details on `~/plan/action/error` and `STATUS_FAILED` on `~/plan/action/progress`. Similarly, if `Process.progress_timeout` is non-zero and no `ActionProgress` feedback arrives within that window (for instance because no executor matches `executor_type` or the process executor crashed), the Plan Executor itself publishes `ActionError.CODE_PROGRESS_TIMEOUT` on `~/plan/action/error`. In both cases, the Plan Executor applies `Process.on_error` (`ON_ERROR_CANCEL_TRAJECTORY` or `ON_ERROR_CONTINUE`). Within the same `destination_session`, completed or failed final-waypoint actions are preserved across replans so actions are not spuriously re-triggered.

# Error Modes and Outcomes

### Error Modes (`ActionError`)

| Code | Trigger | Published By | Topics Emitted |
| --- | --- | --- | --- |
| `CODE_UNSUPPORTED` (`3001`) | Process requests an unsupported feature (e.g. `interruptible == true`) | Process Executor | `~/plan/action/error`, `~/plan/action/progress` (`STATUS_FAILED`) |
| `CODE_PARSE_ERROR` (`3002`) | `process.body` cannot be parsed (e.g. malformed JSON or invalid Crossflow diagram) | Process Executor | `~/plan/action/error`, `~/plan/action/progress` (`STATUS_FAILED`) |
| `CODE_EXECUTION_FAILED` (`3003`) | Process fails during execution | Process Executor | `~/plan/action/error`, `~/plan/action/progress` (`STATUS_FAILED`) |
| `CODE_PROGRESS_TIMEOUT` (`3004`) | `progress_timeout > 0` elapses with no `ActionProgress` feedback — covers both **missing/unmatched executors** (no executor matches `executor_type`) and **stalled/crashed executors** | Plan Executor | `~/plan/action/error` |

*(If `progress_timeout` is zero, the watchdog is disabled: a missing or unmatched executor will leave `~/plan/release` held at the waypoint until an executor responds or a new `Destination` supersedes the plan.)*

### Outcomes by `Process.on_error` Policy

Whenever any of the error modes above occurs, the Plan Executor applies `Process.on_error`:

| Policy | `~/plan/action/error` | `~/plan/error` (`PlanError`) | `~/plan/release` | `rmf_path_server` Replanning |
| --- | --- | --- | --- | --- |
| **`ON_ERROR_CANCEL_TRAJECTORY`** (`0`, default) | Published | **Published** with the active `plan_id` and error details (robot cannot make progress / invalid action) | **Held** at the current waypoint; remaining trajectory is aborted and the action is not re-dispatched | Halts the robot for the current `destination_session` and excludes it from replanning until a new `Destination` arrives |
| **`ON_ERROR_CONTINUE`** (`1`) | Published (for telemetry / supervisor visibility) | **Not published** (trajectory is not cancelled) | **Advances** past the failed action (to `departure_action` if present, or to the next waypoint) | Robot stays active and remains eligible for replanning |

# Populating `arrival_action` and `departure_action`

In the prototype, waypoint actions can be populated in two ways:
1. **Explicitly via `Destination`**: Setting `arrival_action` / `departure_action` (`Process`) on `DestinationConstraints` when dispatching a goal.
2. **Implicitly from the navigation graph**: Defining `arrival_action` / `departure_action` on locations in `site.json` (either as a shorthand string, a Crossflow JSON object, or a structured `{"executor_type", "body", "interruptible", "on_error", "progress_timeout_sec"}` object), which the Plan Server attaches when generating plans through those locations.

# Reference Implementation (`rmf_process_executor`)

The prototype includes `rmf_process_executor`, a `bevy_ros2` + `crossflow` node that discovers active agents and subscribes to each agent's `~/plan/action` topic. It only handles actions whose `process.executor_type` matches its configured `executor_type` (default `"crossflow"`), ignoring actions with an empty or different `executor_type`.

For supported actions (with `interruptible == false`), `process.body` may be:
* A full **Crossflow JSON diagram** (`{"version": "0.1.0", "start": ..., "ops": ...}` or `{"category": "diagram", "diagram": ..., "input": ...}`)
* A structured JSON action object (`{"category": "...", "params": {...}}`)
* Shorthand strings (e.g. `wait:1.5`) or bare action identifiers (e.g. `open_door`)

Users can bring custom domain actions or Crossflow diagram nodes by building a small `bevy_ros2` app and registering services with `ProcessExecutorAppExt::register_process_action` and `register_diagram_node` (see [`conveyor_process_executor.rs`](../path_server/rmf_process_executor/examples/conveyor_process_executor.rs)).

# Open Questions & Feedback Requested

We would appreciate community input on several open design questions:

1. **Error recovery boundaries**: Keeping `Process.on_error` minimal (`ON_ERROR_CANCEL_TRAJECTORY` vs. `ON_ERROR_CONTINUE`) delegates fleet-wide reactions (stalling other robots, parking detours, retries, or operator escalation) to higher-level listeners on `~/plan/action/error` and `~/plan/error`. Does this boundary feel right, or are there local recovery actions (such as automatic retries incrementing `action_version`) that belong inside the Plan Executor?
2. **Interruptible process semantics**: `Process.msg` includes an `interruptible` flag, which currently returns `ActionError.CODE_UNSUPPORTED`. When we implement preemption, should interruption be triggered implicitly by a superseded `plan_id` or via an explicit cancel signal, and how should executors report partial rollback/unwinding?
3. **Default `progress_timeout` and executor discovery**: `Process.progress_timeout` catches missing or crashed executors via `CODE_PROGRESS_TIMEOUT`, but should deployments also have a separate startup/acknowledgment timeout distinct from the running heartbeat timeout, or an explicit executor discovery topic?
4. **Participant discovery**: Should process executors subscribe to `/plan/discovery` or `/destination/discovery` by default?
