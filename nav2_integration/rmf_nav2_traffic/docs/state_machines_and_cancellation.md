# Nav2 and Crossflow State Machines & Cancellation Matrix

This document maps how the coupled state machines in `rmf_nav2_traffic` interact across the outer ROS 2 action server, the unified `AgentNavState` in Bevy's deterministic Crossflow tick workflow, and the single serialized per-agent inner Nav2 actor (`run_inner_nav_actor`), and tracks the bidirectional cancellation test matrix.

## 1. Coupled Architecture

`rmf_nav2_traffic` bridges an external Nav2 client (`/<robot>/navigate_to_pose`) and an internal Nav2 stack (`/<robot>/inner/{navigate_to_pose, dock_robot, undock_robot}`) through RMF planning topics (`/destination/goal`, `/<robot>/plan`, `/<robot>/plan/safe_zone`, `/<robot>/plan/progress`, `/<robot>/plan/error`):

| Layer | Owner / Location | States | Primary Synchronizers |
| :--- | :--- | :--- | :--- |
| **1. Outer Nav2 Action Server** | `nav_to_pose_action` (`navigation_server.rs`) | `Requested` -> `Accepted` -> `Executing` -> `Cancelling` -> `Succeeded` / `Cancelled` / `Rejected` | `feedback_sender` (`NavigationActionUpdate`), `cancel_sender` (`CancelInnerForAgent`), `request_receiver` |
| **2. Unified Agent State (`AgentNavState`)** | `AgentNavState` (`state.rs`) + 6-step `Nav2TrafficTickWorkflow` (`lib.rs`) | `Idle`, `WaitingForSafeZone`, `WaitingForCostmapAck`, `Executing { inner_goal_completed }` | `inactive_sessions` (128-entry FIFO ring), `active_plan_id`, `pending_safe_zone_for_plan`, `CostmapHandshake` |
| **3. Per-Agent Inner Actor** | `run_inner_nav_actor` (`inner_navigation_client.rs`) | `Idle`, `RequestingGoal`, `RunningGoal` (serialized `tokio::select!` loop per robot) | `InnerNavCommand::{Dispatch, Cancel}` in; `InnerNavEvent::{Feedback, Finished { requested_by_us }}` out |

## 2. Joint Lifecycle State Machine

```mermaid
stateDiagram-v2
    [*] --> Idle

    state "Idle (Outer: None, Actor: Idle)" as Idle
    state "WaitingForSafeZone (Outer: Executing, Actor: Idle or Cancelling)" as WaitSZ
    state "WaitingForCostmapAck (Outer: Executing or None, Actor: Idle or Preempting)" as WaitAck
    state "Executing (Outer: Executing or None, Actor: RunningGoal)" as Exec

    Idle --> WaitSZ: Outer goal accepted (publish DestinationGoal)
    Idle --> WaitAck: Direct SafeZone accepted (publish Costmap)

    WaitSZ --> WaitAck: Matching (Plan, SafeZone) accepted (publish Costmap)
    WaitSZ --> Idle: Outer cancel (Cancel + MODE_IDLE)
    WaitSZ --> WaitSZ: New outer goal preempts old (cancel old + Cancel)

    WaitAck --> Exec: costmap_updated ack >= required_seq (Dispatch)
    WaitAck --> WaitAck: Newer SafeZone accepted (re-publish Costmap)
    WaitAck --> Idle: Outer cancel or inactive session (Cancel + MODE_IDLE)
    WaitAck --> WaitSZ: New outer goal preempts old (cancel old + Cancel)

    Exec --> WaitAck: Newer SafeZone or action upgrade (publish Costmap)
    Exec --> Exec: Inner Succeeded (retry if pose unsatisfied else inner_goal_completed = true)
    Exec --> Exec: Inner Aborted on NavigateToPose (publish PlanError CODE_PATH_BLOCKED, await replan)
    Exec --> Idle: reconcile_navigation_completion (Outer Succeeded + MODE_IDLE)
    Exec --> Idle: Outer cancel (Cancel + MODE_IDLE)
    Exec --> Idle: Inner Dock/Undock failed or unsolicited Cancelled (fail_session -> Outer Cancelled + PlanError)
    Exec --> WaitSZ: New outer goal preempts old (cancel old + Cancel)
```

## 3. Bidirectional Cancellation Sequences

### 3.1 Outer-Initiated Cancellation (Client -> `rmf_nav2_traffic` -> Per-Agent Actor -> Inner Nav2)

```mermaid
sequenceDiagram
    participant Client as Outer Nav2 Client
    participant Server as nav_to_pose_action
    participant Tick as Nav2TrafficTickWorkflow
    participant State as AgentNavState
    participant InnerActor as run_inner_nav_actor
    participant Inner as Inner Nav2 Server

    Client->>Server: cancel_goal_async()
    Server->>Server: unless_cancel_requested -> begin_cancelling()
    Server-->>Client: TerminatedGoal (STATUS_CANCELED)
    Server->>Tick: send CancelInnerForAgent on cancel_receiver
    Tick->>State: poll_client_cancellation()
    State->>State: record_inactive_session(session), phase = Idle
    Tick->>Tick: publish MODE_IDLE progress + tracker.clear()
    Tick->>InnerActor: Command Cancel
    InnerActor->>Inner: exact_handle.cancel_and_wait()
    InnerActor-->>Tick: Event Finished (Cancelled, requested_by_us = true)
    Tick->>Tick: Ignored because requested_by_us == true
```

### 3.2 Inner-Initiated Cancellation or Failure (Inner Nav2 -> Per-Agent Actor -> `rmf_nav2_traffic` -> Outer Client)

```mermaid
sequenceDiagram
    participant Inner as Inner Nav2 Server
    participant InnerActor as run_inner_nav_actor
    participant Tick as process_inner_nav_events_service
    participant State as AgentNavState
    participant Server as nav_to_pose_action

    Inner-->>InnerActor: Result (Aborted / DockingFailed / Cancelled)
    InnerActor->>Tick: Event Finished (target, status, requested_by_us = false)
    alt requested_by_us == true or not executing target.safe_zone_id
        Tick->>Tick: Ignore stale or self-requested outcome
    else status == Aborted (NavigateToPose)
        Tick->>Tick: Publish PlanError (CODE_PATH_BLOCKED)
        Note over State,Server: Phase stays Executing and waits for replan SafeZone
    else status == DockingFailed or UndockingFailed or Cancelled
        Tick->>State: fail_session(session) -> phase = Idle
        State->>Server: NavigationActionUpdate Cancelled
        Tick->>Tick: force_release_holds + MODE_IDLE + PlanError (CODE_UNSPECIFIED_ERROR)
    end
```

## 4. Key Architectural Invariants

1. **Zero concurrent inner RPCs per robot**: `run_inner_nav_actor` is the sole owner of a robot's inner Nav2 action clients. No `Arc<Mutex<AgentGoalState>>`, sequence counters (`next_seq`, `cancelled_up_to_seq`), `superseded` flags, `CancellingInnerNavigation` components, or `cancel_all_goals()` calls exist.
2. **Exact-handle cancellation even mid-`request_goal`**: If `InnerNavCommand::Cancel` or a preempting `Dispatch` arrives while `start_goal` is still awaiting Nav2 acceptance, the actor awaits acceptance, cancels that exact handle via `cancel_and_wait().await`, emits `Finished { requested_by_us: true }`, and only then processes the next command.
3. **Synchronous Bevy tick ordering**: Step 3 (`process_nav_requests_and_cancellations_service`) runs before Step 4 (`process_inner_nav_events_service`), Step 5 (`process_plans_and_safe_zones_service`), and Step 6 (`reconcile_navigation_completion_service`), so an outer cancel on the same tick as an inner `Succeeded` always wins deterministically.
4. **Inner `Aborted` without replan**: `GoalOutcomeStatus::Aborted` publishes `PlanError(CODE_PATH_BLOCKED)` and leaves `AgentNavState` in `Executing` waiting for `rmf_path_server` to publish a replan `SafeZone`.

## 5. Bidirectional Cancellation & Exhaustive Test Matrix

### A. Outer-Initiated Cancellations (Outer Client -> `rmf_nav2_traffic` -> Inner Nav2)

| ID | Scenario | Expected Behavior | Coverage |
| :--- | :--- | :--- | :--- |
| **O1** | Outer cancel while in `WaitingForSafeZone` | Phase -> `Idle`; session inactive; late `SafeZone` ignored | `state::tests::client_cancellation_marks_session_inactive_and_ignores_late_safe_zone` |
| **O2** | Outer cancel while in `WaitingForCostmapAck` | Phase -> `Idle`; pending target dropped; costmap ack does not promote | `state::tests::client_cancellation_in_waiting_for_costmap_ack_clears_pending_and_blocks_promotion` |
| **O3** | Outer cancel while in `Executing` (`NavigateToPose`) | Phase -> `Idle`; session inactive; actor cancels exact inner handle | `state::tests::client_cancellation_in_executing_transitions_to_idle_and_marks_session_inactive`, `test_direct_plan_e2e.py` (Part 3) |
| **O4** | Outer cancel while in `Executing` (`DockRobot` / `UndockRobot`) | Phase -> `Idle`; `ProgressTracker` hold cleared; `InnerNavCommand::Cancel` sent | `navigation_server::tests::outer_cancel_during_docking_hold_clears_tracker_and_triggers_cancel` |
| **O5** | Queued-then-cancelled outer request before tick drain | Phase -> `Idle`; `ProgressTracker` cleared; `InnerNavCommand::Cancel` sent | `navigation_server::tests::queued_request_already_cancelled_transitions_to_idle_clears_tracker_and_triggers_cancel` |
| **O6** | Duplicate / repeated cancel or cancel while `Idle` | Idempotent no-op; subsequent sessions unaffected | `state::tests::repeated_or_idle_client_cancellation_is_idempotent` |

### B. Preemption & Session Isolation

| ID | Scenario | Expected Behavior | Coverage |
| :--- | :--- | :--- | :--- |
| **P1** | New outer request preempts `Executing` outer request | Old outer -> `Cancelled`; old session inactive; phase -> `WaitingForSafeZone` | `state::tests::new_outer_request_preempts_executing_request_and_marks_old_session_inactive` |
| **P2** | New outer request preempts `WaitingForSafeZone` or `WaitingForCostmapAck` | Old outer -> `Cancelled`; old session inactive; pending target cleared | `state::tests::new_outer_request_preempts_waiting_for_safe_zone_and_waiting_for_costmap_ack` |
| **P3** | External `SafeZone` (new session) preempts active outer request | Active outer -> `Cancelled`; old session inactive; new `SafeZone` accepted | `state::tests::external_safe_zone_preempts_active_request` |
| **P4** | Trailing `SafeZone` from completed Stage 1 arrives after Stage 2 starts | Ignored; Stage 2 outer request stays active | `state::tests::stale_safe_zone_after_stage1_completion_does_not_cancel_stage2` |
| **P5** | Same-`SafeZoneId` action upgrade (`NavigateToPose` -> `DockRobot`/`UndockRobot`) | Actor cancels exact `NavigateToPose` handle before starting `DockRobot` | `inner_navigation_client::tests::preemption_triggers_on_action_upgrade_for_same_safe_zone`, `inner_navigation_client::tests::actor_distinguishes_unsolicited_inner_cancel_from_our_cancel_and_serializes_dock_switch` |
| **P6** | Multiple outer requests queued in same tick | Earlier requests cancelled and marked inactive; only latest accepted | `navigation_server::tests::multiple_queued_requests_in_same_tick_cancel_earlier_and_accept_latest` |

### C. Inner-Initiated Cancellations & Failures (Inner Nav2 -> `rmf_nav2_traffic` -> Outer Client)

| ID | Scenario | Expected Behavior | Coverage |
| :--- | :--- | :--- | :--- |
| **I1** | Unsolicited inner `Cancelled` on `NavigateToPose` / `DockRobot` / `UndockRobot` | Releases holds, fails session, cancels outer request, transitions to `Idle` | `inner_navigation_client::tests::unsolicited_inner_cancel_on_navigate_dock_and_undock_fails_session_and_releases_holds`, `actor_distinguishes_unsolicited_inner_cancel_from_our_cancel_and_serializes_dock_switch` |
| **I2** | Self-requested `Cancelled` (`requested_by_us == true`) or stale `SafeZoneId` failure | Ignored without double-failing active state | `inner_navigation_client::tests::requested_by_us_cancel_and_stale_safe_zone_outcomes_are_ignored` |
| **I3** | Inner `Aborted` on current `NavigateToPose` | Keeps `Executing` waiting for replan (publishes `PlanError(CODE_PATH_BLOCKED)`) | `inner_navigation_client::tests::current_navigate_abort_keeps_executing_waiting_for_replan` |
| **I4** | Inner `DockingFailed` / `UndockingFailed` | Releases holds, calls `fail_session` -> outer `Cancelled` + `Idle` | `state::tests::fail_session_cancels_active_request_in_all_phases_and_ignores_non_matching`, `inner_navigation_client::tests::docking_and_undocking_failure_releases_holds_and_fails_session` |

### D. Cross-Boundary Races, Gates & Randomized Invariants

| ID | Scenario | Expected Behavior | Coverage |
| :--- | :--- | :--- | :--- |
| **R1** | Cancel + Stage 2 arrive while Stage 1 is still mid-`request_goal` | Actor awaits Stage 1 acceptance, cancels Stage 1's exact handle, then starts Stage 2 cleanly | `inner_navigation_client::tests::actor_cancels_exact_handle_mid_request_before_starting_stage2` |
| **R2** | Outer cancel and inner `Succeeded` arrive on the same tick | Step 3 cancels first; completion step cannot send `Completed` | `navigation_server::tests::outer_cancel_and_inner_succeeded_on_same_tick_cancels_without_completing` |
| **R3** | Session becomes inactive while in `WaitingForCostmapAck` before ack arrives | `try_promote_pending_target` drops pending target and returns to `WaitingForSafeZone` / `Idle` | `state::tests::try_promote_pending_target_drops_target_when_session_becomes_inactive_before_ack` |
| **R4** | Pose-unsatisfied retry loop (`0..3`), exhaustion, and inactive-session skip | Retries up to `MAX_TARGET_POSE_RETRIES` (3), accepts at 3, skips retry if inactive | `inner_navigation_client::tests::pose_unsatisfied_retries_until_exhausted_and_skips_when_session_inactive` |
| **R5** | Feedback isolation (`InnerNavEvent::Feedback`) | Drops wrong-session / non-executing feedback; forwards matching session and updates pose | `inner_navigation_client::tests::feedback_event_drops_wrong_safe_zone_and_forwards_matching_session` |
| **R6** | Stale costmap ack, stale completion, abort->replan recovery, FIFO eviction, and completion gates | All guards and recovery transitions hold | `state::tests::stale_costmap_ack_and_stale_inner_completion_are_ignored`, `state::tests::abort_replan_recovery_cycle_completes_outer_request`, `state::tests::inactive_sessions_ring_buffer_evicts_oldest_fifo`, `navigation_server::tests::should_complete_navigation_requires_completion_and_pose_threshold` |
| **R7** | Shrinking `proptest` state-machine fuzzing (128 cases x up to 80 `NavStateOp`s) | Global invariants hold across arbitrary event interleavings with automatic counterexample shrinking, including strict `(Plan, SafeZone)` join | `state::tests::state_machine_invariants_hold_under_randomized_event_sequences` |
| **R8** | E2E `SafeZone`-before-`Plan` hold-and-join (initial plan + replan v2) | No costmap or Nav2 goal forwarded until matching `Plan` arrives; immediately joins and dispatches once `Plan` arrives | `demo_world/test/test_direct_safe_zone.py::test_direct_safe_zone_commands_inner_nav2` |
