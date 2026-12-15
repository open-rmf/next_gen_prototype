use crate::{
    inner_navigation_client::{CancelInnerForAgent, InnerNavigationAction},
    navigation_server::{NavigationActionUpdate, NavigationRequest},
    safe_zone::{CurrentSafeZone, PendingNavigationTarget},
};
use bevy::prelude::*;
use ros_env::{
    nav2_msgs::action::NavigateToPose_Feedback,
    nav2_msgs::msg::Costmap,
    rmf_prototype_msgs::msg::{PlanId, SafeZone, SafeZoneId},
    unique_identifier_msgs::msg::UUID as RosUuid,
};
use std::collections::VecDeque;
use tokio::sync::mpsc::{UnboundedReceiver, UnboundedSender};

const MAX_INACTIVE_SESSIONS: usize = 128;

/// An active outer `NavigateToPose` action request owned by [`AgentNavState`].
pub struct ActiveNavRequest {
    pub request: NavigationRequest,
    feedback_sender: UnboundedSender<NavigationActionUpdate>,
    cancel_receiver: UnboundedReceiver<CancelInnerForAgent>,
}

impl ActiveNavRequest {
    pub fn new(
        request: NavigationRequest,
        feedback_sender: UnboundedSender<NavigationActionUpdate>,
        cancel_receiver: UnboundedReceiver<CancelInnerForAgent>,
    ) -> Self {
        Self {
            request,
            feedback_sender,
            cancel_receiver,
        }
    }

    pub fn plan_id(&self) -> &PlanId {
        &self.request.plan_id
    }

    pub fn session(&self) -> &RosUuid {
        &self.request.plan_id.destination_session
    }

    pub fn send_feedback(&self, feedback: NavigateToPose_Feedback) {
        let _ = self
            .feedback_sender
            .send(NavigationActionUpdate::Feedback(feedback));
    }

    pub fn complete(&self) {
        let _ = self.feedback_sender.send(NavigationActionUpdate::Completed);
    }

    pub fn cancel(&self) {
        let _ = self.feedback_sender.send(NavigationActionUpdate::Cancelled);
    }

    pub fn try_recv_cancel(&mut self) -> Option<CancelInnerForAgent> {
        self.cancel_receiver.try_recv().ok()
    }
}

/// Costmap sequence handshake state owned by [`AgentNavState`].
#[derive(Debug, Clone, Default)]
pub struct CostmapHandshake {
    pub next_seq: u64,
    pub acked_seq: u64,
    pub last_published_costmap: Option<Costmap>,
}

/// Explicit lifecycle phase for an agent's navigation execution.
pub enum AgentNavPhase {
    /// No active outer `NavigateToPose` request and no active `SafeZone`.
    Idle,
    /// Outer `NavigateToPose` request accepted; waiting for a matching `SafeZone`.
    WaitingForSafeZone { request: ActiveNavRequest },
    /// A `SafeZone` has been received and its costmap published; waiting for the
    /// costmap sequence acknowledgement before dispatching the inner Nav2 goal.
    WaitingForCostmapAck {
        request: Option<ActiveNavRequest>,
        safe_zone: SafeZone,
        pending: PendingNavigationTarget,
    },
    /// An inner Nav2 goal has been dispatched for `safe_zone`.
    Executing {
        request: Option<ActiveNavRequest>,
        safe_zone: SafeZone,
        inner_goal_completed: bool,
    },
}

/// Outcome of evaluating an incoming `SafeZone` against the current [`AgentNavState`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SafeZoneDecision {
    /// The `SafeZone` belongs to an inactive (completed/cancelled/superseded) session
    /// or matches the current `SafeZone` ID; ignore it.
    Ignore,
    /// The `SafeZone` is active and valid. `preempted_request` is true if an active
    /// outer `NavigateToPose` request was cancelled because an external `DestinationGoal`
    /// superseded it.
    Accept { preempted_request: bool },
}

/// Single source of truth for an agent's navigation lifecycle, active outer request,
/// active `SafeZone`, costmap handshake, and finished/cancelled sessions.
#[derive(Component)]
pub struct AgentNavState {
    pub phase: AgentNavPhase,
    pub handshake: CostmapHandshake,
    inactive_sessions: VecDeque<[u8; 16]>,
}

impl Default for AgentNavState {
    fn default() -> Self {
        Self {
            phase: AgentNavPhase::Idle,
            handshake: CostmapHandshake::default(),
            inactive_sessions: VecDeque::with_capacity(MAX_INACTIVE_SESSIONS),
        }
    }
}

impl AgentNavState {
    pub fn record_inactive_session(&mut self, session: &RosUuid) {
        if self.inactive_sessions.contains(&session.uuid) {
            return;
        }
        if self.inactive_sessions.len() >= MAX_INACTIVE_SESSIONS {
            self.inactive_sessions.pop_front();
        }
        self.inactive_sessions.push_back(session.uuid);
    }

    pub fn is_session_inactive(&self, session: &RosUuid) -> bool {
        self.inactive_sessions.contains(&session.uuid)
    }

    pub fn active_request(&self) -> Option<&ActiveNavRequest> {
        match &self.phase {
            AgentNavPhase::Idle => None,
            AgentNavPhase::WaitingForSafeZone { request } => Some(request),
            AgentNavPhase::WaitingForCostmapAck { request, .. }
            | AgentNavPhase::Executing { request, .. } => request.as_ref(),
        }
    }

    pub fn active_request_mut(&mut self) -> Option<&mut ActiveNavRequest> {
        match &mut self.phase {
            AgentNavPhase::Idle => None,
            AgentNavPhase::WaitingForSafeZone { request } => Some(request),
            AgentNavPhase::WaitingForCostmapAck { request, .. }
            | AgentNavPhase::Executing { request, .. } => request.as_mut(),
        }
    }

    pub fn current_safe_zone(&self) -> Option<&SafeZone> {
        match &self.phase {
            AgentNavPhase::Idle | AgentNavPhase::WaitingForSafeZone { .. } => None,
            AgentNavPhase::WaitingForCostmapAck { safe_zone, .. }
            | AgentNavPhase::Executing { safe_zone, .. } => Some(safe_zone),
        }
    }

    pub fn has_active_request(&self) -> bool {
        self.active_request().is_some()
    }

    pub fn matches_safe_zone(&self, other: &SafeZone) -> bool {
        self.current_safe_zone().is_some_and(|sz| sz.id == other.id)
    }

    pub fn should_update_target(&self, other: &SafeZone) -> bool {
        CurrentSafeZone(self.current_safe_zone().cloned()).should_update_target(other)
    }

    /// Accepts a new outer `NavigateToPose` request, cancelling any existing active
    /// request and recording any previous request or `SafeZone` session as inactive.
    ///
    /// Returns `true` if an inner Nav2 goal should be cancelled.
    pub fn accept_new_request(&mut self, new_request: ActiveNavRequest) -> bool {
        let new_session = new_request.session().clone();
        let prev_phase = std::mem::replace(
            &mut self.phase,
            AgentNavPhase::WaitingForSafeZone {
                request: new_request,
            },
        );

        let mut should_cancel_inner = false;
        match prev_phase {
            AgentNavPhase::Idle => {}
            AgentNavPhase::WaitingForSafeZone { request } => {
                if request.session() != &new_session {
                    self.record_inactive_session(request.session());
                }
                request.cancel();
                should_cancel_inner = true;
            }
            AgentNavPhase::WaitingForCostmapAck {
                request, safe_zone, ..
            }
            | AgentNavPhase::Executing {
                request, safe_zone, ..
            } => {
                if let Some(existing) = request {
                    if existing.session() != &new_session {
                        self.record_inactive_session(existing.session());
                    }
                    existing.cancel();
                    should_cancel_inner = true;
                }
                if safe_zone.id.plan_id.destination_session != new_session {
                    self.record_inactive_session(&safe_zone.id.plan_id.destination_session);
                    should_cancel_inner = true;
                }
            }
        }
        should_cancel_inner
    }

    /// Polls the active outer request's cancel channel. If cancellation was requested,
    /// records the active session (and any current `SafeZone` session) as inactive,
    /// transitions to [`AgentNavPhase::Idle`], and returns the cancelled `PlanId`.
    pub fn poll_client_cancellation(&mut self) -> Option<PlanId> {
        let cancelled = self
            .active_request_mut()
            .and_then(|req| req.try_recv_cancel())
            .is_some();
        if !cancelled {
            return None;
        }

        let prev_phase = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
        match prev_phase {
            AgentNavPhase::Idle => None,
            AgentNavPhase::WaitingForSafeZone { request } => {
                let plan_id = request.plan_id().clone();
                self.record_inactive_session(request.session());
                Some(plan_id)
            }
            AgentNavPhase::WaitingForCostmapAck {
                request, safe_zone, ..
            }
            | AgentNavPhase::Executing {
                request, safe_zone, ..
            } => {
                self.record_inactive_session(&safe_zone.id.plan_id.destination_session);
                if let Some(req) = request {
                    let plan_id = req.plan_id().clone();
                    self.record_inactive_session(req.session());
                    Some(plan_id)
                } else {
                    None
                }
            }
        }
    }

    /// Evaluates an incoming `SafeZone` against the current state. If an active outer
    /// request has a different session (and the incoming session is not inactive),
    /// the active request is cancelled and marked inactive (external preemption).
    pub fn evaluate_safe_zone(&mut self, safe_zone: &SafeZone) -> SafeZoneDecision {
        if self.matches_safe_zone(safe_zone) {
            return SafeZoneDecision::Ignore;
        }
        let incoming_session = &safe_zone.id.plan_id.destination_session;
        if self.is_session_inactive(incoming_session) {
            return SafeZoneDecision::Ignore;
        }

        let mut preempted_request = false;
        let should_preempt = self
            .active_request()
            .is_some_and(|req| req.session() != incoming_session);

        if should_preempt {
            let prev_phase = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
            match prev_phase {
                AgentNavPhase::WaitingForSafeZone { request } => {
                    self.record_inactive_session(request.session());
                    request.cancel();
                    preempted_request = true;
                }
                AgentNavPhase::WaitingForCostmapAck {
                    request,
                    safe_zone: old_sz,
                    pending,
                } => {
                    if let Some(req) = request {
                        self.record_inactive_session(req.session());
                        req.cancel();
                        preempted_request = true;
                    }
                    self.phase = AgentNavPhase::WaitingForCostmapAck {
                        request: None,
                        safe_zone: old_sz,
                        pending,
                    };
                }
                AgentNavPhase::Executing {
                    request,
                    safe_zone: old_sz,
                    inner_goal_completed,
                } => {
                    if let Some(req) = request {
                        self.record_inactive_session(req.session());
                        req.cancel();
                        preempted_request = true;
                    }
                    self.phase = AgentNavPhase::Executing {
                        request: None,
                        safe_zone: old_sz,
                        inner_goal_completed,
                    };
                }
                AgentNavPhase::Idle => {}
            }
        }

        SafeZoneDecision::Accept { preempted_request }
    }

    /// Transitions into [`AgentNavPhase::WaitingForCostmapAck`] with the given
    /// `safe_zone` and `pending` target, preserving any active outer request.
    pub fn queue_safe_zone_target(
        &mut self,
        safe_zone: SafeZone,
        pending: PendingNavigationTarget,
    ) {
        let prev_phase = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
        let request = match prev_phase {
            AgentNavPhase::Idle => None,
            AgentNavPhase::WaitingForSafeZone { request } => Some(request),
            AgentNavPhase::WaitingForCostmapAck { request, .. }
            | AgentNavPhase::Executing { request, .. } => request,
        };
        self.phase = AgentNavPhase::WaitingForCostmapAck {
            request,
            safe_zone,
            pending,
        };
    }

    /// Updates the pending costmap if currently waiting for a costmap ack.
    pub fn update_pending_costmap(&mut self, costmap: Costmap) {
        if let AgentNavPhase::WaitingForCostmapAck { pending, .. } = &mut self.phase {
            pending.costmap = costmap;
        }
    }

    /// Promotes a `WaitingForCostmapAck` phase to `Executing` if the required costmap
    /// sequence has been acknowledged, returning the [`PendingNavigationTarget`] to dispatch.
    ///
    /// If the pending session became inactive, clears it and transitions to `Idle`.
    pub fn try_promote_pending_target(&mut self) -> Option<PendingNavigationTarget> {
        let (is_inactive, is_acked) = match &self.phase {
            AgentNavPhase::WaitingForCostmapAck { pending, .. } => (
                self.is_session_inactive(&pending.target.safe_zone_id.plan_id.destination_session),
                self.handshake.acked_seq >= pending.required_seq,
            ),
            _ => return None,
        };

        if is_inactive {
            let prev = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
            if let AgentNavPhase::WaitingForCostmapAck {
                request: Some(req), ..
            } = prev
            {
                self.phase = AgentNavPhase::WaitingForSafeZone { request: req };
            }
            return None;
        }

        if !is_acked {
            return None;
        }

        let prev = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
        if let AgentNavPhase::WaitingForCostmapAck {
            request,
            safe_zone,
            pending,
        } = prev
        {
            self.phase = AgentNavPhase::Executing {
                request,
                safe_zone,
                inner_goal_completed: false,
            };
            Some(pending)
        } else {
            None
        }
    }

    /// Returns a mutable reference to the pending target when still waiting for costmap ack.
    pub fn pending_target_mut(&mut self) -> Option<&mut PendingNavigationTarget> {
        match &mut self.phase {
            AgentNavPhase::WaitingForCostmapAck { pending, .. } => Some(pending),
            _ => None,
        }
    }

    /// Upgrades the action type if a `Plan` arrived after its `SafeZone`.
    /// Returns `Some(&SafeZone)` if the goal was already dispatched and needs re-dispatch.
    pub fn upgrade_action_for_plan(
        &mut self,
        plan_id: &PlanId,
        new_action: InnerNavigationAction,
    ) -> Option<&SafeZone> {
        match &mut self.phase {
            AgentNavPhase::WaitingForCostmapAck { pending, .. }
                if &pending.target.safe_zone_id.plan_id == plan_id =>
            {
                pending.target.action = new_action;
                None
            }
            AgentNavPhase::Executing {
                safe_zone,
                inner_goal_completed,
                ..
            } if &safe_zone.id.plan_id == plan_id => {
                *inner_goal_completed = false;
                Some(safe_zone)
            }
            _ => None,
        }
    }

    /// Marks the currently executing inner goal as completed if `safe_zone_id` matches.
    pub fn mark_inner_goal_completed(&mut self, safe_zone_id: &SafeZoneId) {
        if let AgentNavPhase::Executing {
            safe_zone,
            inner_goal_completed,
            ..
        } = &mut self.phase
        {
            if &safe_zone.id == safe_zone_id {
                *inner_goal_completed = true;
            }
        }
    }

    /// Returns `true` if the active outer request is in `Executing`, its `SafeZone`
    /// belongs to the same `destination_session`, and the inner goal has completed.
    pub fn is_ready_to_complete(&self) -> bool {
        match &self.phase {
            AgentNavPhase::Executing {
                request: Some(req),
                safe_zone,
                inner_goal_completed,
            } => {
                *inner_goal_completed && &safe_zone.id.plan_id.destination_session == req.session()
            }
            _ => false,
        }
    }

    /// Completes the active outer request, records its session as inactive, transitions
    /// to [`AgentNavPhase::Idle`], and returns the completed `SafeZone`.
    pub fn complete_active_request(&mut self) -> Option<SafeZone> {
        let prev = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
        match prev {
            AgentNavPhase::Executing {
                request: Some(req),
                safe_zone,
                ..
            } => {
                self.record_inactive_session(req.session());
                self.record_inactive_session(&safe_zone.id.plan_id.destination_session);
                req.complete();
                Some(safe_zone)
            }
            other => {
                self.phase = other;
                None
            }
        }
    }

    /// Handles a terminal inner-action failure (e.g., docking/undocking failure) for `session`:
    /// cancels the active outer request if its session matches, records the session inactive,
    /// and transitions to [`AgentNavPhase::Idle`].
    pub fn fail_session(&mut self, session: &RosUuid) {
        self.record_inactive_session(session);
        let matches_active = self
            .active_request()
            .is_some_and(|req| req.session() == session)
            || self
                .current_safe_zone()
                .is_some_and(|sz| &sz.id.plan_id.destination_session == session);
        if !matches_active {
            return;
        }
        let prev = std::mem::replace(&mut self.phase, AgentNavPhase::Idle);
        match prev {
            AgentNavPhase::Idle => {}
            AgentNavPhase::WaitingForSafeZone { request } => {
                self.record_inactive_session(request.session());
                request.cancel();
            }
            AgentNavPhase::WaitingForCostmapAck {
                request, safe_zone, ..
            }
            | AgentNavPhase::Executing {
                request, safe_zone, ..
            } => {
                self.record_inactive_session(&safe_zone.id.plan_id.destination_session);
                if let Some(req) = request {
                    self.record_inactive_session(req.session());
                    req.cancel();
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inner_navigation_client::InnerNavigationTarget;
    use crate::safe_zone::seq_to_stamp;
    use ros_env::{
        geometry_msgs::msg::PoseStamped,
        rmf_prototype_msgs::msg::{
            DestinationConstraints, Region, TargetOrientation, TargetRegion,
        },
    };
    use rosidl_runtime_rs::BoundedSequence;
    use std::time::Instant;
    use tokio::sync::mpsc::unbounded_channel;

    fn make_uuid(byte: u8) -> RosUuid {
        RosUuid { uuid: [byte; 16] }
    }

    fn make_safe_zone(session_byte: u8, plan_version: u64, seq: u64, x: f32, y: f32) -> SafeZone {
        SafeZone {
            id: SafeZoneId {
                plan_id: PlanId {
                    destination_session: make_uuid(session_byte),
                    plan_version,
                },
                safe_zone_version: seq,
            },
            target_waypoint: BoundedSequence::from_iter([1]),
            incremental_target: DestinationConstraints {
                regions: vec![TargetRegion {
                    tolerance: 0.5,
                    region: Region {
                        points: vec![x, y],
                        hint: Region::HINT_POINT,
                    },
                    orientations: vec![TargetOrientation {
                        orientation_radians: 0.0,
                        spread_radians: 0.0,
                        tolerance_radians: 0.0,
                    }],
                }],
                nodes: vec![],
                ..Default::default()
            },
            ..Default::default()
        }
    }

    fn make_active_request(
        session_byte: u8,
    ) -> (
        ActiveNavRequest,
        UnboundedReceiver<NavigationActionUpdate>,
        UnboundedSender<CancelInnerForAgent>,
    ) {
        let mut req = NavigationRequest::new(Entity::PLACEHOLDER, PoseStamped::default());
        req.plan_id.destination_session = make_uuid(session_byte);
        let (fb_tx, fb_rx) = unbounded_channel();
        let (cancel_tx, cancel_rx) = unbounded_channel();
        (
            ActiveNavRequest::new(req, fb_tx, cancel_rx),
            fb_rx,
            cancel_tx,
        )
    }

    fn make_pending(sz: &SafeZone, required_seq: u64) -> PendingNavigationTarget {
        let mut cm = Costmap::default();
        cm.header.stamp = seq_to_stamp(required_seq);
        PendingNavigationTarget {
            required_seq,
            target: InnerNavigationTarget::new(Entity::PLACEHOLDER, sz.id.clone(), 1.0, 2.0, 0.0),
            target_xy_yaw: (1.0, 2.0, 0.0),
            costmap: cm,
            last_published: Instant::now(),
        }
    }

    #[test]
    fn stale_safe_zone_after_stage1_completion_does_not_cancel_stage2() {
        let mut state = AgentNavState::default();

        // Stage 1: accept request, receive SafeZone, ack costmap, complete inner goal & request
        let (req1, mut fb1, _cancel1) = make_active_request(1);
        assert!(!state.accept_new_request(req1));

        let sz1 = make_safe_zone(1, 0, 1, 5.0, 5.0);
        assert_eq!(
            state.evaluate_safe_zone(&sz1),
            SafeZoneDecision::Accept {
                preempted_request: false
            }
        );
        state.queue_safe_zone_target(sz1.clone(), make_pending(&sz1, 1));
        state.handshake.acked_seq = 1;
        assert!(state.try_promote_pending_target().is_some());
        assert!(!state.is_ready_to_complete());

        state.mark_inner_goal_completed(&sz1.id);
        assert!(state.is_ready_to_complete());
        assert!(state.complete_active_request().is_some());
        assert!(matches!(
            fb1.try_recv(),
            Ok(NavigationActionUpdate::Completed)
        ));
        assert!(matches!(state.phase, AgentNavPhase::Idle));

        // Stage 2: accept new request immediately
        let (req2, mut fb2, _cancel2) = make_active_request(2);
        assert!(!state.accept_new_request(req2));

        // Trailing Stage 1 SafeZone (even with a newer plan_version/sequence!) arrives
        let stale_sz1 = make_safe_zone(1, 1, 99, 5.0, 5.0);
        assert_eq!(
            state.evaluate_safe_zone(&stale_sz1),
            SafeZoneDecision::Ignore
        );

        // Stage 2 request must still be active and NOT cancelled!
        assert!(state.has_active_request());
        assert_eq!(state.active_request().unwrap().session(), &make_uuid(2));
        assert!(fb2.try_recv().is_err());
    }

    #[test]
    fn external_safe_zone_preempts_active_request() {
        let mut state = AgentNavState::default();
        let (req1, mut fb1, _cancel1) = make_active_request(1);
        state.accept_new_request(req1);

        // Unseen external session 99 arrives
        let external_sz = make_safe_zone(99, 0, 1, 3.0, 4.0);
        assert_eq!(
            state.evaluate_safe_zone(&external_sz),
            SafeZoneDecision::Accept {
                preempted_request: true
            }
        );
        assert!(matches!(
            fb1.try_recv(),
            Ok(NavigationActionUpdate::Cancelled)
        ));
        assert!(!state.has_active_request());
        assert!(state.is_session_inactive(&make_uuid(1)));
    }

    #[test]
    fn new_outer_request_preempts_executing_request_and_marks_old_session_inactive() {
        let mut state = AgentNavState::default();
        let (req1, mut fb1, _cancel1) = make_active_request(1);
        state.accept_new_request(req1);

        let sz1 = make_safe_zone(1, 0, 1, 5.0, 5.0);
        state.queue_safe_zone_target(sz1.clone(), make_pending(&sz1, 1));
        state.handshake.acked_seq = 1;
        state.try_promote_pending_target();

        let (req2, _fb2, _cancel2) = make_active_request(2);
        assert!(state.accept_new_request(req2));
        assert!(matches!(
            fb1.try_recv(),
            Ok(NavigationActionUpdate::Cancelled)
        ));
        assert!(state.is_session_inactive(&make_uuid(1)));
        assert!(matches!(
            state.phase,
            AgentNavPhase::WaitingForSafeZone { .. }
        ));
    }

    #[test]
    fn client_cancellation_marks_session_inactive_and_ignores_late_safe_zone() {
        let mut state = AgentNavState::default();
        let (req1, _fb1, cancel1) = make_active_request(1);
        state.accept_new_request(req1);

        let _ = cancel1.send(CancelInnerForAgent {
            agent: Entity::PLACEHOLDER,
        });
        assert!(state.poll_client_cancellation().is_some());
        assert!(matches!(state.phase, AgentNavPhase::Idle));
        assert!(state.is_session_inactive(&make_uuid(1)));

        let late_sz1 = make_safe_zone(1, 0, 1, 5.0, 5.0);
        assert_eq!(
            state.evaluate_safe_zone(&late_sz1),
            SafeZoneDecision::Ignore
        );
    }

    #[test]
    fn cannot_complete_before_inner_goal_finishes_even_when_at_destination() {
        let mut state = AgentNavState::default();
        let (req1, _fb1, _cancel1) = make_active_request(1);
        state.accept_new_request(req1);
        assert!(!state.is_ready_to_complete());

        let sz1 = make_safe_zone(1, 0, 1, 0.0, 0.0);
        state.queue_safe_zone_target(sz1.clone(), make_pending(&sz1, 1));
        assert!(!state.is_ready_to_complete());

        state.handshake.acked_seq = 1;
        state.try_promote_pending_target();
        // Just dispatched — inner goal hasn't finished yet!
        assert!(!state.is_ready_to_complete());

        // Inner goal completes -> now ready!
        state.mark_inner_goal_completed(&sz1.id);
        assert!(state.is_ready_to_complete());
    }

    #[test]
    fn inactive_sessions_ring_buffer_is_bounded() {
        let mut state = AgentNavState::default();
        for i in 0..(MAX_INACTIVE_SESSIONS + 10) {
            let mut uuid = [0u8; 16];
            uuid[0..8].copy_from_slice(&(i as u64).to_le_bytes());
            state.record_inactive_session(&RosUuid { uuid });
        }
        assert_eq!(state.inactive_sessions.len(), MAX_INACTIVE_SESSIONS);
    }
}
