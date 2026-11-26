use crate::{
    agent::AmclPose,
    inner_navigation_client::{InnerNavigationClient, InnerNavigationTarget},
    Nav2Agent,
};
use bevy::prelude::*;
use bevy_ros2::{RclrsNode, RosPublisher, RosSubscription};
use ros_env::{
    nav2_msgs::msg::Costmap,
    rmf_prototype_msgs::msg::{Plan, PlanError, Progress, Region, SafeZone},
};
use std::sync::Arc;

#[derive(Component)]
pub struct SafeZoneSubscription {
    pub subscriber: Arc<RosSubscription<SafeZone>>,
}

#[derive(Component)]
pub struct PlanSubscription {
    pub subscriber: Arc<RosSubscription<Plan>>,
}

#[derive(Component, Debug, Clone, Default, Deref)]
pub struct CurrentPlan(pub Option<Plan>);

impl CurrentPlan {
    pub fn update(&mut self, value: Plan) {
        self.0 = Some(value);
    }

    pub fn clear(&mut self) {
        self.0 = None;
    }
}

#[derive(Component)]
pub struct CostmapPublisher {
    pub publisher: Arc<RosPublisher<Costmap>>,
}

#[derive(Component)]
pub struct ProgressPublisher {
    pub publisher: Arc<RosPublisher<Progress>>,
}

#[derive(Component)]
pub struct PlanErrorPublisher {
    pub publisher: Arc<RosPublisher<PlanError>>,
}

#[derive(Component, Debug, Clone, Default, Deref)]
pub struct CurrentSafeZone(pub Option<SafeZone>);

impl CurrentSafeZone {
    pub fn update(&mut self, value: SafeZone) {
        self.0 = Some(value);
    }

    pub fn clear(&mut self) {
        self.0 = None;
    }

    pub fn matches(&self, other: &SafeZone) -> bool {
        self.0.as_ref().is_some_and(|sz| sz.id == other.id)
    }

    pub fn should_update_target(&self, other: &SafeZone) -> bool {
        let Some(current) = self.0.as_ref() else {
            return true;
        };

        // Resend an unchanged target when it belongs to a new plan.
        if current.id.plan_id != other.id.plan_id {
            return true;
        }

        // Resend when targeting a new waypoint in the plan.
        if !other.target_waypoint.is_empty() && current.target_waypoint != other.target_waypoint {
            return true;
        }

        // Resend if target orientation has significantly changed.
        if let (Some(cur_yaw), Some(other_yaw)) =
            (Self::get_orientation(current), Self::get_orientation(other))
        {
            let diff = (cur_yaw - other_yaw).abs();
            let norm_diff = diff.min(std::f32::consts::TAU - diff);
            if norm_diff > 0.05 {
                return true;
            }
        }

        self.distancesq_to_target(other) >= 0.5
    }

    fn get_orientation(safe_zone: &SafeZone) -> Option<f32> {
        safe_zone
            .incremental_target
            .regions
            .first()
            .and_then(|r| r.orientations.first().map(|o| o.orientation_radians))
            .or_else(|| {
                safe_zone
                    .incremental_target
                    .nodes
                    .first()
                    .and_then(|n| n.orientations.first().map(|o| o.orientation_radians))
            })
    }

    pub fn distancesq_to_target(&self, other: &SafeZone) -> f64 {
        let Some(safe_zone) = self.0.as_ref() else {
            return f64::INFINITY;
        };

        let Some((sx, sy)) = Self::get_point(safe_zone) else {
            return f64::INFINITY;
        };

        let Some((dx, dy)) = Self::get_point(other) else {
            return f64::INFINITY;
        };

        (sx - dx).powi(2) + (sy - dy).powi(2)
    }

    fn get_point(safe_zone: &SafeZone) -> Option<(f64, f64)> {
        let Some(region) = safe_zone.incremental_target.regions.first() else {
            return None;
        };
        match region.region.hint {
            Region::HINT_POINT => {
                if region.region.points.len() != 2 {
                    None
                } else {
                    Some((
                        region.region.points[0].into(),
                        region.region.points[1].into(),
                    ))
                }
            }
            Region::HINT_AXIS_ALIGNED_RECTANGLE | Region::HINT_RECTANGLE => {
                if region.region.points.len() >= 4 {
                    Some((
                        ((region.region.points[0] + region.region.points[2]) * 0.5) as f64,
                        ((region.region.points[1] + region.region.points[3]) * 0.5) as f64,
                    ))
                } else {
                    None
                }
            }
            _ => None,
        }
    }
}

#[derive(Default)]
pub struct SafeZoneSubscriptionPlugin {}

impl Plugin for SafeZoneSubscriptionPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(PreUpdate, (update_incremental_target, update_plan))
            .add_observer(create_safe_zone_subscriber)
            .add_observer(create_plan_subscriber)
            .add_observer(create_costmap_publisher)
            .add_observer(create_progress_publisher)
            .add_observer(create_plan_error_publisher);
    }
}

fn create_safe_zone_subscriber(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let topic = agent_name + "/plan/safe_zone";
    let subscription = Arc::new(RosSubscription::<SafeZone>::new(&node, topic.clone()));
    commands.entity(e).insert((
        SafeZoneSubscription {
            subscriber: Arc::clone(&subscription),
        },
        CurrentSafeZone::default(),
    ));
}

fn create_plan_subscriber(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let topic = agent_name + "/plan";
    let subscription = Arc::new(RosSubscription::<Plan>::new(&node, topic.clone()));
    commands.entity(e).insert((
        PlanSubscription {
            subscriber: Arc::clone(&subscription),
        },
        CurrentPlan::default(),
    ));
}

fn create_costmap_publisher(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    // TODO(@xiyuoh) review this topic name
    let topic = agent_name + "/inner/global_costmap/plan/costmap";
    let publisher = Arc::new(RosPublisher::<Costmap>::new(&node, topic));
    commands.entity(e).insert(CostmapPublisher {
        publisher: Arc::clone(&publisher),
    });
}

fn create_progress_publisher(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let topic = agent_name + "/plan/progress";
    let publisher = Arc::new(RosPublisher::<Progress>::new_transient_local(&node, topic));
    commands.entity(e).insert(ProgressPublisher {
        publisher: Arc::clone(&publisher),
    });
}

fn create_plan_error_publisher(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let topic = agent_name + "/plan/error";
    let publisher = Arc::new(RosPublisher::<PlanError>::new(&node, topic));
    commands.entity(e).insert(PlanErrorPublisher {
        publisher: Arc::clone(&publisher),
    });
}

fn update_incremental_target(
    mut nav_target: EventWriter<InnerNavigationTarget>,
    mut subscriptions: Query<(
        Entity,
        &SafeZoneSubscription,
        &CostmapPublisher,
        &ProgressPublisher,
        &mut CurrentSafeZone,
        &mut InnerNavigationClient,
        Option<&CurrentPlan>,
        Option<&AmclPose>,
        &Nav2Agent,
    )>,
) {
    for (
        e,
        safe_zone_sub,
        costmap_pub,
        progress_pub,
        mut current_safe_zone,
        mut inner_client,
        maybe_plan,
        maybe_pose,
        agent,
    ) in subscriptions.iter_mut()
    {
        let Some(safe_zone) = safe_zone_sub.subscriber.data_callback() else {
            continue;
        };
        //if current_safe_zone.matches(&safe_zone) {
        //    continue;
        //}

        // Call updateCosts() before setting new inner nav target
        let Ok(_) = costmap_pub.publisher.publish(safe_zone.costmap.clone()) else {
            error!("Failed to publish costmap for agent [{}]", agent.name);
            continue;
        };

        // Validate safe zone msg
        if !is_valid(&safe_zone) {
            continue;
        }

        let plan_ref = maybe_plan.and_then(|p| p.0.as_ref());
        let Some((target_x, target_y, target_yaw)) = next_target(&safe_zone, plan_ref) else {
            continue;
        };

        // Reset completion status when a new or updated target is received
        let should_update = current_safe_zone.should_update_target(&safe_zone);
        if should_update {
            inner_client.target_reached = false;
        }

        // Publish progress
        let target_wp = safe_zone
            .target_waypoint
            .first()
            .copied()
            .unwrap_or(safe_zone.last_waypoint);

        // Keep reporting target progress once the inner Nav2 goal has succeeded
        let (observed_progress, reached_waypoint) = if inner_client.target_reached {
            (safe_zone.target_progress, target_wp)
        } else {
            let progress = match (plan_ref, maybe_pose) {
                (Some(plan), Some(pose)) => projected_progress(
                    plan,
                    pose.0.pose.pose.position.x as f32,
                    pose.0.pose.pose.position.y as f32,
                    safe_zone.target_progress,
                ),
                _ => safe_zone.last_waypoint as f32,
            };
            (progress, safe_zone.last_waypoint)
        };

        let Ok(_) = progress_pub.publisher.publish(Progress {
            progress: observed_progress,
            reached_waypoint,
            target_waypoint: target_wp,
            reached_keys: vec![],
            plan_id: safe_zone.id.plan_id.clone(),
        }) else {
            error!("Failed to publish progress for agent [{}]", agent.name);
            continue;
        };

        if !should_update {
            continue;
        }
        debug!(
            "[{:?}] Updating SafeZone to target: ({:.2}, {:.2}, {:.2})",
            agent.name, target_x, target_y, target_yaw
        );

        *current_safe_zone = CurrentSafeZone(Some(safe_zone.clone()));

        nav_target.write(InnerNavigationTarget::new(
            e,
            safe_zone.id,
            target_x as f64,
            target_y as f64,
            target_yaw as f64,
        ));
    }
}

fn update_plan(
    mut subscriptions: Query<(&PlanSubscription, &mut CurrentPlan, &Nav2Agent)>,
) {
    for (plan_sub, mut current_plan, agent) in subscriptions.iter_mut() {
        let Some(plan) = plan_sub.subscriber.data_callback() else {
            continue;
        };
        let is_new = match current_plan.0.as_ref() {
            Some(current) => current.plan_id != plan.plan_id,
            None => true,
        };
        if is_new {
            debug!(
                "[{}] Received new plan version {} with {} waypoints",
                agent.name,
                plan.plan_id.plan_version,
                plan.waypoints.len()
            );
            *current_plan = CurrentPlan(Some(plan));
        }
    }
}

fn projected_progress(plan: &Plan, x: f32, y: f32, ceiling: f32) -> f32 {
    let clamp = |value: f32| value.clamp(0.0, ceiling.max(0.0));

    match plan.waypoints.len() {
        0 => return 0.0,
        1 => return clamp(plan.waypoints[0].progress),
        _ => {}
    }

    let mut best: Option<(f32, f32)> = None;
    for pair in plan.waypoints.windows(2) {
        let (ax, ay) = (pair[0].position[0], pair[0].position[1]);
        let (bx, by) = (pair[1].position[0], pair[1].position[1]);
        let (dx, dy) = (bx - ax, by - ay);

        let length_squared = dx * dx + dy * dy;
        let t = if length_squared <= f32::EPSILON {
            0.0
        } else {
            (((x - ax) * dx + (y - ay) * dy) / length_squared).clamp(0.0, 1.0)
        };

        let distance_squared = (x - (ax + t * dx)).powi(2) + (y - (ay + t * dy)).powi(2);
        let progress = pair[0].progress + t * (pair[1].progress - pair[0].progress);

        if best.is_none_or(|(best_distance, _)| distance_squared < best_distance) {
            best = Some((distance_squared, progress));
        }
    }

    clamp(best.map(|(_, progress)| progress).unwrap_or(0.0))
}

fn is_valid(safe_zone: &SafeZone) -> bool {
    if safe_zone.target_waypoint.is_empty() {
        error!("Received a SafeZone message with empty target_waypoint");
        return false;
    }
    if safe_zone.incremental_target.regions.is_empty()
        && safe_zone.incremental_target.nodes.is_empty()
    {
        error!("Received a SafeZone message with empty incremental_target");
        return false;
    }

    true
}

fn next_target(safe_zone: &SafeZone, plan: Option<&Plan>) -> Option<(f32, f32, f32)> {
    let constraints = &safe_zone.incremental_target;
    let mut xy: Option<(f32, f32)> = None;
    let mut yaw: Option<f32> = None;

    // 1. Extract position and explicit orientations from regions
    for target_region in constraints.regions.iter() {
        let region = &target_region.region;
        let points = &region.points;

        match region.hint {
            Region::HINT_POINT => {
                if points.len() == 2 {
                    xy = Some((points[0], points[1]));
                }
            }
            Region::HINT_AXIS_ALIGNED_RECTANGLE | Region::HINT_RECTANGLE => {
                if points.len() >= 4 {
                    xy = Some(((points[0] + points[2]) * 0.5, (points[1] + points[3]) * 0.5));
                }
            }
            _ => {
                if points.len() >= 2 {
                    xy = Some((points[0], points[1]));
                }
            }
        }

        for target_ori in target_region.orientations.iter() {
            yaw = Some(target_ori.orientation_radians);
        }
    }

    // 2. Extract explicit orientations from incremental_target.nodes
    for target_node in constraints.nodes.iter() {
        for target_ori in target_node.orientations.iter() {
            yaw = Some(target_ori.orientation_radians);
        }
    }

    // 3. Fallback or override from CurrentPlan for the target waypoint
    let target_wp_idx = safe_zone
        .target_waypoint
        .first()
        .copied()
        .map(|w| w as usize);
    if let (Some(plan), Some(wp_idx)) = (plan, target_wp_idx) {
        if let Some(waypoint) = plan.waypoints.get(wp_idx) {
            if xy.is_none() {
                xy = Some((waypoint.position[0], waypoint.position[1]));
            }

            if yaw.is_none() {
                for node in &waypoint.arrival_constraints.nodes {
                    if let Some(target_ori) = node.orientations.first() {
                        yaw = Some(target_ori.orientation_radians);
                        break;
                    }
                }
            }

            if yaw.is_none() {
                for region in &waypoint.arrival_constraints.regions {
                    if let Some(target_ori) = region.orientations.first() {
                        yaw = Some(target_ori.orientation_radians);
                        break;
                    }
                }
            }

            // Trajectory heading fallback: compute angle from previous waypoint
            if yaw.is_none() && wp_idx > 0 {
                let [curr_x, curr_y] = waypoint.position;
                for prev_wp in plan.waypoints[..wp_idx].iter().rev() {
                    let dx = curr_x - prev_wp.position[0];
                    let dy = curr_y - prev_wp.position[1];
                    if dx.hypot(dy) > 1e-3 {
                        yaw = Some(dy.atan2(dx));
                        break;
                    }
                }
            }
        }
    }

    let final_yaw = yaw.unwrap_or(0.0);
    xy.map(|(x, y)| (x, y, final_yaw))
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_env::rmf_prototype_msgs::msg::TargetRegion;

    fn safe_zone(
        session: u8,
        plan_version: u64,
        safe_zone_version: u64,
        x: f32,
        y: f32,
    ) -> SafeZone {
        let mut safe_zone = SafeZone::default();
        safe_zone.id.plan_id.destination_session.uuid[0] = session;
        safe_zone.id.plan_id.plan_version = plan_version;
        safe_zone.id.safe_zone_version = safe_zone_version;

        let mut target = TargetRegion::default();
        target.region.hint = Region::HINT_POINT;
        target.region.points = vec![x, y];
        safe_zone.incremental_target.regions.push(target);
        safe_zone
    }

    #[test]
    fn first_target_is_sent() {
        let current = CurrentSafeZone::default();
        let next = safe_zone(1, 0, 0, 4.0, 4.0);

        assert!(current.should_update_target(&next));
    }

    #[test]
    fn nearby_target_from_same_plan_is_suppressed() {
        let current = CurrentSafeZone(Some(safe_zone(1, 3, 7, 4.0, 4.0)));
        let next = safe_zone(1, 3, 8, 4.25, 4.0);

        assert!(!current.should_update_target(&next));
    }

    #[test]
    fn moved_target_from_same_plan_is_sent() {
        let current = CurrentSafeZone(Some(safe_zone(1, 3, 7, 4.0, 4.0)));
        let next = safe_zone(1, 3, 8, 5.0, 4.0);

        assert!(current.should_update_target(&next));
    }

    #[test]
    fn same_target_from_new_plan_is_sent() {
        let current = CurrentSafeZone(Some(safe_zone(1, 3, 7, 4.0, 4.0)));
        let next = safe_zone(1, 4, 0, 4.0, 4.0);

        assert!(current.should_update_target(&next));
    }

    #[test]
    fn same_target_from_new_destination_session_is_sent() {
        let current = CurrentSafeZone(Some(safe_zone(1, 3, 7, 4.0, 4.0)));
        let next = safe_zone(2, 3, 0, 4.0, 4.0);

        assert!(current.should_update_target(&next));
    }
}
