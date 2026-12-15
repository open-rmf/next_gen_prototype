use crate::{
    inner_navigation_client::InnerNavigationClient,
    navigation_server::{AgentPose, CurrentNavigationRequest},
    safe_zone::{
        build_progress_status, CurrentSafeZone, LatestProgress, ProgressPublisher, ProgressTracker,
        SafeZoneSystems,
    },
};
use bevy::prelude::*;
use bevy_ros2::{RclrsNode, RosPublisher, RosSubscription};
use mapf::negotiation::scenario::Agent;
use ros_env::{
    geometry_msgs::msg::{PoseStamped, PoseWithCovarianceStamped, TwistWithCovariance},
    nav_msgs::msg::Odometry,
    rmf_prototype_msgs::msg::{Participant, ParticipantList, Progress, SafeZoneId},
};
use std::sync::Arc;

#[derive(Component, Clone, Debug)]
pub struct Nav2Agent {
    pub agent: Agent,
    pub id: i32,
    pub name: String,
    pub localized: bool,
    pub last_safe_zone_id: Option<SafeZoneId>,
}

impl Nav2Agent {
    pub fn new(name: String) -> Self {
        // TODO(@xiyuoh) review this - danger of duplicate IDs
        // Maybe have an accumulator mapping id to agent name as a resource
        let id = name
            .chars()
            .last()
            .and_then(|id| id.to_digit(10))
            .unwrap_or(0) as i32;

        Self {
            agent: Agent {
                start: [0, 0],
                yaw: 0.0,
                goal: [10, 10],
                radius: 0.5,
                speed: 1.0,
                spin: 1.0,
            },
            id,
            name,
            localized: false,
            last_safe_zone_id: None,
        }
    }
}

#[derive(Component)]
pub struct AmclPose(pub PoseWithCovarianceStamped);

impl AmclPose {
    pub fn xy_yaw(&self) -> (f32, f32, f32) {
        let pos = &self.0.pose.pose.position;
        let q = &self.0.pose.pose.orientation;
        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let yaw = siny_cosp.atan2(cosy_cosp) as f32;
        (pos.x as f32, pos.y as f32, yaw)
    }
}

#[derive(Component)]
pub struct AmclPoseSubscription {
    pub subscriber: Arc<RosSubscription<PoseWithCovarianceStamped>>,
}

#[derive(Component)]
pub struct OdomPublisher {
    pub publisher: Arc<RosPublisher<Odometry>>,
}

#[derive(Resource)]
pub struct DiscoveryPublisher {
    pub publisher: Arc<RosPublisher<ParticipantList>>,
    pub plan_publisher: Arc<RosPublisher<ParticipantList>>,
}

impl FromWorld for DiscoveryPublisher {
    fn from_world(world: &mut World) -> Self {
        let node = world.resource::<RclrsNode>();
        let publisher = Arc::new(RosPublisher::<ParticipantList>::new_transient_local(
            &node,
            "/destination/discovery".to_string(),
        ));
        let plan_publisher = Arc::new(RosPublisher::<ParticipantList>::new_transient_local(
            &node,
            "/plan/discovery".to_string(),
        ));
        Self {
            publisher,
            plan_publisher,
        }
    }
}

#[derive(Default)]
pub struct Nav2AgentPlugin {}

impl Plugin for Nav2AgentPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DiscoveryPublisher>()
            .add_systems(
                PreUpdate,
                (publish_discovery, update_amcl_pose.before(SafeZoneSystems)),
            )
            .add_observer(create_amcl_pose_subscriber);
    }
}

fn create_amcl_pose_subscriber(
    trigger: Trigger<OnAdd, Nav2Agent>,
    mut commands: Commands,
    agents: Query<&Nav2Agent>,
    node: Res<RclrsNode>,
) {
    let e = trigger.target();
    let Ok(agent_name) = agents.get(e).map(|agent| agent.name.clone()) else {
        return;
    };
    let pose_topic = agent_name.clone() + "/inner/amcl_pose";
    let pose_subscriber = Arc::new(RosSubscription::<PoseWithCovarianceStamped>::new(
        &node,
        pose_topic.clone(),
    ));
    let odom_topic = agent_name.clone() + "/odom";
    let odom_publisher = Arc::new(RosPublisher::<Odometry>::new(&node, odom_topic));

    commands.entity(e).insert((
        AmclPoseSubscription {
            subscriber: Arc::clone(&pose_subscriber),
        },
        OdomPublisher {
            publisher: Arc::clone(&odom_publisher),
        },
        AmclPose(PoseWithCovarianceStamped::default()),
    ));
}

fn update_amcl_pose(
    mut commands: Commands,
    mut agents: Query<(
        Entity,
        &mut Nav2Agent,
        &mut AmclPose,
        &AmclPoseSubscription,
        &OdomPublisher,
        Option<&ProgressPublisher>,
        Option<&mut LatestProgress>,
        Option<&mut ProgressTracker>,
        Option<&CurrentSafeZone>,
        Option<&CurrentNavigationRequest>,
        Option<&InnerNavigationClient>,
    )>,
) {
    for (
        entity,
        mut agent,
        mut amcl_pose,
        amcl_pose_sub,
        odom_pub,
        progress_pub,
        mut latest_progress,
        mut progress_tracker,
        current_safe_zone,
        current_nav_req,
        inner_nav_client,
    ) in agents.iter_mut()
    {
        let mut has_new_pose = false;
        if let Some(amcl_pose_msg) = amcl_pose_sub.subscriber.take_data() {
            amcl_pose.0 = amcl_pose_msg;
            agent.localized = true;
            has_new_pose = true;
        }
        if !agent.localized {
            continue;
        }

        let pose = PoseStamped {
            header: amcl_pose.0.header.clone(),
            pose: amcl_pose.0.pose.pose.clone(),
        };
        commands.entity(entity).insert(AgentPose(pose.clone()));

        let mut odom = Odometry::default();
        odom.header = amcl_pose.0.header.clone();
        odom.child_frame_id = "odom".to_string();
        odom.pose = amcl_pose.0.pose.clone();
        odom.twist = TwistWithCovariance::default();
        let _ = odom_pub.publisher.publish(odom);

        let prev_published = latest_progress.as_ref().and_then(|lp| lp.0.clone());
        let current_pose = Some(amcl_pose.xy_yaw());
        let computed_prog = match (progress_tracker.as_deref_mut(), prev_published.as_ref()) {
            (Some(tracker), prev)
                if tracker.plan_id.is_some()
                    && (has_new_pose || tracker.has_pending_plan_recompute()) =>
            {
                Some(tracker.compute_progress(current_pose, prev))
            }
            (_, prev) => prev.cloned(),
        };

        if let Some(progress_pub) = progress_pub {
            let pose = PoseStamped {
                header: amcl_pose.0.header.clone(),
                pose: amcl_pose.0.pose.pose.clone(),
            };
            let is_navigating =
                current_nav_req.is_some() || inner_nav_client.is_some_and(|c| c.has_active_goal());
            let mode = progress_tracker
                .as_ref()
                .map(|t| t.execution_mode(is_navigating))
                .unwrap_or(if is_navigating {
                    Progress::MODE_NAVIGATING
                } else {
                    Progress::MODE_IDLE
                });
            let sz_id = current_safe_zone.and_then(|csz| csz.0.as_ref().map(|sz| &sz.id));
            let progress_msg = build_progress_status(pose, mode, computed_prog.as_ref(), sz_id);
            if has_new_pose || prev_published.as_ref() != Some(&progress_msg) {
                let _ = progress_pub.publisher.publish(progress_msg.clone());
                if let Some(latest_prog) = latest_progress.as_deref_mut() {
                    latest_prog.0 = Some(progress_msg);
                }
            }
        } else if let (Some(latest_prog), Some(prog)) =
            (latest_progress.as_deref_mut(), computed_prog)
        {
            latest_prog.0 = Some(prog);
        }
    }
}

fn publish_discovery(
    added: Query<(), Added<Nav2Agent>>,
    publisher: Res<DiscoveryPublisher>,
    agents: Query<&Nav2Agent>,
) {
    if added.is_empty() {
        return;
    }
    let mut msg = ParticipantList::default();
    for agent in agents.iter() {
        msg.participants.push(Participant {
            name: agent.name.clone(),
            components: vec![],
        });
    }
    let _ = publisher.publisher.publish(msg.clone());
    let _ = publisher.plan_publisher.publish(msg);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn amcl_pose_xy_yaw_extracts_position_and_yaw_from_quaternion() {
        let mut msg = PoseWithCovarianceStamped::default();
        msg.pose.pose.position.x = 3.5;
        msg.pose.pose.position.y = -1.25;
        let half_yaw = std::f64::consts::FRAC_PI_4; // yaw = PI/2
        msg.pose.pose.orientation.z = half_yaw.sin();
        msg.pose.pose.orientation.w = half_yaw.cos();

        let (x, y, yaw) = AmclPose(msg).xy_yaw();
        assert!((x - 3.5).abs() < 1e-5);
        assert!((y - (-1.25)).abs() < 1e-5);
        assert!((yaw - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
    }
}
