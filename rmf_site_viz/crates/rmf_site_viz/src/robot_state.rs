/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

use bevy::prelude::*;
use bevy_rich_text3d::*;
use rmf_site_editor::interaction::billboard::Billboard;
use rmf_site_editor::site::SiteAssets;
use rmf_site_format::{Angle, Group, NameInSite, Pending, Pose, Robot, Rotation};
use rmf_site_msgs::rmf_prototype_msgs::msg::{PlanId, Progress};
use roslibrust::rosbridge::ClientHandle;
use std::collections::HashMap;
use std::num::NonZero;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use tokio::sync::mpsc::UnboundedSender;

use super::live_state::{LiveStreamState, LoadSiteStatus};
use super::network_client::{
    run_subscription_loop, spawn_network_task, LiveStreamHandler, VisualizationStreamChannel,
};
use super::planned_paths::LivePathsState;

// TODO: This z-height is currently hardcoded for the robot models used in the demo site.
// If different robots are used later on, we can instead do a dynamic check for
// the height of the models used.
const ROBOT_BILLBOARD_Z_HEIGHT: f32 = 0.4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlanIdKey {
    pub destination_session: [u8; 16],
    pub plan_version: u64,
}

impl PlanIdKey {
    pub fn from_msg(msg: &PlanId) -> Self {
        Self {
            destination_session: msg.destination_session.uuid,
            plan_version: msg.plan_version,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.destination_session == [0u8; 16] && self.plan_version == 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiveRobotPose {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone)]
pub struct LiveEventProgress {
    pub name: String,
    pub pose: Option<LiveRobotPose>,
    pub mode: u8,
    pub reached_waypoint: usize,
    pub target_waypoint: usize,
    pub progress: f32,
    pub plan_id: PlanIdKey,
}

fn extract_pose(msg: &Progress) -> Option<LiveRobotPose> {
    let pos = &msg.pose.pose.position;
    let q = &msg.pose.pose.orientation;

    if !pos.x.is_finite()
        || !pos.y.is_finite()
        || !pos.z.is_finite()
        || !q.x.is_finite()
        || !q.y.is_finite()
        || !q.z.is_finite()
        || !q.w.is_finite()
    {
        return None;
    }

    let is_zero_pose = pos.x == 0.0 && pos.y == 0.0 && pos.z == 0.0;
    if msg.pose.header.frame_id.is_empty() && is_zero_pose {
        return None;
    }

    let siny_cosp: f64 = 2.0 * (q.w * q.z + q.x * q.y);
    let cosy_cosp: f64 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    let yaw = siny_cosp.atan2(cosy_cosp) as f32;

    Some(LiveRobotPose {
        x: pos.x as f32,
        y: pos.y as f32,
        z: pos.z as f32,
        yaw,
    })
}

impl LiveStreamHandler for LiveEventProgress {
    fn spawn_stream(
        robot_name: String,
        client: ClientHandle,
        sender: UnboundedSender<Self>,
        connection_requested: Arc<AtomicBool>,
        connection_active: Arc<AtomicBool>,
    ) {
        let topic_name = format!("/{}/plan/progress", robot_name);

        let task = async move {
            match client
                .subscribe_transient_local::<Progress>(&topic_name)
                .await
            {
                Ok(prog_sub) => {
                    run_subscription_loop(
                        prog_sub,
                        sender,
                        connection_requested,
                        connection_active,
                        |prog_msg| LiveEventProgress {
                            name: robot_name.clone(),
                            pose: extract_pose(&prog_msg),
                            mode: prog_msg.mode,
                            reached_waypoint: prog_msg.reached_waypoint as usize,
                            target_waypoint: prog_msg.target_waypoint as usize,
                            progress: prog_msg.progress,
                            plan_id: PlanIdKey::from_msg(&prog_msg.plan_id),
                        },
                    )
                    .await;
                }
                Err(err) => {
                    warn!("Failed to subscribe to {}: {}", topic_name, err);
                }
            }
        };
        spawn_network_task(task);
    }

    fn cleanup(world: &mut World) {
        if world
            .get_resource::<LiveRobotsState>()
            .is_none_or(|m| m.entities.is_empty() && m.modes.is_empty())
        {
            return;
        }
        let _ = world.run_system_cached(
            |mut commands: Commands,
             mut robot_map: ResMut<LiveRobotsState>,
             live_robots: Query<Entity, With<LiveRobotMarker>>,
             billboards: Query<Entity, With<LiveRobotBillboard>>| {
                robot_map.entities.clear();
                robot_map.modes.clear();
                for entity in live_robots.iter() {
                    commands.entity(entity).remove::<LiveRobotMarker>();
                }
                for billboard_entity in billboards.iter() {
                    commands.entity(billboard_entity).despawn();
                }
            },
        );
    }
}

#[derive(Component)]
pub struct LiveRobotMarker;

#[derive(Component)]
pub struct LiveRobotBillboard;

#[derive(Default, Resource)]
pub struct LiveRobotsState {
    pub entities: HashMap<String, Entity>,
    pub modes: HashMap<String, u8>,
}

impl LiveRobotsState {
    pub fn contains(&self, name: &str) -> bool {
        self.entities.contains_key(name)
    }

    pub fn entity(&self, name: &str) -> Option<Entity> {
        self.entities.get(name).copied()
    }

    pub fn mode(&self, name: &str) -> Option<u8> {
        self.modes.get(name).copied()
    }

    fn set_mode(&mut self, name: &str, mode: u8) {
        if let Some(existing) = self.modes.get_mut(name) {
            *existing = mode;
        } else {
            self.modes.insert(name.to_string(), mode);
        }
    }
}

type UntrackedRobotFilter = (
    With<Robot>,
    Without<Group>,
    Without<Pending>,
    Without<LiveRobotMarker>,
);

fn find_or_bind_robot(
    robot_name: &str,
    robot_map: &mut LiveRobotsState,
    untracked: &Query<(Entity, &NameInSite), UntrackedRobotFilter>,
    commands: &mut Commands,
    site_assets: &SiteAssets,
) -> Option<Entity> {
    if let Some(entity) = robot_map.entity(robot_name) {
        return Some(entity);
    }

    for (entity, name_in_site) in untracked.iter() {
        if name_in_site.0 == robot_name {
            commands.entity(entity).insert(LiveRobotMarker);
            robot_map.entities.insert(robot_name.to_string(), entity);
            add_robot_status_billboard(commands, site_assets, entity, robot_name);
            info!("Found existing robot: {}", robot_name);
            return Some(entity);
        }
    }
    None
}

pub fn update_live_progress(
    state: Res<LiveStreamState>,
    mut channel: ResMut<VisualizationStreamChannel<LiveEventProgress>>,
    mut commands: Commands,
    mut robot_map: ResMut<LiveRobotsState>,
    mut path_state: ResMut<LivePathsState>,
    untracked: Query<(Entity, &NameInSite), UntrackedRobotFilter>,
    mut poses: Query<&mut Pose>,
    site_assets: Res<SiteAssets>,
) {
    while let Ok(event) = channel.receiver.try_recv() {
        robot_map.set_mode(&event.name, event.mode);

        let robot = find_or_bind_robot(
            &event.name,
            &mut robot_map,
            &untracked,
            &mut commands,
            &site_assets,
        );

        if let Some(entity) = robot {
            if let (Some(live_pose), Ok(mut pose)) = (event.pose, poses.get_mut(entity)) {
                pose.trans = [live_pose.x, live_pose.y, live_pose.z];
                pose.rot = Rotation::Yaw(Angle::Rad(live_pose.yaw).match_variant(pose.rot.yaw()));
            }
        } else if state.site_loaded && state.load_site_status == LoadSiteStatus::None {
            warn!("No matching NameInSite found for: {}", event.name);
        }

        path_state.apply_progress(&event);
    }
}

fn add_robot_status_billboard(
    commands: &mut Commands,
    site_assets: &SiteAssets,
    robot_entity: Entity,
    robot_name: &str,
) {
    let billboard_pivot = commands
        .spawn((
            Transform::from_xyz(0.0, 0.0, ROBOT_BILLBOARD_Z_HEIGHT),
            Visibility::Inherited,
            LiveRobotBillboard,
        ))
        .id();

    let text_billboard_entity = commands
        .spawn((
            Text3d::new(robot_name),
            Text3dStyling {
                size: 250.,
                weight: Weight(900),
                stroke: NonZero::new(15),
                color: Srgba::BLACK,
                stroke_color: Srgba::WHITE,
                world_scale: Some(Vec2::splat(0.1)),
                layer_offset: 0.001,
                align: TextAlign::Center,
                anchor: TextAnchor::CENTER,
                ..Default::default()
            },
            Mesh3d::default(),
            MeshMaterial3d(site_assets.text3d_material.clone()),
            Billboard {
                offset: Vec3::ZERO,
                hover_enabled: false,
            },
        ))
        .id();

    commands
        .entity(billboard_pivot)
        .add_child(text_billboard_entity);
    commands.entity(robot_entity).add_child(billboard_pivot);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extract_pose_skips_unlocalized_default_progress() {
        let msg = Progress::default();
        assert_eq!(extract_pose(&msg), None);
    }

    #[test]
    fn extract_pose_accepts_origin_when_frame_id_is_present() {
        let mut msg = Progress::default();
        msg.pose.header.frame_id = "map".to_string();
        let pose = extract_pose(&msg).expect("origin pose in map frame should be extracted");
        assert_eq!(pose.x, 0.0);
        assert_eq!(pose.y, 0.0);
        assert_eq!(pose.z, 0.0);
        assert_eq!(pose.yaw, 0.0);
    }

    #[test]
    fn extract_pose_accepts_non_zero_position_with_empty_frame_id() {
        let mut msg = Progress::default();
        msg.pose.pose.position.x = 3.0;
        let pose = extract_pose(&msg).expect("non-zero pose should be extracted");
        assert_eq!(pose.x, 3.0);
    }

    #[test]
    fn extract_pose_computes_yaw_from_quaternion() {
        let mut msg = Progress::default();
        msg.pose.header.frame_id = "map".to_string();
        msg.pose.pose.position.x = 1.5;
        msg.pose.pose.position.y = -2.25;
        msg.pose.pose.position.z = 0.1;
        // 90 degrees about +Z
        let half = std::f64::consts::FRAC_PI_4;
        msg.pose.pose.orientation.z = half.sin();
        msg.pose.pose.orientation.w = half.cos();

        let pose = extract_pose(&msg).expect("localized pose should be extracted");
        assert!((pose.x - 1.5).abs() < 1e-6);
        assert!((pose.y - (-2.25)).abs() < 1e-6);
        assert!((pose.z - 0.1).abs() < 1e-6);
        assert!((pose.yaw - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
    }

    #[test]
    fn extract_pose_rejects_non_finite_values() {
        let mut nan_pos = Progress::default();
        nan_pos.pose.header.frame_id = "map".to_string();
        nan_pos.pose.pose.position.x = f64::NAN;
        assert_eq!(extract_pose(&nan_pos), None);

        let mut inf_quat = Progress::default();
        inf_quat.pose.header.frame_id = "map".to_string();
        inf_quat.pose.pose.orientation.w = f64::INFINITY;
        assert_eq!(extract_pose(&inf_quat), None);
    }
}
