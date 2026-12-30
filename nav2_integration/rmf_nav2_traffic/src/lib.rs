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
use bevy_ros2::RclrsPlugin;
use crossflow::{prelude::*, service::Service, CrossflowPlugin};
use serde::Deserialize;
use std::collections::HashMap;

pub mod agent;
pub use agent::*;

pub mod destination;
pub use destination::*;

pub mod inner_navigation_client;
pub use inner_navigation_client::*;

pub mod navigation_server;
pub use navigation_server::*;

pub mod safe_zone;
pub use safe_zone::*;

pub mod state;
pub use state::*;

#[derive(Deserialize, Debug, Default, Clone)]
pub struct AgentConfigEntry {
    // TODO(@xiyuoh) add configurable agent-specific fields here when we need it
}

#[derive(Deserialize, Debug)]
pub struct AgentConfig {
    pub agents: HashMap<String, Option<AgentConfigEntry>>,
}

#[derive(Resource, Debug, Clone)]
pub struct ConfiguredAgents {
    pub names: Vec<String>,
}

/// Crossflow workflow that deterministically schedules the per-tick Nav2 traffic
/// pipeline in order:
/// 1. `publish_discovery_service`
/// 2. `update_amcl_pose_service`
/// 3. `process_nav_requests_and_cancellations_service`
/// 4. `process_inner_nav_events_service`
/// 5. `process_plans_and_safe_zones_service`
/// 6. `reconcile_navigation_completion_service`
#[derive(Resource, Clone)]
pub struct Nav2TrafficTickWorkflow {
    pub tick: Service<(), ()>,
}

impl Nav2TrafficTickWorkflow {
    pub fn from_app(app: &mut App) -> Self {
        let publish_discovery = app.spawn_service(agent::publish_discovery_service);
        let update_amcl_pose = app.spawn_service(agent::update_amcl_pose_service);
        let process_nav_requests =
            app.spawn_service(navigation_server::process_nav_requests_and_cancellations_service);
        let process_inner_events =
            app.spawn_service(inner_navigation_client::process_inner_nav_events_service);
        let process_safe_zones = app.spawn_service(safe_zone::process_plans_and_safe_zones_service);
        let reconcile_completion =
            app.spawn_service(navigation_server::reconcile_navigation_completion_service);

        let tick = app.world_mut().spawn_io_workflow(|scope, builder| {
            builder
                .chain(scope.start)
                .then(publish_discovery)
                .then(update_amcl_pose)
                .then(process_nav_requests)
                .then(process_inner_events)
                .then(process_safe_zones)
                .then(reconcile_completion)
                .connect(scope.terminate);
        });

        Self { tick }
    }
}

#[derive(Default)]
pub struct Nav2TrafficPlugin {}

impl Plugin for Nav2TrafficPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((CrossflowPlugin::default(), RclrsPlugin::default()))
            .add_plugins((
                DestinationGoalPublisherPlugin::default(),
                SafeZoneSubscriptionPlugin::default(),
                InnerNavigationClientPlugin::default(),
                NavigationServerPlugin::default(),
                Nav2AgentPlugin::default(),
            ))
            .add_systems(Startup, spawn_configured_agents)
            .add_systems(Update, drive_nav2_traffic_workflow);

        let tick_workflow = Nav2TrafficTickWorkflow::from_app(app);
        app.insert_resource(tick_workflow);
    }
}

fn drive_nav2_traffic_workflow(mut commands: Commands, workflow: Res<Nav2TrafficTickWorkflow>) {
    let _ = commands.request((), workflow.tick).detach();
}

fn spawn_configured_agents(mut commands: Commands, configured_agents: Res<ConfiguredAgents>) {
    for name in &configured_agents.names {
        info!("Spawning configured agent: {}", name);
        commands.spawn(Nav2Agent::new(name.clone()));
    }
}
