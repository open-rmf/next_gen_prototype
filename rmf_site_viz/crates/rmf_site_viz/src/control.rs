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

use bevy::ecs::system::{SystemParam, SystemState};
use bevy::prelude::*;
use bevy_egui::egui::{self, Color32};
use rmf_site_egui::{PropertiesTilePlugin, TabGroup, Tile, WidgetSystem};
use rmf_site_format::{Group, NameInSite, Pending, Pose, Robot};
use rmf_site_msgs::rmf_prototype_msgs::msg::Progress;
use std::collections::HashMap;

use rmf_site_editor::{widgets::ShowInReadOnly, AppState};

use super::destination_picking::{DestinationPickingState, RobotDestination};
use super::destinations::LiveDestinationsState;
use super::goal_publishing::DestinationGoalSender;
use super::live_state::{LiveStreamState, LoadSiteStatus};
use super::planned_paths::{LivePathsState, PlannedPathData};
use super::robot_state::LiveRobotsState;

const PENDING_COLOR: Color32 = Color32::from_rgb(250, 255, 94);
const MOVING_COLOR: Color32 = Color32::from_rgb(41, 224, 255);
const ACTION_COLOR: Color32 = Color32::from_rgb(160, 140, 255);
const REACHED_COLOR: Color32 = Color32::from_rgb(69, 255, 94);
const WAITING_COLOR: Color32 = Color32::from_rgb(255, 153, 23);
const ERROR_COLOR: Color32 = Color32::from_rgb(255, 82, 82);
const DESTINATION_MATCH_TOLERANCE_SQ: f32 = 1e-4;

#[derive(Default)]
pub struct RobotPathControlPlugin;

impl Plugin for RobotPathControlPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<RobotPathControlState>()
            .add_systems(
                Update,
                sync_robot_destinations.run_if(in_state(AppState::SiteReadOnly)),
            )
            .add_systems(OnExit(AppState::SiteReadOnly), cleanup_robot_path_control)
            .add_plugins(
                PropertiesTilePlugin::<RobotPathControlWidget>::new("Fleet")
                    .in_group(TabGroup::Top)
                    .insert(ShowInReadOnly::Interactive),
            );
    }
}

fn cleanup_robot_path_control(
    mut control_state: ResMut<RobotPathControlState>,
    mut picking_state: ResMut<DestinationPickingState>,
) {
    if !control_state.is_empty() {
        *control_state = RobotPathControlState::default();
    }
    if !picking_state.is_empty() {
        *picking_state = DestinationPickingState::default();
    }
}

#[derive(Default, Resource)]
struct RobotPathControlState {
    current_destinations: HashMap<String, RobotDestination>,
    sorted_robots: Vec<(Entity, String)>,
}

impl RobotPathControlState {
    fn is_empty(&self) -> bool {
        self.current_destinations.is_empty() && self.sorted_robots.is_empty()
    }
}

fn sync_robot_destinations(
    stream_state: Res<LiveStreamState>,
    mut control_state: ResMut<RobotPathControlState>,
    destination_state: Res<LiveDestinationsState>,
    path_state: Res<LivePathsState>,
) {
    if !stream_state.is_connected() {
        if !control_state.is_empty() {
            *control_state = RobotPathControlState::default();
        }
        return;
    }

    if !path_state.is_changed() && !destination_state.is_changed() {
        return;
    }

    for (robot_name, path_data) in &path_state.0 {
        let Some(final_pos) = path_data.final_waypoint() else {
            continue;
        };
        if destination_state
            .detours
            .get(robot_name)
            .copied()
            .unwrap_or(false)
        {
            continue;
        }

        if let Some(dest) = control_state.current_destinations.get_mut(robot_name) {
            if dest.position.distance_squared(final_pos) > DESTINATION_MATCH_TOLERANCE_SQ {
                dest.location_name = None;
                dest.target_nodes.clear();
            }
            dest.position = final_pos;
        } else {
            control_state.current_destinations.insert(
                robot_name.clone(),
                RobotDestination {
                    position: final_pos,
                    location_name: None,
                    target_nodes: Vec::new(),
                },
            );
        }
    }
}

fn resolve_robot_status(
    mode: Option<u8>,
    path_data: Option<&PlannedPathData>,
    has_current_dest: bool,
    has_selected_dest: bool,
    is_detour: bool,
) -> (&'static str, Color32) {
    let completed_with_goal = path_data.is_some_and(|p| {
        p.is_completed()
            && p.final_waypoint().is_some()
            && (has_current_dest || is_detour)
            && !has_selected_dest
    });

    match mode {
        Some(Progress::MODE_ERROR) => ("Error", ERROR_COLOR),
        Some(Progress::MODE_ACTION) => ("Action", ACTION_COLOR),
        Some(Progress::MODE_WAITING) => ("Waiting", WAITING_COLOR),
        Some(Progress::MODE_NAVIGATING) => {
            if completed_with_goal {
                if is_detour {
                    ("Waiting", WAITING_COLOR)
                } else {
                    ("Reached", REACHED_COLOR)
                }
            } else {
                ("Moving", MOVING_COLOR)
            }
        }
        Some(Progress::MODE_IDLE) | None => {
            if path_data.is_some_and(|p| !p.is_completed()) {
                ("Moving", MOVING_COLOR)
            } else if completed_with_goal {
                if is_detour {
                    ("Waiting", WAITING_COLOR)
                } else {
                    ("Reached", REACHED_COLOR)
                }
            } else {
                ("Pending", PENDING_COLOR)
            }
        }
        Some(_) => ("Pending", PENDING_COLOR),
    }
}

fn format_goal_column(
    selected_dest: Option<&RobotDestination>,
    current_dest: Option<&RobotDestination>,
    path_data: Option<&PlannedPathData>,
    is_detour: bool,
    status_color: Color32,
) -> (String, Color32) {
    match (selected_dest, current_dest) {
        (Some(dest), _) => (dest.display_label(), PENDING_COLOR),
        (None, opt_dest) if is_detour => {
            let detour_pos = path_data
                .and_then(|p| p.final_waypoint())
                .or_else(|| opt_dest.map(|d| d.position))
                .unwrap_or(Vec2::ZERO);
            (
                format!("Detour: ({:.2}, {:.2})", detour_pos.x, detour_pos.y),
                status_color,
            )
        }
        (None, Some(dest)) => (dest.display_label(), status_color),
        (None, None) => ("None".to_string(), Color32::WHITE),
    }
}

#[derive(SystemParam)]
struct RobotPathControlWidget<'w, 's> {
    app_state: Res<'w, State<AppState>>,
    livestream_state: Res<'w, LiveStreamState>,
    control_state: ResMut<'w, RobotPathControlState>,
    picking_state: ResMut<'w, DestinationPickingState>,
    destination_state: ResMut<'w, LiveDestinationsState>,
    goal_sender: Res<'w, DestinationGoalSender>,
    path_state: ResMut<'w, LivePathsState>,
    robot_state: Res<'w, LiveRobotsState>,
    robots: Query<
        'w,
        's,
        (Entity, &'static NameInSite, &'static Pose),
        (With<Robot>, Without<Group>, Without<Pending>),
    >,
}

impl<'w, 's> WidgetSystem<Tile> for RobotPathControlWidget<'w, 's> {
    fn show(_: Tile, ui: &mut egui::Ui, state: &mut SystemState<Self>, world: &mut World) {
        let mut params = state.get_mut(world);
        if *params.app_state.get() != AppState::SiteReadOnly {
            return;
        }
        params.show_widget(ui);
    }
}

impl<'w, 's> RobotPathControlWidget<'w, 's> {
    fn refresh_sorted_robots(&mut self) {
        let current_robot_count = self.robots.iter().count();
        let needs_rebuild = self.control_state.sorted_robots.len() != current_robot_count
            || self
                .control_state
                .sorted_robots
                .iter()
                .any(|(entity, cached_name)| {
                    self.robots.get(*entity).is_err_and(|_| true)
                        || self
                            .robots
                            .get(*entity)
                            .is_ok_and(|(_, name, _)| name.0 != *cached_name)
                });

        if needs_rebuild {
            self.control_state.sorted_robots = self
                .robots
                .iter()
                .map(|(entity, name, _)| (entity, name.0.clone()))
                .collect();
            self.control_state
                .sorted_robots
                .sort_by(|a, b| a.1.cmp(&b.1));
        }
    }

    fn render_robot_row(&mut self, ui: &mut egui::Ui, entity: Entity, robot_name: &str) {
        let Ok((_, _, pose)) = self.robots.get(entity) else {
            return;
        };

        let robot_pos = Vec2::new(pose.trans[0], pose.trans[1]);
        ui.label(robot_name);
        ui.label(format!("({:.2}, {:.2})", robot_pos.x, robot_pos.y));

        let path_data = self.path_state.0.get(robot_name);
        let is_detour = self
            .destination_state
            .detours
            .get(robot_name)
            .copied()
            .unwrap_or(false);
        let selected_dest = self.picking_state.selected_destinations.get(robot_name);
        let current_dest = self.control_state.current_destinations.get(robot_name);

        let (status_text, status_color) = resolve_robot_status(
            self.robot_state.mode(robot_name),
            path_data,
            current_dest.is_some(),
            selected_dest.is_some(),
            is_detour,
        );
        ui.label(egui::RichText::new(status_text).color(status_color));

        let (goal_text, goal_color) = format_goal_column(
            selected_dest,
            current_dest,
            path_data,
            is_detour,
            status_color,
        );
        ui.label(egui::RichText::new(goal_text).color(goal_color));

        let is_routing = self.picking_state.active_routing_robot.as_deref() == Some(robot_name);
        if ui
            .add(egui::Button::new("Route").selected(is_routing))
            .clicked()
        {
            self.picking_state.active_routing_robot = if is_routing {
                None
            } else {
                Some(robot_name.to_string())
            };
        }
        ui.end_row();
    }

    fn send_selected_destinations(&mut self) {
        for (robot_name, dest) in self.picking_state.selected_destinations.drain() {
            let goal_msg = dest.to_destination_goal();
            self.goal_sender.publish(robot_name.clone(), goal_msg);

            if let Some(path) = self.path_state.0.get_mut(&robot_name) {
                path.clear_waypoints();
            }
            self.destination_state
                .detours
                .insert(robot_name.clone(), false);
            self.control_state
                .current_destinations
                .insert(robot_name, dest);
        }

        self.picking_state.active_routing_robot = None;
    }

    fn show_widget(&mut self, ui: &mut egui::Ui) {
        if !self.livestream_state.site_loaded
            || self.livestream_state.load_site_status != LoadSiteStatus::None
        {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                ui.label(
                    egui::RichText::new("Pending site load...")
                        .italics()
                        .color(Color32::from_gray(160)),
                );
            });
            return;
        }
        if !self.livestream_state.is_connected() {
            return;
        }

        self.refresh_sorted_robots();
        let robot_rows = self.control_state.sorted_robots.clone();

        let mut header_bottom = None;
        let grid_response = egui::Grid::new("robot_path_control_grid")
            .striped(true)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                let header_resp = ui.label(egui::RichText::new("Robot").strong());
                header_bottom = Some(header_resp.rect.bottom());
                ui.label(egui::RichText::new("Position").strong());
                ui.label(egui::RichText::new("Status").strong());
                ui.label(egui::RichText::new("Goal").strong());
                ui.label("");
                ui.end_row();

                for (entity, robot_name) in &robot_rows {
                    self.render_robot_row(ui, *entity, robot_name);
                }
            });

        if let Some(y) = header_bottom {
            ui.painter().hline(
                grid_response.response.rect.x_range(),
                y + 3.0,
                egui::Stroke::new(1.0_f32, Color32::WHITE),
            );
        }

        ui.add_space(8.0);
        let send_scenario_clicked = ui
            .allocate_ui_with_layout(
                egui::vec2(grid_response.response.rect.width(), 0.0),
                egui::Layout::right_to_left(egui::Align::TOP),
                |ui| {
                    ui.add_enabled(
                        !self.picking_state.selected_destinations.is_empty(),
                        egui::Button::new("Send Scenario"),
                    )
                    .clicked()
                },
            )
            .inner;

        if send_scenario_clicked {
            self.send_selected_destinations();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolve_robot_status_uses_progress_mode() {
        assert_eq!(
            resolve_robot_status(Some(Progress::MODE_NAVIGATING), None, false, false, false),
            ("Moving", MOVING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(Some(Progress::MODE_ACTION), None, false, false, false),
            ("Action", ACTION_COLOR)
        );
        assert_eq!(
            resolve_robot_status(Some(Progress::MODE_WAITING), None, false, false, false),
            ("Waiting", WAITING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(Some(Progress::MODE_ERROR), None, false, false, false),
            ("Error", ERROR_COLOR)
        );
    }

    #[test]
    fn resolve_robot_status_handles_idle_fallback_and_unknown_modes() {
        let incomplete = PlannedPathData::for_status_test(false);
        let completed = PlannedPathData::for_status_test(true);

        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_IDLE),
                Some(&incomplete),
                true,
                false,
                false
            ),
            ("Moving", MOVING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_IDLE),
                Some(&completed),
                true,
                false,
                false
            ),
            ("Reached", REACHED_COLOR)
        );
        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_IDLE),
                Some(&completed),
                false,
                false,
                true
            ),
            ("Waiting", WAITING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_IDLE),
                Some(&completed),
                true,
                true,
                false
            ),
            ("Pending", PENDING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(None, None, true, false, false),
            ("Pending", PENDING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_NAVIGATING),
                Some(&completed),
                true,
                false,
                false
            ),
            ("Reached", REACHED_COLOR)
        );
        assert_eq!(
            resolve_robot_status(
                Some(Progress::MODE_NAVIGATING),
                Some(&completed),
                false,
                false,
                true
            ),
            ("Waiting", WAITING_COLOR)
        );
        assert_eq!(
            resolve_robot_status(Some(99), Some(&completed), true, false, false),
            ("Pending", PENDING_COLOR)
        );
    }
}
