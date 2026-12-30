# Copyright 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Launch the Open-RMF Office world using the guided NavGraph CCBS planner.

    Preset 4-robot cross-office swap (via web UI at http://localhost:8080/):
      robot_1: coe        ( 5.35, -4.98) -> lounge     (20.64, -3.99)
      robot_2: lounge     (20.64, -3.99) -> coe        ( 5.35, -4.98)
      robot_3: supplies   ( 6.53, -3.25) -> hardware_2 (20.95, -7.50)
      robot_4: hardware_2 (20.95, -7.50) -> supplies   ( 6.53, -3.25)
    """
    demo_share = get_package_share_directory('rmf_path_server_demo')
    office_site = os.path.join(demo_share, 'maps', 'office.site.json')
    office_map = os.path.join(demo_share, 'maps', 'office_grid.yaml')

    planner = LaunchConfiguration('planner')
    # The Office swap uses TinyRobots to fit through the narrow doors.
    navgraph = EqualsSubstitution(planner, 'navgraph')
    radius = IfElseSubstitution(navgraph, '0.35', '0.49')
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'planner',
            default_value='navgraph',
            description=(
                'MAPF planner backend to run on the Office world: '
                'navgraph (CCBS, default) or pibt (grid).'
            ),
            choices=['pibt', 'navgraph'],
        ),
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='Host interface for the demo HTTP server (e.g. 127.0.0.1 or 0.0.0.0).',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8080',
            description='TCP port for the demo HTTP server.',
        ),
        Node(
            package='rmf_path_server',
            executable='rmf_path_server',
            name='path_server',
            output='both',
            parameters=[{'site_file': office_site}],
            condition=IfCondition(EqualsSubstitution(planner, 'pibt')),
        ),
        Node(
            package='rmf_navgraph_path_server',
            executable='rmf_navgraph_path_server',
            name='path_server',
            output='both',
            parameters=[{'site_file': office_site, 'default_radius': radius}],
            condition=IfCondition(navgraph),
        ),
        Node(
            package='rmf_path_server_demo',
            executable='robot_spawner',
            name='robot_spawner',
            output='both',
            parameters=[{
                'site_file': office_site,
                'default_radius': radius,
                'default_page': 'office_navgraph.html',
                'host': host,
                'port': port,
            }],
        ),
        Node(
            package='rmf_plan_executor',
            executable='rmf_plan_executor',
            name='rmf_plan_executor',
            parameters=[{'default_radius': radius}],
            output='both',
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': office_map}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': ['map_server'],
            }],
        ),
    ])
