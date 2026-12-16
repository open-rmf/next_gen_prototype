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
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Launch a 1-cell-wide T-junction world designed to exercise LaCAM with 5 robots.

    Recommended 5-robot passing-siding swap (via web UI or robot_spawner HTTP API):
      robot_1: (-4, 0) -> ( 4, 0)
      robot_2: (-3, 0) -> ( 3, 0)
      robot_3: (-2, 0) -> ( 2, 0)
      robot_4: ( 3, 0) -> (-3, 0)
      robot_5: ( 4, 0) -> (-4, 0)
    """
    demo_share = get_package_share_directory('rmf_path_server_demo')
    t_junction_site = os.path.join(demo_share, 'maps', 't_junction.site.json')
    t_junction_map = os.path.join(demo_share, 'maps', 't_junction_grid.yaml')

    planner = LaunchConfiguration('planner')
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'planner',
            default_value='navmesh',
            description=(
                'MAPF planner backend to run on the T-junction: '
                'navmesh (LaCAM, default) or pibt (grid).'
            ),
            choices=['pibt', 'navmesh'],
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
            parameters=[{'site_file': t_junction_site}],
            condition=IfCondition(EqualsSubstitution(planner, 'pibt')),
        ),
        Node(
            package='rmf_navmesh_path_server',
            executable='rmf_navmesh_path_server',
            name='path_server',
            output='both',
            parameters=[{'site_file': t_junction_site}],
            condition=IfCondition(EqualsSubstitution(planner, 'navmesh')),
        ),
        Node(
            package='rmf_path_server_demo',
            executable='robot_spawner',
            name='robot_spawner',
            output='both',
            parameters=[{
                'site_file': t_junction_site,
                'default_page': 't_junction.html',
                'host': host,
                'port': port,
            }],
        ),
        Node(
            package='rmf_plan_executor',
            executable='rmf_plan_executor',
            name='rmf_plan_executor',
            output='both',
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': t_junction_map}],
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
