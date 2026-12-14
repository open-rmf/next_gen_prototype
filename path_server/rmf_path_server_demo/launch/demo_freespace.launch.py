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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    Launch an open pillar-plaza world using the FreeSpace CCBS planner.

    Preset 4-robot diagonal cross-swap (via web UI at http://localhost:8080/):
      robot_1: (-7.0, -5.0) -> ( 7.0,  5.0)
      robot_2: ( 7.0,  5.0) -> (-7.0, -5.0)
      robot_3: (-7.0,  5.0) -> ( 7.0, -5.0)
      robot_4: ( 7.0, -5.0) -> (-7.0,  5.0)
    """
    demo_share = get_package_share_directory('rmf_path_server_demo')
    comparison_launch = os.path.join(
        demo_share, 'launch', 'demo_planner_comparison.launch.py'
    )
    plaza_map = os.path.join(demo_share, 'maps', 'freespace_plaza_grid.yaml')

    planner = LaunchConfiguration('planner')
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'planner',
            default_value='freespace',
            description=(
                'MAPF planner backend to run on the pillar plaza: '
                'freespace (CCBS, default) or pibt (grid).'
            ),
            choices=['freespace', 'pibt'],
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(comparison_launch),
            launch_arguments={
                'planner': planner,
                'site_file': '',
                'map_yaml': plaza_map,
                'default_page': 'freespace.html',
                'host': host,
                'port': port,
            }.items(),
        ),
    ])
