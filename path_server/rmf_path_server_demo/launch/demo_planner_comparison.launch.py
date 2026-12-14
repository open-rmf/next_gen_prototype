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
    Compare grid PIBT, nav-mesh LaCAM, nav-graph CCBS, and free-space CCBS.

    Launches the selected planner backend on the same corridor `.site.json` world.
    """
    demo_share = get_package_share_directory('rmf_path_server_demo')
    default_site_file = os.path.join(
        demo_share, 'maps', 'corridor_planners.site.json'
    )
    default_map_yaml = os.path.join(demo_share, 'maps', 'corridor_grid.yaml')

    planner = LaunchConfiguration('planner')
    site_file = LaunchConfiguration('site_file')
    map_yaml = LaunchConfiguration('map_yaml')
    default_page = LaunchConfiguration('default_page')
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')

    declarations = [
        DeclareLaunchArgument(
            'planner',
            default_value='pibt',
            description=(
                'MAPF planner backend to run: '
                'pibt (grid), navmesh (LaCAM), navgraph (CCBS), or freespace (CCBS).'
            ),
            choices=['pibt', 'navmesh', 'navgraph', 'freespace'],
        ),
        DeclareLaunchArgument(
            'site_file',
            default_value=default_site_file,
            description='Path to .site.json containing guided and/or polygon navigation.',
        ),
        DeclareLaunchArgument(
            'map_yaml',
            default_value=default_map_yaml,
            description='Path to Nav2 occupancy grid YAML file.',
        ),
        DeclareLaunchArgument(
            'default_page',
            default_value='index.html',
            description='Default HTML dashboard page served at http://localhost:8080/.',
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
    ]

    pibt_path_server = Node(
        package='rmf_path_server',
        executable='rmf_path_server',
        name='path_server',
        output='both',
        parameters=[{'site_file': site_file}],
        condition=IfCondition(EqualsSubstitution(planner, 'pibt')),
    )

    navmesh_path_server = Node(
        package='rmf_navmesh_path_server',
        executable='rmf_navmesh_path_server',
        name='path_server',
        output='both',
        parameters=[{'site_file': site_file}],
        condition=IfCondition(EqualsSubstitution(planner, 'navmesh')),
    )

    navgraph_path_server = Node(
        package='rmf_navgraph_path_server',
        executable='rmf_navgraph_path_server',
        name='path_server',
        output='both',
        parameters=[{'site_file': site_file}],
        condition=IfCondition(EqualsSubstitution(planner, 'navgraph')),
    )

    freespace_path_server = Node(
        package='rmf_freespace_path_server',
        executable='rmf_freespace_path_server',
        name='path_server',
        output='both',
        parameters=[{'site_file': site_file}],
        condition=IfCondition(EqualsSubstitution(planner, 'freespace')),
    )

    robot_spawner = Node(
        package='rmf_path_server_demo',
        executable='robot_spawner',
        name='robot_spawner',
        output='both',
        parameters=[{
            'site_file': site_file,
            'default_page': default_page,
            'host': host,
            'port': port,
        }],
    )

    plan_executor = Node(
        package='rmf_plan_executor',
        executable='rmf_plan_executor',
        name='rmf_plan_executor',
        output='both',
    )

    process_executor = Node(
        package='rmf_process_executor',
        executable='rmf_process_executor',
        name='rmf_process_executor',
        output='both',
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_yaml}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    return LaunchDescription([
        *declarations,
        pibt_path_server,
        navmesh_path_server,
        navgraph_path_server,
        freespace_path_server,
        robot_spawner,
        plan_executor,
        process_executor,
        map_server,
        lifecycle_manager,
    ])
