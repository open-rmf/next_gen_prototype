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

"""Launch a 100-robot empty-space swap demo using the Python kinematic sim."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    num_robots = LaunchConfiguration('num_robots')
    speed = LaunchConfiguration('speed')
    update_rate = LaunchConfiguration('update_rate')
    loop = LaunchConfiguration('loop')
    grid_subdivision = LaunchConfiguration('grid_subdivision')
    blur_radius = LaunchConfiguration('blur_radius')
    trace_file = LaunchConfiguration('trace_file')

    declarations = [
        DeclareLaunchArgument(
            'num_robots',
            default_value='100',
            description='Even number of robots to swap across the empty arena.',
        ),
        DeclareLaunchArgument(
            'speed',
            default_value='1.5',
            description='Simulated robot speed in m/s.',
        ),
        DeclareLaunchArgument(
            'update_rate',
            default_value='5.0',
            description='Progress update rate in Hz for the Python fleet simulator.',
        ),
        DeclareLaunchArgument(
            'loop',
            default_value='True',
            description='Continuously swap robots back and forth.',
        ),
        DeclareLaunchArgument(
            'grid_subdivision',
            default_value='1',
            description='Subdivision factor for SafeZone Voronoi allocation.',
        ),
        DeclareLaunchArgument(
            'blur_radius',
            default_value='1.0',
            description='Blur radius in subdivided grid cells for SafeZone allocation.',
        ),
        DeclareLaunchArgument(
            'trace_file',
            default_value='',
            description=(
                'Optional JSONL path to record robot trajectories for '
                'offline video rendering.'
            ),
        ),
    ]

    path_server = Node(
        package='rmf_path_server',
        executable='rmf_path_server',
        name='rmf_path_server',
        output='both',
    )

    plan_executor = Node(
        package='rmf_plan_executor',
        executable='rmf_plan_executor',
        name='rmf_plan_executor',
        output='both',
        parameters=[{
            'grid_subdivision': ParameterValue(grid_subdivision, value_type=int),
            'blur_radius': ParameterValue(blur_radius, value_type=float),
        }],
    )

    fleet_swap_demo = Node(
        package='rmf_path_server_demo',
        executable='fleet_swap_demo',
        name='fleet_swap_demo',
        output='screen',
        parameters=[{
            'num_robots': ParameterValue(num_robots, value_type=int),
            'speed': ParameterValue(speed, value_type=float),
            'update_rate': ParameterValue(update_rate, value_type=float),
            'loop': ParameterValue(loop, value_type=bool),
            'trace_file': ParameterValue(trace_file, value_type=str),
        }],
    )

    return LaunchDescription([
        *declarations,
        path_server,
        plan_executor,
        fleet_swap_demo,
    ])
