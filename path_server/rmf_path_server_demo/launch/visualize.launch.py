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

"""Launch rosbridge_websocket and the rmf_site_viz web visualizer in a browser."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _find_default_web_dir() -> str:
    """Locate rmf_site_viz/web relative to the source tree or workspace."""
    candidates = [
        # Source checkout: path_server/rmf_path_server_demo/launch/visualize.launch.py
        os.path.abspath(
            os.path.join(os.path.dirname(__file__), '..', '..', '..', 'rmf_site_viz', 'web')
        ),
        # Installed inside colcon workspace: <ws>/install/... -> <ws>/rmf/next_gen_prototype/...
        os.path.abspath(
            os.path.join(
                os.getcwd(), 'rmf', 'next_gen_prototype', 'rmf_site_viz', 'web'
            )
        ),
        os.path.abspath(os.path.join(os.getcwd(), 'rmf_site_viz', 'web')),
    ]
    for path in candidates:
        if os.path.isdir(path):
            return path
    return candidates[0]


def generate_launch_description():
    demo_share = get_package_share_directory('rmf_path_server_demo')
    default_site_file = os.path.join(demo_share, 'maps', 'corridor_docks.site.json')
    default_web_dir = _find_default_web_dir()

    site_file = LaunchConfiguration('site_file')
    web_dir = LaunchConfiguration('web_dir')
    web_port = LaunchConfiguration('web_port')
    rosbridge_port = LaunchConfiguration('rosbridge_port')
    open_browser = LaunchConfiguration('open_browser')
    use_rosbridge = LaunchConfiguration('use_rosbridge')

    declarations = [
        DeclareLaunchArgument(
            'site_file',
            default_value=default_site_file,
            description='Path to the .site.json file served at /site_file.',
        ),
        DeclareLaunchArgument(
            'web_dir',
            default_value=default_web_dir,
            description='Directory containing compiled rmf_site_viz_web assets.',
        ),
        DeclareLaunchArgument(
            'web_port',
            default_value='8080',
            description='HTTP port serving viz.html and /site_file.',
        ),
        DeclareLaunchArgument(
            'rosbridge_port',
            default_value='9090',
            description='WebSocket port for rosbridge_websocket.',
        ),
        DeclareLaunchArgument(
            'open_browser',
            default_value='true',
            description='Automatically open the visualizer in the default browser.',
        ),
        DeclareLaunchArgument(
            'use_rosbridge',
            default_value='true',
            description='Launch rosbridge_websocket alongside the web visualizer.',
        ),
    ]

    rosbridge_server = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='both',
        parameters=[{
            'port': ParameterValue(rosbridge_port, value_type=int),
        }],
        condition=IfCondition(use_rosbridge),
    )

    viz_web_server_with_browser = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'rmf_path_server_demo',
            'viz_web_server',
            '--web-dir',
            web_dir,
            '--site-file',
            site_file,
            '--port',
            web_port,
            '--open-browser',
        ],
        output='screen',
        condition=IfCondition(open_browser),
    )

    viz_web_server_headless = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'rmf_path_server_demo',
            'viz_web_server',
            '--web-dir',
            web_dir,
            '--site-file',
            site_file,
            '--port',
            web_port,
        ],
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", open_browser, "'.lower() != 'true'"])
        ),
    )

    return LaunchDescription([
        *declarations,
        rosbridge_server,
        viz_web_server_with_browser,
        viz_web_server_headless,
    ])
