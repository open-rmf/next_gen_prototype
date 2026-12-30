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

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def _site_arguments(map_name):
    return [
        DeclareLaunchArgument(
            'site_file',
            default_value='',
            description='Optional RMF site JSON for filtering lidar hits.',
        ),
        DeclareLaunchArgument(
            'ignore_groups',
            default_value='[doors]',
            description='Site groups to ignore in scans. Supports doors and walls.',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value=map_name,
            description='Observation map name matching the site level.',
        ),
    ]


def _site_parameters():
    return {
        'map_name': ParameterValue(LaunchConfiguration('map_name'), value_type=str),
        'site_file': ParameterValue(LaunchConfiguration('site_file'), value_type=str),
        'ignore_groups': LaunchConfiguration('ignore_groups'),
    }
