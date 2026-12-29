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

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rmf_layered_map_server_demo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Arjo Chakravarty',
    maintainer_email='arjoc@intrinsic.ai',
    description='Demo launch tools for the RMF layered map server.',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'layered_map_demo_clutter_spawner = '
            'rmf_layered_map_server_demo.demo_clutter_spawner:main',
            'layered_map_demo_publisher = rmf_layered_map_server_demo.demo_publisher:main',
            'nav2_goal_publisher = '
            'rmf_layered_map_server_demo.nav2_goal_publisher:main',
            'office_doors = rmf_layered_map_server_demo.office_doors:main',
            'office_view = rmf_layered_map_server_demo.office_view:main',
            'replan_obstacle_demo = '
            'rmf_layered_map_server_demo.replan_obstacle_demo:main',
            'region_update_visualizer = '
            'rmf_layered_map_server_demo.region_update_visualizer:main',
            'scan_region_publisher = '
            'rmf_layered_map_server_demo.scan_region_publisher:main',
            'source_contribution_visualizer = '
            'rmf_layered_map_server_demo.source_contribution_visualizer:main',
        ],
    },
)
