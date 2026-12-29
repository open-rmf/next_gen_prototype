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

"""Drive a TurtleBot3 up to the closed Office door in Gazebo."""

import os
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from PIL import Image, ImageDraw

from rmf_layered_map_server_demo.office_doors import _office_blocks
from rmf_layered_map_server_demo.replan_obstacle_demo import box_sdf
from rmf_layered_map_server_demo.scan_region_publisher import _edge, _load_level

_NS = 'robot1/inner'
_TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
_START = (10.9, -3.7, 0.0)


def _world(tmp, demo, site):
    level = _load_level(site, 'L1')
    # Reuse the room's physics, ground, light and sensors.
    tree = ET.parse(demo / 'worlds/single_room.sdf')
    world = tree.find('world')
    world.set('name', 'office')
    for model in world.findall('model'):
        if model.get('name') != 'ground_plane':
            world.remove(model)

    for name, x, y, yaw, length, depth, height in _office_blocks(level):
        sdf = box_sdf(name, x, y, length, depth, height, (0.7, 0.7, 0.7, 1.0), yaw=yaw)
        world.append(ET.fromstring(sdf).find('model'))
    tree.write(tmp / 'office.sdf')

    # Rasterize the same walls at Nav2 resolution to keep AMCL aligned.
    metadata = yaml.safe_load(site.with_name('office_grid.yaml').read_text())
    resolution = 0.05
    origin_x, origin_y, _ = metadata['origin']
    with Image.open(site.with_name(metadata['image'])) as image:
        size = tuple(round(n * metadata['resolution'] / resolution) for n in image.size)
    grid = Image.new('L', size, 254)
    draw = ImageDraw.Draw(grid)
    for wall in level['walls'].values():
        pixels = [
            ((x - origin_x) / resolution, grid.height - 1 - (y - origin_y) / resolution)
            for x, y in _edge(level, wall, 'Wall')
        ]
        draw.line(pixels, fill=0, width=2)
    grid.save(tmp / 'office.png')
    metadata.update(image='office.png', resolution=resolution)
    (tmp / 'office.yaml').write_text(yaml.safe_dump(metadata))


def _rviz(tmp, demo, nav):
    config = yaml.safe_load((demo / 'rviz/nav2_observations.rviz').read_text())
    nav_config = yaml.safe_load((nav / 'rviz/nav2_namespaced_view.rviz').read_text())
    vm = config['Visualization Manager']
    vm['Global Options']['Background Color'] = '237; 242; 243'
    displays = {d['Name']: d for d in vm['Displays']}
    nav_displays = {
        d['Class']: d for d in nav_config['Visualization Manager']['Displays']
    }
    robot = nav_displays['rviz_default_plugins/RobotModel']
    scan = nav_displays['rviz_default_plugins/LaserScan']
    robot.update(Enabled=True, Value=True)
    robot['Description Topic']['Durability Policy'] = 'Transient Local'
    scan.update({
        'Name': 'Raw lidar',
        'Color Transformer': 'FlatColor',
        'Color': '255; 102; 0',
        'Style': 'Spheres',
        'Size (m)': 0.04,
    })
    scene = displays['Scenario Robots, Goals, and Obstacle']
    scene.update(Name='Gazebo scene', Namespaces={})
    scene['Topic']['Value'] = '/office/scene'
    filtered = displays['Combined Global Map']
    filtered['Name'] = 'Filtered map'
    plan = dict(scene, Name='RMF plan', Namespaces={'Scene': False})
    vm['Displays'] = [filtered, plan]
    vm['Views']['Current'].update(Scale=164.0, X=12.9, Y=-2.86)
    config['Panels'] = []
    config['Window Geometry'] = dict(Width=918, Height=810, X=0, Y=0)
    (tmp / 'OfficeMap.rviz').write_text(yaml.safe_dump(config, sort_keys=False))

    vm['Displays'] = [displays['Grid'], scene, robot, scan]
    vm['Views']['Current'] = {
        'Class': 'rviz_default_plugins/Orbit',
        'Distance': 5.6,
        'Pitch': 0.95,
        'Yaw': 4.63,
        'Focal Point': dict(X=12.9, Y=-2.86, Z=0.30),
        'Target Frame': '<Fixed Frame>',
        'Near Clip Distance': 0.01,
    }
    config['Window Geometry']['X'] = 920
    (tmp / 'Office3D.rviz').write_text(yaml.safe_dump(config, sort_keys=False))

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name=view,
            namespace=_NS,
            remappings=_TF,
            arguments=['-d', str(tmp / f'{view}.rviz')],
            parameters=[{'use_sim_time': True}],
            output='screen',
        )
        for view in ('OfficeMap', 'Office3D')
    ]


def _nav2_params(tmp, nav):
    params = yaml.safe_load((nav / 'params/nav2_multirobot_params_all.yaml').read_text())
    # Localize against the walls. The closed door and box are absent from the static map.
    params['amcl']['ros__parameters'].update(
        laser_model_type='likelihood_field_prob',
        do_beamskip=True,
        beam_skip_distance=0.2,
        transform_tolerance=0.25,
        update_min_d=0.04,
        update_min_a=0.04,
        alpha1=0.002,
        alpha2=0.002,
        alpha3=0.002,
        alpha4=0.002,
        max_beams=120,
        sigma_hit=0.07,
        z_hit=0.9,
        z_rand=0.1,
    )
    local = params['local_costmap']['local_costmap']['ros__parameters']
    local['inflation_layer']['inflation_radius'] = 0.42
    # Nav2 must meet the traffic bridge's pose tolerances before reporting success.
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker'].update(
        stateful=False, xy_goal_tolerance=0.1, yaw_goal_tolerance=0.17
    )
    controller['FollowPath'].update(xy_goal_tolerance=0.1, trans_stopped_velocity=0.05)
    (tmp / 'params.yaml').write_text(yaml.safe_dump(params))


def _launch(context):
    work = tempfile.TemporaryDirectory(prefix='office_doors_')
    tmp = Path(work.name)
    demo = get_package_share_path('rmf_layered_map_server_demo')
    tb3 = get_package_share_path('nav2_minimal_tb3_sim')
    nav = get_package_share_path('sp_demo_nav2_bringup')
    site = get_package_share_path('rmf_path_server_demo') / 'maps/office.site.json'
    _world(tmp, demo, site)
    _nav2_params(tmp, nav)
    (tmp / 'agents.yaml').write_text('agents:\n  robot1:\n')

    urdf = (tb3 / 'urdf/turtlebot3_waffle.urdf').read_text()
    # Some TurtleBot3 releases install the meshes in a subdirectory.
    if 'models/waffle_base.dae' in urdf and (tb3 / 'models/turtlebot3_model/meshes').is_dir():
        urdf = urdf.replace('tb3_sim/models/', 'tb3_sim/models/turtlebot3_model/meshes/')

    show_rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
    views = _rviz(tmp, demo, nav) if show_rviz else []

    def on_exit(event, context):
        if context.is_shutdown:
            return
        if event.returncode:
            raise RuntimeError(f'{event.process_name} failed')
        if event.action is startup:
            return [*views, mission]
        return [Shutdown(reason='Office run finished')]

    mission = Node(
        package='rmf_layered_map_server_demo',
        executable='office_doors',
        parameters=[{'site_file': str(site) if show_rviz else ''}],
        output='screen',
        on_exit=on_exit,
    )

    startup = Node(
        package='demo_world',
        executable='staged_nav2_init',
        namespace=_NS,
        arguments=list(map(str, _START)),
        remappings=_TF,
        parameters=[{'use_sim_time': True}],
        output='screen',
        on_exit=on_exit,
    )
    resources = os.pathsep.join(
        [str(tb3.parent), str(tb3 / 'models'), os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
    )
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: work.cleanup())),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(tmp / 'office.sdf')],
            additional_env={'GZ_SIM_RESOURCE_PATH': resources},
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=_NS,
            parameters=[{'use_sim_time': True, 'robot_description': urdf}],
            remappings=_TF,
        ),
        GroupAction(actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav / 'launch/tb3_simulation_launch.py')),
                launch_arguments={
                    'namespace': _NS,
                    'use_namespace': 'True',
                    'use_sim_time': 'True',
                    'use_simulator': 'False',
                    'use_robot_state_pub': 'False',
                    'use_rviz': 'False',
                    'robot_name': 'robot1',
                    'x_pose': str(_START[0]),
                    'y_pose': str(_START[1]),
                    'yaw': str(_START[2]),
                    'map': str(tmp / 'office.yaml'),
                    'params_file': str(tmp / 'params.yaml'),
                    'autostart': 'False',
                    'use_composition': 'False',
                }.items(),
            ),
        ]),
        Node(
            package='rmf_layered_map_server',
            executable='rmf_layered_map_server',
            remappings=[('/map/static', f'/{_NS}/map')],
        ),
        Node(
            package='rmf_layered_map_server_demo',
            executable='scan_region_publisher',
            namespace=_NS,
            remappings=_TF,
            parameters=[{
                'robot_name': 'robot1',
                'map_name': 'L1',
                'site_file': str(site),
                'self_filter_radius': 0.22,
                'publish_period_sec': 0.0,
                'ttl_sec': 0.55,
                'max_observation_range': 3.6,
            }],
        ),
        Node(
            package='rmf_simple_destination_server',
            executable='rmf_simple_destination_server',
        ),
        Node(
            package='rmf_path_server',
            executable='rmf_path_server',
            parameters=[{'planning_grid_resolution': 0.5}],
        ),
        Node(package='rmf_plan_executor', executable='rmf_plan_executor'),
        Node(
            package='rmf_nav2_traffic',
            executable='nav2_traffic',
            arguments=['-c', str(tmp / 'agents.yaml')],
            parameters=[{'use_sim_time': True}],
        ),
        startup,
    ]


def generate_launch_description():
    """Launch the Office door demo with optional RViz."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Show the map and 3D scene in RViz'
        ),
        OpaqueFunction(function=_launch),
    ])
