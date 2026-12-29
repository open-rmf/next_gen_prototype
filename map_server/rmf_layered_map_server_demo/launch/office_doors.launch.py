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

"""Run a TurtleBot3 through the Office doorway in Gazebo."""

import json
import os
import tempfile
from math import atan2, dist
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from PIL import Image, ImageDraw

from rmf_layered_map_server_demo.scan_region_publisher import _edge, _load_level


_NS = '/robot1/inner'
_START = (10.9, -3.7, 0.0)


def _share(name):
    return Path(get_package_share_directory(name))


def _world(tmp, demo, tb3, level):
    # Reuse the room's physics, ground, light and sensors.
    tree = ET.parse(demo / 'worlds/single_room.sdf')
    world = tree.find('world')
    world.set('name', 'office')
    for model in world.findall('model'):
        if model.get('name') != 'ground_plane':
            world.remove(model)

    blocks = []

    def block(name, x, y, yaw, length, depth, height, hinge=False):
        blocks.append((name, x, y, yaw, length, depth, height))
        geometry = f'<geometry><box><size>{length} {depth} {height}</size></box></geometry>'
        offset = length / 2 + 0.055 if hinge else 0
        pose = f'<pose>{offset} 0 {height / 2} 0 0 0</pose>'
        joint = ''
        if hinge:
            joint = f"""
                <joint name="hinge" type="revolute">
                  <parent>world</parent><child>panel</child>
                  <axis><xyz>0 0 1</xyz><limit><lower>-1.58</lower><upper>1.58</upper>
                  <effort>1000000</effort><velocity>0.8</velocity></limit></axis>
                </joint>
                <plugin filename="gz-sim-joint-position-controller-system"
                        name="gz::sim::systems::JointPositionController">
                  <joint_name>hinge</joint_name><topic>/{name}/target</topic>
                  <use_velocity_commands>true</use_velocity_commands>
                </plugin>
                <plugin filename="gz-sim-joint-state-publisher-system"
                        name="gz::sim::systems::JointStatePublisher">
                  <topic>/{name}/state</topic><joint_name>hinge</joint_name>
                </plugin>"""
        model = ET.fromstring(f"""
            <model name="{name}">
              <static>{str(not hinge).lower()}</static>
              <pose>{x} {y} 0 0 0 {yaw}</pose>
              <link name="panel">
                <collision name="body">{pose}{geometry}</collision>
                <visual name="body">{pose}{geometry}</visual>
              </link>
              {joint}
            </model>""")
        world.append(model)

    # Rasterize the same walls at Nav2 resolution to keep AMCL aligned.
    grid = Image.new('L', (480, 260), 254)
    draw = ImageDraw.Draw(grid)
    for key, wall in level['walls'].items():
        a, b = _edge(level, wall, 'Wall')
        draw.line([((x - 1) / 0.05, -y / 0.05 - 1) for x, y in (a, b)], fill=0, width=2)
        block(
            'wall_' + key,
            (a[0] + b[0]) / 2,
            (a[1] + b[1]) / 2,
            atan2(b[1] - a[1], b[0] - a[0]),
            dist(a, b),
            0.09,
            2.0,
        )
    grid.save(tmp / 'office.png')
    metadata = yaml.safe_load(
        (_share('rmf_path_server_demo') / 'maps/office_grid.yaml').read_text()
    )
    metadata.update(image='office.png', resolution=0.05)
    (tmp / 'office.yaml').write_text(yaml.safe_dump(metadata))
    door = next(d for d in level['doors'].values() if d['name'] == 'main_door')
    a, b = _edge(level, door, 'Door')
    for name, p, q in [('left', a, b), ('right', b, a)]:
        block(name, *p, atan2(q[1] - p[1], q[0] - p[0]), dist(a, b) / 2 - 0.065, 0.05, 2.0, True)
    block('parcel', 14.18, -3.32, 0.0, 0.42, 0.42, 0.5)

    sdf = xacro.process_file(str(tb3 / 'urdf/gz_waffle.sdf.xacro'), mappings={'namespace': _NS})
    robot = ET.fromstring(sdf.toxml()).find('model')
    robot.set('name', 'robot1')
    robot.find('pose').text = f'{_START[0]} {_START[1]} 0.01 0 0 {_START[2]}'
    for link in robot.findall('link'):
        for sensor in link.findall('sensor'):
            if 'camera' in sensor.get('type') or 'depth' in sensor.get('type'):
                link.remove(sensor)
    (tmp / 'geometry.json').write_text(json.dumps(blocks))
    world.append(robot)
    tree.write(tmp / 'office.sdf')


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
    scan.update(
        {
            'Color Transformer': 'FlatColor',
            'Color': '255; 102; 0',
            'Style': 'Spheres',
            'Size (m)': 0.04,
        }
    )
    scene = displays['Scenario Robots, Goals, and Obstacle']
    scene.update(Name='Gazebo scene', Namespaces={}, Enabled=True, Value=True)
    scene['Topic'].update(Value='/office/scene', **{'Durability Policy': 'Volatile'})
    filtered = displays['Combined Global Map']
    filtered['Name'] = 'Filtered map'
    plan = dict(scene, Name='RMF plan', Namespaces={'Scene': False})
    vm['Displays'] = [filtered, plan]
    vm['Views']['Current'] = {
        'Class': 'rviz_default_plugins/TopDownOrtho',
        'Scale': 164.0,
        'X': 12.9,
        'Y': -2.86,
        'Angle': 0.0,
        'Target Frame': '<Fixed Frame>',
    }
    config['Panels'] = []
    config['Window Geometry'] = dict(Width=918, Height=810, X=0, Y=0)
    (tmp / 'OfficeMap.rviz').write_text(yaml.safe_dump(config, sort_keys=False))

    scan.update(Name='Raw lidar', Enabled=True, Value=True)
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


def _bridge(tmp, tb3):
    topics = yaml.safe_load((tb3 / 'configs/turtlebot3_waffle_bridge.yaml').read_text())
    for topic in topics:
        if not topic['topic_name'].startswith('/'):
            topic['topic_name'] = _NS + '/' + topic['topic_name']
    for name in ('left', 'right'):
        topics.extend(
            [
                dict(
                    topic_name=f'/{name}/target',
                    ros_type_name='std_msgs/msg/Float64',
                    gz_type_name='gz.msgs.Double',
                    direction='ROS_TO_GZ',
                ),
                dict(
                    topic_name=f'/{name}/state',
                    ros_type_name='sensor_msgs/msg/JointState',
                    gz_type_name='gz.msgs.Model',
                    direction='GZ_TO_ROS',
                ),
            ]
        )
    (tmp / 'bridge.yaml').write_text(yaml.safe_dump(topics))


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
    params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'][
        'inflation_radius'
    ] = 0.42
    # An open door can change finite lidar ranges to +inf.
    for key, layer in [('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')]:
        params[key][key]['ros__parameters'][layer]['scan']['inf_is_valid'] = True
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker'].update(
        stateful=False, xy_goal_tolerance=0.1, yaw_goal_tolerance=0.17
    )
    controller['FollowPath'].update(
        xy_goal_tolerance=0.1, max_vel_x=0.32, max_speed_xy=0.32, trans_stopped_velocity=0.05
    )
    (tmp / 'params.yaml').write_text(yaml.safe_dump(params))


def _launch(context):
    work = tempfile.TemporaryDirectory(prefix='office_doors_')
    tmp = Path(work.name)
    demo = _share('rmf_layered_map_server_demo')
    tb3 = _share('nav2_minimal_tb3_sim')
    nav = _share('sp_demo_nav2_bringup')
    maps = _share('rmf_path_server_demo') / 'maps'
    site = maps / 'office.site.json'
    _world(tmp, demo, tb3, _load_level(site, 'L1'))
    _bridge(tmp, tb3)
    _nav2_params(tmp, nav)
    (tmp / 'agents.yaml').write_text('agents:\n  robot1:\n')

    urdf = (tb3 / 'urdf/turtlebot3_waffle.urdf').read_text()
    if (tb3 / 'models/turtlebot3_model/meshes/waffle_base.dae').exists():
        for mesh in ('waffle_base', 'lds', 'r200', 'tire'):
            urdf = urdf.replace(
                f'tb3_sim/models/{mesh}.dae', f'tb3_sim/models/turtlebot3_model/meshes/{mesh}.dae'
            )
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    startup = Node(
        package='demo_world',
        executable='staged_nav2_init',
        namespace=_NS,
        arguments=list(map(str, _START)),
        remappings=tf,
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    resources = os.pathsep.join(
        [str(tb3.parent), str(tb3 / 'models'), os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
    )
    actions = [
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(tmp / 'office.sdf')],
            additional_env={'GZ_SIM_RESOURCE_PATH': resources},
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(tmp / 'bridge.yaml')}],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=_NS,
            parameters=[{'use_sim_time': True, 'robot_description': urdf}],
            remappings=tf,
        ),
        ExecuteProcess(
            cmd=[
                'ros2',
                'launch',
                'sp_demo_nav2_bringup',
                'bringup_launch.py',
                'namespace:=' + _NS[1:],
                'use_namespace:=True',
                'use_sim_time:=True',
                f'map:={tmp}/office.yaml',
                f'params_file:={tmp}/params.yaml',
                'autostart:=False',
                'use_composition:=False',
            ],
            output='screen',
        ),
        Node(
            package='rmf_layered_map_server',
            executable='rmf_layered_map_server',
            remappings=[('/map/static', _NS + '/map')],
        ),
        Node(
            package='rmf_layered_map_server_demo',
            executable='scan_region_publisher',
            namespace=_NS,
            remappings=tf,
            parameters=[
                dict(
                    robot_name='robot1',
                    map_name='L1',
                    scan_topic=_NS + '/scan',
                    site_file=str(site),
                    self_filter_radius=0.22,
                    publish_period_sec=0.0,
                    ttl_sec=0.55,
                    max_observation_range=3.6,
                )
            ],
        ),
        Node(
            package='rmf_simple_destination_server',
            executable='rmf_simple_destination_server',
        ),
        Node(
            package='rmf_path_server',
            executable='rmf_path_server',
            arguments=['--ros-args', '-p', 'planning_grid_resolution:=0.5'],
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
    if IfCondition(LaunchConfiguration('rviz')).evaluate(context):
        _rviz(tmp, demo, nav)
        actions.append(
            Node(
                package='rmf_layered_map_server_demo',
                executable='office_view',
                parameters=[{'geometry_file': str(tmp / 'geometry.json')}],
                output='screen',
            )
        )
        for view in ('OfficeMap', 'Office3D'):
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name=view,
                    namespace=_NS,
                    remappings=tf,
                    arguments=['-d', str(tmp / f'{view}.rviz')],
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                )
            )
    mission = Node(
        package='rmf_layered_map_server_demo', executable='office_doors', output='screen'
    )

    def after_start(event, context):
        if context.is_shutdown:
            return
        if event.returncode:
            raise RuntimeError('Nav2 failed to start')
        return [mission]

    def after_mission(event, context):
        if context.is_shutdown:
            return
        if event.returncode:
            raise RuntimeError('Office door demo failed')
        return [EmitEvent(event=Shutdown(reason='Office run finished'))]

    actions.extend(
        [
            RegisterEventHandler(OnProcessExit(target_action=startup, on_exit=after_start)),
            RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=after_mission)),
            RegisterEventHandler(
                OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: work.cleanup())])
            ),
        ]
    )
    return actions


def generate_launch_description():
    """Launch the Office door demo with optional RViz."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'rviz', default_value='true', description='Show the map and 3D scene in RViz'
            ),
            OpaqueFunction(function=_launch),
        ]
    )
