# Copyright (c) 2023 LG Electronics.
# Copyright (c) 2024 Open Navigation LLC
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


import math
import os
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
import yaml


class ParseMultiRobotPose:
    """Parse multi-robot poses from launch CLI arguments (removed in Lyrical nav2_common)."""

    _VALID_KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')

    def __init__(self, target_argument):
        self.target_argument = target_argument

    def value(self):
        prefix = f'{self.target_argument}:='
        # Match ROS 2's last-argument-wins CLI precedence.
        raw = next(
            (
                arg[len(prefix):]
                for arg in reversed(sys.argv)
                if arg.startswith(prefix)
            ),
            '',
        )
        if not raw:
            return {}
        robots = {}
        for entry in raw.split(';'):
            entry = entry.strip()
            if not entry:
                continue
            if '=' not in entry:
                raise ValueError(
                    f'Invalid {self.target_argument} entry {entry!r}: '
                    "expected 'name={x: ..., y: ..., yaw: ...}'"
                )
            name, pose_yaml = entry.split('=', 1)
            name = name.strip()
            if not name:
                raise ValueError(
                    f'Empty robot name in {self.target_argument} entry {entry!r}'
                )
            try:
                parsed = yaml.safe_load(pose_yaml)
            except yaml.YAMLError as exc:
                raise ValueError(
                    f"Invalid YAML pose for robot '{name}': {exc}"
                ) from exc
            if parsed is None:
                parsed = {}
            if not isinstance(parsed, dict):
                raise ValueError(
                    f"Pose for robot '{name}' must be a YAML mapping, "
                    f'got {type(parsed).__name__}: {parsed!r}'
                )
            unknown = set(parsed) - set(self._VALID_KEYS)
            if unknown:
                raise ValueError(
                    f'Unknown pose key(s) {sorted(unknown, key=str)} '
                    f"for robot '{name}' (valid: {list(self._VALID_KEYS)})"
                )
            pose = dict.fromkeys(self._VALID_KEYS, 0.0)
            for k, v in parsed.items():
                if (
                    isinstance(v, bool)
                    or not isinstance(v, (int, float))
                    or not math.isfinite(v)
                ):
                    raise ValueError(
                        f"Pose field '{k}' for robot '{name}' must be a "
                        f'finite number, got {v!r}'
                    )
                pose[k] = float(v)
            robots[name] = pose
        return robots


def generate_launch_description():
    """
    Bring up the multi-robots with given launch arguments.

    Launch arguments consist of robot name(which is namespace) and pose for initialization.
    Keep general yaml format for pose information.
    ex) robots:='robot1={x: 1.0, y: 1.0, yaw: 1.5707}; robot2={x: 1.0, y: 1.0, yaw: 1.5707}'
    ex) robots:='robot3={x: 1.0, y: 1.0, z: 1.0, roll: 0.0, pitch: 1.5707, yaw: 1.5707};
                 robot4={x: 1.0, y: 1.0, z: 1.0, roll: 0.0, pitch: 1.5707, yaw: 1.5707}'
    """
    # Get the launch directory
    bringup_dir = get_package_share_directory('sp_demo_nav2_bringup')
    launch_dir = os.path.join(bringup_dir, 'launch')
    sim_dir = get_package_share_directory('nav2_minimal_tb3_sim')

    # Simulation settings
    world = LaunchConfiguration('world')

    # On this example all robots are launched with the same settings
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    rviz_config_file = LaunchConfiguration('rviz_config')
    use_robot_state_pub = LaunchConfiguration('use_robot_state_pub')
    use_rviz = LaunchConfiguration('use_rviz')
    use_navigation = LaunchConfiguration('use_navigation')
    staged_startup = LaunchConfiguration('staged_startup')
    robot_sdf = LaunchConfiguration('robot_sdf')
    log_settings = LaunchConfiguration('log_settings', default='true')

    # Declare the launch arguments
    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(get_package_share_directory('nav2_minimal_tb4_sim'), 'worlds', 'warehouse.sdf'),
        description='Full path to world file to load',
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(bringup_dir, 'maps', 'warehouse.yaml'),
        description='Full path to map file to load',
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            bringup_dir, 'params', 'nav2_multirobot_params_all.yaml'
        ),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the stacks',
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(bringup_dir, 'rviz', 'nav2_namespaced_view.rviz'),
        description='Full path to the RVIZ config file to use.',
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        'use_robot_state_pub',
        default_value='True',
        description='Whether to start the robot state publisher',
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz', default_value='True', description='Whether to start RVIZ'
    )

    declare_use_navigation_cmd = DeclareLaunchArgument(
        'use_navigation',
        default_value='True',
        description='Whether to enable the Nav2 planning and control stack',
    )

    declare_staged_startup_cmd = DeclareLaunchArgument(
        'staged_startup',
        default_value='False',
        description='Start each robot stack after its transforms are ready.',
    )

    declare_use_simulator_cmd = DeclareLaunchArgument(
        'use_simulator',
        default_value='True',
        description='Whether to start the Gazebo simulation server',
    )

    declare_start_gazebo_cmd = DeclareLaunchArgument(
        'start_gazebo',
        default_value=LaunchConfiguration('use_simulator'),
        description='Alias for use_simulator: whether to start the Gazebo simulation server',
    )

    start_sim = PythonExpression([
        "str('", LaunchConfiguration('use_simulator'), "').lower() in ('true', '1') and ",
        "str('", LaunchConfiguration('start_gazebo'), "').lower() in ('true', '1')"
    ])

    has_clock = LaunchConfiguration('has_clock')
    declare_has_clock_cmd = DeclareLaunchArgument(
        'has_clock',
        default_value=start_sim,
        description='Whether to bridge the simulation clock to /clock (defaults to true if starting simulator)',
    )

    declare_gz_partition_cmd = DeclareLaunchArgument(
        'gz_partition',
        default_value=os.environ.get('GZ_PARTITION', 'sim'),
        description='Gazebo Transport partition name',
    )

    declare_robot_sdf_cmd = DeclareLaunchArgument(
        'robot_sdf',
        default_value=os.path.join(sim_dir, 'urdf', 'gz_waffle.sdf.xacro'),
        description='Full path to robot sdf file to spawn the robot in gazebo',
    )

    # Start Gazebo with plugin providing the robot spawning service
    world_sdf = tempfile.mktemp(prefix='nav2_', suffix='.sdf')
    world_sdf_xacro = ExecuteProcess(
        condition=IfCondition(start_sim),
        cmd=['xacro', '-o', world_sdf, ['headless:=', 'False'], world])
    start_gazebo_cmd = ExecuteProcess(
        condition=IfCondition(start_sim),
        cmd=['gz', 'sim', '-r', '-s', world_sdf],
        output='screen',
    )

    remove_temp_sdf_file = RegisterEventHandler(
        condition=IfCondition(start_sim),
        event_handler=OnShutdown(
            on_shutdown=[
                OpaqueFunction(function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))
            ]))

    robots_list = ParseMultiRobotPose('robots').value()

    # Define commands for launching the navigation instances
    bringup_cmd_group = []
    staged_groups = []
    for robot_index, robot_name in enumerate(robots_list):
        init_pose = robots_list[robot_name]
        namespace = robot_name + '/inner'

        def make_group(robot_autostart, condition, ready_node=None):
            actions = [
                LogInfo(
                    msg=[
                        'Launching namespace=',
                        robot_name,
                        ' init_pose=',
                        str(init_pose),
                    ]
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(launch_dir, 'rviz_launch.py')
                    ),
                    condition=IfCondition(use_rviz),
                    launch_arguments={
                        'namespace': TextSubstitution(text=namespace),
                        'use_namespace': 'True',
                        'rviz_config': rviz_config_file,
                        'robot_name': TextSubstitution(text=robot_name),
                    }.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(bringup_dir, 'launch', 'tb3_simulation_launch.py')
                    ),
                    launch_arguments={
                        'namespace': namespace,
                        'use_namespace': 'True',
                        'map': map_yaml_file,
                        'use_sim_time': 'True',
                        'params_file': params_file,
                        'autostart': robot_autostart,
                        'use_rviz': 'False',
                        'use_simulator': 'False',
                        'headless': 'False',
                        'use_robot_state_pub': use_robot_state_pub,
                        'use_navigation': use_navigation,
                        'clock_topic': PythonExpression([
                            "'/clock' if (str('",
                            has_clock,
                            "').lower() in ('true', '1') and ",
                            f"{robot_index} == 0) else '/{namespace}/clock'",
                        ]),
                        'x_pose': TextSubstitution(text=str(init_pose['x'])),
                        'y_pose': TextSubstitution(text=str(init_pose['y'])),
                        'z_pose': TextSubstitution(text=str(init_pose['z'])),
                        'roll': TextSubstitution(text=str(init_pose['roll'])),
                        'pitch': TextSubstitution(text=str(init_pose['pitch'])),
                        'yaw': TextSubstitution(text=str(init_pose['yaw'])),
                        'robot_name': TextSubstitution(text=robot_name),
                        'robot_sdf': robot_sdf,
                    }.items(),
                ),
            ]
            if ready_node is not None:
                actions.append(ready_node)
            return GroupAction(actions, condition=condition)

        bringup_cmd_group.append(
            make_group(autostart, UnlessCondition(staged_startup))
        )
        staged_init = Node(
            package='demo_world',
            executable='staged_nav2_init',
            arguments=[
                str(init_pose['x']),
                str(init_pose['y']),
                str(init_pose['yaw']),
            ],
            namespace=namespace,
            output='screen',
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        )
        staged_groups.append(
            make_group('False', IfCondition(staged_startup), staged_init)
        )

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(sim_dir, 'models'))
    set_env_vars_resources2 = AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            str(Path(os.path.join(sim_dir)).parent.resolve()))

    # Create the launch description and populate
    ld = LaunchDescription()
    ld.add_action(set_env_vars_resources)
    ld.add_action(set_env_vars_resources2)

    # Declare the launch options
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_navigation_cmd)
    ld.add_action(declare_staged_startup_cmd)
    ld.add_action(declare_use_simulator_cmd)
    ld.add_action(declare_start_gazebo_cmd)
    ld.add_action(declare_has_clock_cmd)
    ld.add_action(declare_gz_partition_cmd)
    ld.add_action(SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')))
    ld.add_action(declare_robot_sdf_cmd)

    # initial localization node
    for robot_name in robots_list:
        init_pose = robots_list[robot_name]
        namespace = robot_name + '/inner'
        ld.add_action(Node(
                      condition=UnlessCondition(staged_startup),
                      package='demo_world',
                      executable='set_init',
                      arguments=[str(init_pose['x']), str(init_pose['y']), str(init_pose['yaw'])],
                      namespace=namespace
                  ))

    # Add the actions to start gazebo, robots and simulations
    ld.add_action(world_sdf_xacro)
    ld.add_action(
        RegisterEventHandler(
            condition=IfCondition(start_sim),
            event_handler=OnProcessExit(
                target_action=world_sdf_xacro,
                on_exit=[start_gazebo_cmd],
            ),
        )
    )
    ld.add_action(remove_temp_sdf_file)

    ld.add_action(LogInfo(msg=['number_of_robots=', str(len(robots_list))]))

    ld.add_action(
        LogInfo(condition=IfCondition(log_settings), msg=['map yaml: ', map_yaml_file])
    )
    ld.add_action(
        LogInfo(condition=IfCondition(log_settings), msg=['params yaml: ', params_file])
    )
    ld.add_action(
        LogInfo(
            condition=IfCondition(log_settings),
            msg=['rviz config file: ', rviz_config_file],
        )
    )
    ld.add_action(
        LogInfo(
            condition=IfCondition(log_settings),
            msg=['using robot state pub: ', use_robot_state_pub],
        )
    )
    ld.add_action(
        LogInfo(condition=IfCondition(log_settings), msg=['autostart: ', autostart])
    )

    for cmd in bringup_cmd_group:
        ld.add_action(cmd)

    for group in staged_groups:
        ld.add_action(group)

    return ld
