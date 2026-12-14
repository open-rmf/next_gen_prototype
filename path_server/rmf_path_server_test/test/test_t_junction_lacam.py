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

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from launch import LaunchDescription
import launch_ros
import launch_testing
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_prototype_msgs.msg import (
    Destination,
    DestinationConstraints,
    Participant,
    ParticipantList,
    Plan,
    Region,
    TargetRegion,
)
from rosgraph_msgs.msg import Clock


# Five-robot T-junction passing-siding swap matching demo_t_junction.launch.py:
#   robot_1: (-4, 0) -> ( 4, 0)
#   robot_2: (-3, 0) -> ( 3, 0)
#   robot_3: (-2, 0) -> ( 2, 0)
#   robot_4: ( 3, 0) -> (-3, 0)
#   robot_5: ( 4, 0) -> (-4, 0)
ROBOT_SCENARIO = [
    ('robot_1', (-4.0, 0.0), 0.0, (4.0, 0.0)),
    ('robot_2', (-3.0, 0.0), 0.0, (3.0, 0.0)),
    ('robot_3', (-2.0, 0.0), 0.0, (2.0, 0.0)),
    ('robot_4', (3.0, 0.0), math.pi, (-3.0, 0.0)),
    ('robot_5', (4.0, 0.0), math.pi, (-4.0, 0.0)),
]


@pytest.mark.launch_test
def generate_test_description():
    site_file = os.path.join(
        get_package_share_directory('rmf_path_server_demo'),
        'maps',
        't_junction.site.json',
    )

    path_server = launch_ros.actions.Node(
        package='rmf_navmesh_path_server',
        executable='rmf_navmesh_path_server',
        output='screen',
        parameters=[{'site_file': site_file}],
    )

    plan_executor = launch_ros.actions.Node(
        package='rmf_plan_executor',
        executable='rmf_plan_executor',
        output='screen',
    )

    robot_sims = []
    for name, (sx, sy), yaw, _goal in ROBOT_SCENARIO:
        robot_sims.append(
            launch_ros.actions.Node(
                package='rmf_mock_robot_sim',
                executable='rmf_mock_robot_sim',
                name=f'{name}_sim',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'robot_name': name,
                    'speed': 1.0,
                    'update_rate': 10.0,
                    'initial_x': sx,
                    'initial_y': sy,
                    'initial_yaw': yaw,
                    'publish_discovery': False,
                    'site_file': site_file,
                }],
            )
        )

    return LaunchDescription([
        path_server,
        plan_executor,
        *robot_sims,
        launch_testing.actions.ReadyToTest(),
    ]), {
        'path_server': path_server,
        'plan_executor': plan_executor,
    }


class TestTJunctionLacam(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_t_junction_lacam_node')

    def tearDown(self):
        self.node.destroy_node()

    def create_destination(self, session_id, gx, gy, size=1.0):
        half = size / 2.0
        msg = Destination()
        msg.session.uuid = [session_id] * 16
        constraint = DestinationConstraints()
        target_region = TargetRegion()
        target_region.region.hint = Region.HINT_AXIS_ALIGNED_RECTANGLE
        target_region.region.points = [
            float(gx - half),
            float(gy - half),
            float(gx + half),
            float(gy + half),
        ]
        constraint.regions.append(target_region)
        msg.constraints = constraint
        return msg

    def create_t_junction_map_msg(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = 1.0
        msg.info.width = 11
        msg.info.height = 7
        msg.info.origin.position.x = -5.5
        msg.info.origin.position.y = -1.5
        msg.info.origin.orientation.w = 1.0

        data = [100] * (11 * 7)
        # Main stem: y=0 (iy=1), x in [-4..4] (ix in 1..9)
        for ix in range(1, 10):
            data[1 * 11 + ix] = 0
        # Side spur: x=0 (ix=5), y in [1..4] (iy in 2..5)
        for iy in range(2, 6):
            data[iy * 11 + 5] = 0
        msg.data = data
        return msg

    def test_five_robots_swap_at_t_junction_with_lacam(self):
        robot_names = [entry[0] for entry in ROBOT_SCENARIO]
        goals = {entry[0]: entry[3] for entry in ROBOT_SCENARIO}
        positions = {name: [] for name in robot_names}
        latest_odom_stamp_ns = {}
        plans = {name: [] for name in robot_names}
        collisions = []
        min_distance = float('inf')

        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        discovery_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        clock_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        clock_pub = self.node.create_publisher(Clock, '/clock', qos_profile=clock_qos)
        sim_time_ns = 1_000_000_000  # start at t = 1.0s

        def advance_sim_clock(dt_sec):
            nonlocal sim_time_ns
            sim_time_ns += int(round(dt_sec * 1e9))
            clock_msg = Clock()
            clock_msg.clock = TimeMsg(
                sec=sim_time_ns // 1_000_000_000,
                nanosec=sim_time_ns % 1_000_000_000,
            )
            clock_pub.publish(clock_msg)

        def check_collisions():
            nonlocal min_distance
            for i, name_a in enumerate(robot_names):
                if not positions[name_a]:
                    continue
                ax, ay = positions[name_a][-1]
                ta = latest_odom_stamp_ns.get(name_a)
                for name_b in robot_names[i + 1:]:
                    if not positions[name_b]:
                        continue
                    tb = latest_odom_stamp_ns.get(name_b)
                    # Only compare poses from roughly the same simulation time
                    if ta is not None and tb is not None and abs(ta - tb) > 200_000_000:
                        continue
                    bx, by = positions[name_b][-1]
                    dist = math.hypot(ax - bx, ay - by)
                    if dist < min_distance:
                        min_distance = dist
                    if dist < 0.85:
                        collisions.append(
                            (sim_time_ns / 1e9, name_a, (ax, ay), name_b, (bx, by), dist)
                        )

        def make_odom_cb(robot_name):
            def cb(msg):
                pos = msg.pose.pose.position
                positions[robot_name].append((pos.x, pos.y))
                stamp = msg.header.stamp
                latest_odom_stamp_ns[robot_name] = (
                    stamp.sec * 1_000_000_000 + stamp.nanosec
                )
            return cb

        def drain_callbacks(max_spins=64):
            for _ in range(max_spins):
                rclpy.spin_once(self.node, timeout_sec=0.0)

        def make_plan_cb(robot_name):
            def cb(msg):
                plans[robot_name].append(msg)
                print(
                    f'[{robot_name}] received plan v{msg.plan_id.plan_version} '
                    f'with {len(msg.waypoints)} waypoints'
                )
            return cb

        dest_pubs = {}
        for name in robot_names:
            self.node.create_subscription(
                Odometry, f'{name}/odom', make_odom_cb(name), 10
            )
            self.node.create_subscription(
                Plan, f'{name}/plan', make_plan_cb(name), qos_profile=transient_qos
            )
            dest_pubs[name] = self.node.create_publisher(
                Destination, f'{name}/destination', qos_profile=transient_qos
            )

        map_pub = self.node.create_publisher(
            OccupancyGrid, '/map', qos_profile=transient_qos
        )
        discovery_pub = self.node.create_publisher(
            ParticipantList, '/destination/discovery', qos_profile=discovery_qos
        )

        discovery_msg = ParticipantList()
        for name in robot_names:
            p = Participant()
            p.name = name
            p.components = []
            discovery_msg.participants.append(p)

        map_msg = self.create_t_junction_map_msg()

        # Wait until all 5 mock robots have published initial odometry on the sim clock
        # and discovery/map subscriptions have settled.
        settle_deadline = time.time() + 10.0
        while time.time() < settle_deadline:
            advance_sim_clock(0.05)
            map_pub.publish(map_msg)
            discovery_pub.publish(discovery_msg)
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if all(positions[name] for name in robot_names):
                break
            time.sleep(0.01)

        # Give path_server and plan_executor a brief window to receive initial progress
        for _ in range(15):
            advance_sim_clock(0.05)
            map_pub.publish(map_msg)
            discovery_pub.publish(discovery_msg)
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.01)

        # Dispatch all 5 destinations
        for idx, (name, _start, _yaw, (gx, gy)) in enumerate(ROBOT_SCENARIO, start=1):
            dest_pubs[name].publish(self.create_destination(idx, gx, gy))

        # Drive the simulation clock faster than real time (0.1s sim per tick)
        run_start = time.time()
        wall_deadline = run_start + 120.0
        reached = {name: False for name in robot_names}
        while time.time() < wall_deadline:
            advance_sim_clock(0.1)
            rclpy.spin_once(self.node, timeout_sec=0.005)
            drain_callbacks()
            check_collisions()

            for name in robot_names:
                if positions[name]:
                    x, y = positions[name][-1]
                    gx, gy = goals[name]
                    if math.hypot(x - gx, y - gy) < 0.25:
                        reached[name] = True

            if all(reached.values()):
                drain_callbacks()
                break

        elapsed_wall = time.time() - run_start
        print(
            f'T-junction swap finished in {elapsed_wall:.2f}s wall '
            f'({sim_time_ns / 1e9:.1f}s sim), min_distance={min_distance:.3f}m'
        )

        for name in robot_names:
            self.assertTrue(
                plans[name],
                f'{name} never received a Plan from rmf_navmesh_path_server',
            )
            last_pos = positions[name][-1] if positions[name] else None
            self.assertTrue(
                reached[name],
                f'{name} did not reach goal {goals[name]}; last pos: {last_pos}',
            )

        self.assertEqual(
            len(collisions),
            0,
            f'Collision detected! Min distance={min_distance:.3f}m, '
            f'first collision={collisions[0] if collisions else None}',
        )
