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

"""Send one RMF navigation goal in front of the closed Office door."""

from math import atan2, dist
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient

from .office_view import _show_scene
from .replan_obstacle_demo import make_navigation_goal
from .scan_region_publisher import _edge, _load_level


def _office_blocks(level):
    def segment(name, a, b, depth):
        return (
            name,
            (a[0] + b[0]) / 2,
            (a[1] + b[1]) / 2,
            atan2(b[1] - a[1], b[0] - a[0]),
            dist(a, b),
            depth,
            2.0,
        )

    for key, wall in level['walls'].items():
        yield segment('wall_' + key, *_edge(level, wall, 'Wall'), depth=0.09)
    door = next(d for d in level['doors'].values() if d['name'] == 'main_door')
    yield segment('main_door', *_edge(level, door, 'Door'), depth=0.05)
    yield 'parcel', 14.18, -3.32, 0.0, 0.42, 0.42, 0.5


def main():
    """Stop in front of main_door so the scan and map can be compared."""
    rclpy.init()
    node = rclpy.create_node('office_mission')
    client = ActionClient(node, NavigateToPose, '/robot1/navigate_to_pose')
    try:
        site = node.declare_parameter('site_file', '').value
        if site:
            _show_scene(node, _office_blocks(_load_level(site, 'L1')))

        if not client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('RMF navigation server unavailable')

        node.get_logger().info('Approaching main_door')
        future = client.send_goal_async(make_navigation_goal(13.13, -3.73))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or not future.result().accepted:
            raise RuntimeError('RMF rejected the navigation goal')

        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=45.0)
        if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('Navigation to main_door failed')

        node.get_logger().info('Goal reached. Stopped in front of main_door.')
        time.sleep(5.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
