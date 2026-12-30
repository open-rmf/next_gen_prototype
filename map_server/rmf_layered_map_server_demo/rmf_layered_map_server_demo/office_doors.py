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

from math import atan2, cos, dist, sin
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_prototype_msgs.msg import Plan
from visualization_msgs.msg import Marker, MarkerArray

from .replan_obstacle_demo import (
    _base_marker,
    _point,
    make_navigation_goal,
    plan_signature,
    star_marker,
)
from .scan_region_publisher import _edge, _load_level


_DOOR_COLOR = (0.14, 0.55, 0.64, 1.0)
_WINDOW_COLOR = (0.66, 0.84, 0.92, 1.0)
_HANDLE_COLOR = (1.0, 0.83, 0.51, 1.0)
_PARCEL_COLOR = (0.86, 0.62, 0.35, 1.0)
_WALL_COLOR = (0.77, 0.84, 0.87, 1.0)
_PLAN_COLOR = (0.0, 0.8, 0.1, 1.0)


def _office_blocks(site):
    level = _load_level(site, 'L1')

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


def _block(x, y, z, width, depth, height, yaw, color):
    marker = _base_marker(0, 'Scene', Marker.CUBE, color)
    marker.pose.position = _point(x, y, z)
    marker.pose.orientation.z, marker.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
    marker.scale.x, marker.scale.y, marker.scale.z = width, depth, height
    return marker


def _door_markers(x, y, yaw, width, depth):
    yield _block(x, y, 0.72, width, depth, 1.44, yaw, _DOOR_COLOR)
    for side in (-1, 1):
        dx, dy = side * cos(yaw), side * sin(yaw)
        yield _block(
            x + dx * width / 4, y + dy * width / 4, 1.02,
            width / 2 - 0.2, depth + 0.04, 0.55, yaw, _WINDOW_COLOR,
        )
        yield _block(
            x + dx * 0.06, y + dy * 0.06, 0.68,
            0.04, depth + 0.04, 0.33, yaw, _HANDLE_COLOR,
        )


def _show_scene(node):
    site = node.declare_parameter('site_file', '').value
    if not site:
        return

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    scene = node.create_publisher(MarkerArray, '/office/scene', qos)
    markers = []
    for name, x, y, yaw, width, depth, height in _office_blocks(site):
        if name == 'main_door':
            markers.extend(_door_markers(x, y, yaw, width, depth))
            continue
        if name == 'parcel':
            color = _PARCEL_COLOR
        else:
            # Cut away the surrounding walls to keep the robot visible.
            height = 1.14 if -3 < y < -1.9 else 0.08
            color = _WALL_COLOR
        markers.append(_block(x, y, height / 2, width, depth, height, yaw, color))

    for i, marker in enumerate(markers):
        marker.id = i
    scene.publish(MarkerArray(markers=markers))

    def show_plan(msg):
        route = plan_signature(msg)
        if not route:
            scene.publish(MarkerArray(markers=markers))
            return
        path = _base_marker(0, 'Plan', Marker.LINE_STRIP, _PLAN_COLOR)
        path.scale.x = 0.04
        path.points = [_point(x, y, 0.015) for x, y in route]
        goal = star_marker(1, 0.0, 0.0, color=_PLAN_COLOR, namespace='Plan')
        goal.pose.position = path.points[-1]
        goal.scale.x = goal.scale.y = 0.27
        scene.publish(MarkerArray(markers=markers + [path, goal]))

    node.create_subscription(Plan, '/robot1/plan', show_plan, qos)


def main():
    """Stop in front of main_door so the scan and map can be compared."""
    rclpy.init()
    node = rclpy.create_node('office_mission')
    client = ActionClient(node, NavigateToPose, '/robot1/navigate_to_pose')
    try:
        _show_scene(node)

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
