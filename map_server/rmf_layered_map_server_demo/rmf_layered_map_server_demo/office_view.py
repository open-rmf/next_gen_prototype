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

"""Show the Gazebo scene and RMF route in RViz."""

from math import cos, sin

from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_prototype_msgs.msg import Plan
from visualization_msgs.msg import Marker, MarkerArray

from .replan_obstacle_demo import (
    _base_marker,
    _point,
    plan_signature,
    star_marker,
)


def _block(x, y, z, w, d, h, yaw, color):
    red, green, blue = (v / 255 for v in bytes.fromhex(color))
    marker = _base_marker(0, 'Scene', Marker.CUBE, (red, green, blue, 1.0))
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, z
    marker.pose.orientation.z, marker.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
    marker.scale.x, marker.scale.y, marker.scale.z = w, d, h
    return marker


def _show_scene(node, geometry):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    scene = node.create_publisher(MarkerArray, '/office/scene', qos)
    markers = []
    for name, x, y, yaw, w, d, h in geometry:
        if name == 'main_door':
            markers.append(_block(x, y, 0.72, w, d, 1.44, yaw, '238ba2'))
            for side in (-1, 1):
                for offset, z, width, height, color in (
                    (w / 4, 1.02, w / 2 - 0.2, 0.55, 'a8d7ea'),
                    (0.06, 0.68, 0.04, 0.33, 'ffd483'),
                ):
                    markers.append(_block(
                        x + side * offset * cos(yaw),
                        y + side * offset * sin(yaw),
                        z, width, d + 0.04, height, yaw, color,
                    ))
        elif name == 'parcel':
            markers.append(_block(x, y, h / 2, w, d, h, yaw, 'db9f59'))
            markers.append(_block(x, y, h / 2, 0.07, d + 0.01, h + 0.01, yaw, 'ffe0ad'))
        else:
            height = 1.14 if -3 < y < -1.9 else 0.08
            markers.append(_block(x, y, height / 2, w, d, height, yaw, 'c5d5de'))
            markers.append(_block(x, y, height, w, d + 0.01, 0.02, yaw, '50697b'))
    for i, marker in enumerate(markers):
        marker.id = i
    scene.publish(MarkerArray(markers=markers))

    def show_plan(msg):
        route = plan_signature(msg)
        if not route:
            scene.publish(MarkerArray(markers=markers))
            return
        path = _base_marker(0, 'Plan', Marker.LINE_STRIP, (0.0, 0.85, 0.0, 1.0))
        path.scale.x = 0.04
        path.points = [_point(x, y, 0.015) for x, y in route]
        goal = star_marker(1, 0.0, 0.0, color=(0.0, 0.72, 0.2, 1.0), namespace='Plan')
        goal.pose.position = path.points[-1]
        goal.scale.x = goal.scale.y = 0.27
        scene.publish(MarkerArray(markers=markers + [path, goal]))

    node.create_subscription(Plan, '/robot1/plan', show_plan, qos)
