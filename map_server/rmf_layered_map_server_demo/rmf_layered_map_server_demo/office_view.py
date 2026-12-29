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

import json
from math import cos, sin

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_prototype_msgs.msg import Plan
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from .replan_obstacle_demo import (
    _base_marker,
    _point,
    plan_signature,
    star_marker,
)


def _block(x, y, z, w, d, h, yaw, color):
    m = Marker(type=Marker.CUBE)
    m.header.frame_id = 'map'
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.pose.orientation.z, m.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
    m.scale.x, m.scale.y, m.scale.z = w, d, h
    m.color.r, m.color.g, m.color.b = [v / 255 for v in bytes.fromhex(color)]
    m.color.a = 1.0
    m.ns = 'Scene'
    return m


class _OfficeView(Node):
    def __init__(self):
        super().__init__('office_view')
        world = self.declare_parameter('geometry_file', '').value
        with open(world, encoding='utf-8') as stream:
            self.geometry = json.load(stream)

        self.route = []
        self.angles = {}
        self.scene = self.create_publisher(MarkerArray, '/office/scene', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Plan, '/robot1/plan', self._plan, qos)
        for side in ('left', 'right'):
            self.create_subscription(
                JointState,
                f'/{side}/state',
                lambda m, side=side: self.angles.update({side: m.position[0]}),
                1,
            )
        self.create_timer(0.1, self._draw)

    def _plan(self, msg):
        self.route = plan_signature(msg)

    def _draw(self):
        markers = []
        for name, x, y, yaw, w, d, h in self.geometry:
            if name in ('left', 'right'):
                yaw += self.angles.get(name, 0.0)

                def panel(along, across, z, width, depth, height, color):
                    markers.append(
                        _block(
                            x + along * cos(yaw) - across * sin(yaw),
                            y + along * sin(yaw) + across * cos(yaw),
                            z,
                            width,
                            depth,
                            height,
                            yaw,
                            color,
                        )
                    )

                sign = 1 if name == 'left' else -1
                panel(w / 2 + 0.055, 0.0, 0.72, w, d, 1.44, '238ba2')
                panel(w / 2 + 0.055, -sign * 0.03, 1.02, w - 0.16, 0.02, 0.55, 'a8d7ea')
                panel(w - 0.04, -sign * 0.06, 0.68, 0.04, 0.07, 0.33, 'ffd483')
            elif name == 'parcel':
                markers.append(_block(x, y, h / 2, w, d, h, yaw, 'db9f59'))
                markers.append(_block(x, y, h / 2, 0.07, d + 0.01, h + 0.01, yaw, 'ffe0ad'))
            else:
                height = 1.14 if -3 < y < -1.9 else 0.08
                markers.append(_block(x, y, height / 2, w, d, height, yaw, 'c5d5de'))
                markers.append(_block(x, y, height, w, d + 0.01, 0.02, yaw, '50697b'))
        if self.route:
            path = _base_marker(0, 'Plan', Marker.LINE_STRIP, (0.0, 0.85, 0.0, 1.0))
            path.scale.x = 0.04
            path.points = [_point(x, y, 0.015) for x, y in self.route]
            markers.append(path)
            x, y = self.route[-1]
            goal = star_marker(0, 0.0, 0.0, color=(0.0, 0.72, 0.2, 1.0), namespace='Plan')
            goal.pose.position.x, goal.pose.position.y = float(x), float(y)
            goal.scale.x = goal.scale.y = 0.27
            markers.append(goal)
        for i, marker in enumerate(markers):
            marker.id = i
        self.scene.publish(MarkerArray(markers=markers))


def main():
    """Show the live Gazebo scene and RMF plan in RViz."""
    rclpy.init()
    view = _OfficeView()
    try:
        rclpy.spin(view)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        view.destroy_node()
        rclpy.try_shutdown()
