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

"""Display the live occupancy grids and the Gazebo hinge positions in RViz."""

import json
from functools import partial
from math import cos, sin

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rmf_prototype_msgs.msg import Plan
from sensor_msgs.msg import Image as RosImage
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from rmf_layered_map_server_demo.replan_obstacle_demo import (
    plan_signature,
    star_marker,
    yaw_from_odometry,
)


def _block(x, y, z, w, d, h, yaw, color):
    m = Marker(type=Marker.CUBE)
    m.header.frame_id = 'map'
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.pose.orientation.z, m.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
    m.scale.x, m.scale.y, m.scale.z = w, d, h
    m.color.r, m.color.g, m.color.b = [v / 255 for v in bytes.fromhex(color)]
    m.color.a = 1.0
    return m


class _OfficeView(Node):
    def __init__(self):
        super().__init__('office_view')
        world = self.declare_parameter('geometry_file', '').value
        compare = self.declare_parameter('compare', True).value
        with open(world, encoding='utf-8') as stream:
            self.geometry = json.load(stream)
        self.status = 'Starting Nav2'
        self.route = []
        self.robot = None
        self.angles = {}
        self.grids = {}
        self.scene = self.create_publisher(MarkerArray, '/office/scene', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Plan, '/robot1/plan', self._plan, qos)
        if compare:
            try:
                self.font = ImageFont.truetype('DejaVuSans.ttf', 20)
                self.bold = ImageFont.truetype('DejaVuSans-Bold.ttf', 25)
            except OSError:
                self.font = ImageFont.load_default(size=20)
                self.bold = ImageFont.load_default(size=25)
            self.images = [
                self.create_publisher(RosImage, '/office/' + k, 1)
                for k in ('unfiltered', 'filtered')
            ]
            for topic in ('/robot1/inner/map', '/baseline/map', '/map'):
                self.create_subscription(OccupancyGrid, topic, partial(self._grid, topic), qos)
        for side in ('left', 'right'):
            self.create_subscription(
                JointState,
                f'/{side}/state',
                lambda m, side=side: self.angles.update({side: m.position[0]}),
                1,
            )
        self.create_subscription(Odometry, '/robot1/odom', self._odometry, 1)
        self.create_subscription(
            String, '/office/status', lambda m: setattr(self, 'status', m.data), 1
        )
        self.create_timer(0.1, self._draw)

    def _plan(self, msg):
        self.route = plan_signature(msg)

    def _odometry(self, msg):
        p = msg.pose.pose.position
        self.robot = (p.x, p.y, yaw_from_odometry(msg))

    def _grid(self, topic, msg):
        info = msg.info
        data = np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.grids[topic] = data[::-1]
        self.origin = info.origin.position
        self.res = info.resolution

    def _image(self, index, topic):
        # All three grids use the same origin and resolution.
        static = self.grids['/robot1/inner/map']
        grid = self.grids[topic]
        y, x = np.nonzero((grid > 50) & (static <= 50))
        xs = self.origin.x + (x + 0.5) * self.res
        ys = self.origin.y + (grid.shape[0] - y - 0.5) * self.res
        door = ((xs > 12.28) & (xs < 13.98) & (abs(ys + 2.58) < 0.13)).sum()
        carton = ((abs(xs - 14.18) < 0.32) & (abs(ys + 3.32) < 0.32)).sum()
        colors = np.full((*grid.shape, 3), [244, 248, 250], dtype=np.uint8)
        colors[static > 50] = (49, 71, 86)
        colors[y, x] = (222, 63, 27)
        # Crop the same 5.5 m by 3.5 m window from each live grid.
        panel = Image.new('RGB', (550, 460), '#edf3f6')
        left = round((9.9 - self.origin.x) / self.res)
        top = grid.shape[0] - round((-0.70 - self.origin.y) / self.res)
        crop = Image.fromarray(colors[top : top + 70, left : left + 110])
        panel.paste(crop.resize((550, 352), Image.Resampling.NEAREST), (0, 57))
        draw = ImageDraw.Draw(panel)
        px, py, yaw = self.robot
        u, v = (px - 9.9) * 100, 57 + (-0.70 - py) * 352 / 3.5
        draw.polygon(
            [(u + 23 * cos(yaw + a), v - 23 * sin(yaw + a)) for a in (0, 2.46, -2.46)],
            fill='#0077bd',
        )
        if self.angles.get('left', 0.0) < 0.1:
            draw.text((323, 203), 'main_door', font=self.font, anchor='mm', fill='#183347')
        else:
            draw.text((481, 123), 'Office', font=self.font, anchor='mm', fill='#183347')
        if carton:
            draw.text((477, 320), 'Box', font=self.font, anchor='mm', fill='#183347')
        draw.rectangle((0, 0, 550, 56), fill=['#1c374b', '#00675e'][index])
        draw.text(
            (15, 27),
            ['Filter off', 'Ignore doors'][index],
            font=self.bold,
            fill='white',
            anchor='lm',
        )
        draw.text(
            (535, 28),
            f'{door} doorway cell' + ('s' if door != 1 else ''),
            font=self.font,
            fill='white',
            anchor='rm',
        )
        draw.text(
            (275, 433),
            self.status if index else 'Red cells show new obstacles',
            font=self.font,
            anchor='mm',
            fill='#16374b',
        )
        self.images[index].publish(
            RosImage(width=550, height=460, encoding='rgb8', step=1650, data=panel.tobytes())
        )

    def _draw(self):
        markers = [_block(13.0, -3.0, -0.04, 12.0, 9.0, 0.06, 0.0, 'edf2f3')]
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
            path = Marker(type=Marker.LINE_STRIP)
            path.header.frame_id = 'map'
            path.pose.orientation.w = 1.0
            path.color.g, path.color.a = 0.85, 1.0
            path.scale.x = 0.04
            path.points = [Point(x=float(x), y=float(y), z=0.015) for x, y in self.route]
            markers.append(path)
            x, y = self.route[-1]
            goal = star_marker(0, 0.0, 0.0, color=(0.0, 0.72, 0.2, 1.0))
            goal.pose.position.x, goal.pose.position.y = float(x), float(y)
            goal.scale.x = goal.scale.y = 0.27
            markers.append(goal)
        for i, marker in enumerate(markers):
            marker.id = i
        self.scene.publish(MarkerArray(markers=markers))
        if self.robot and len(self.grids) == 3:
            for index, topic in enumerate(('/baseline/map', '/map')):
                self._image(index, topic)


def main():
    """Show live robot, plan and map data in RViz."""
    rclpy.init()
    view = _OfficeView()
    try:
        rclpy.spin(view)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        view.destroy_node()
        rclpy.try_shutdown()
