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

"""Open the Gazebo door between two RMF navigation goals."""

import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from .replan_obstacle_demo import make_navigation_goal


def main():
    """Approach the door and wait for both panels to open before crossing."""
    rclpy.init()
    node = rclpy.create_node('office_mission')
    client = ActionClient(node, NavigateToPose, '/robot1/navigate_to_pose')
    angles = {}
    targets = {}
    for side in ('left', 'right'):
        targets[side] = node.create_publisher(Float64, f'/{side}/target', 5)
        node.create_subscription(
            JointState,
            f'/{side}/state',
            lambda m, side=side: angles.update({side: m.position[0]}),
            5,
        )

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def drive(y):
        future = client.send_goal_async(make_navigation_goal(13.13, y))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or not future.result().accepted:
            raise RuntimeError('RMF rejected the navigation goal')
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=45.0)
        if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Navigation to (13.13, {y}) failed')

    try:
        if not client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('RMF navigation server unavailable')
        spin(2)
        node.get_logger().info('Approaching main_door')
        drive(-3.73)
        node.get_logger().info('Waiting at the closed door')
        spin(3)
        node.get_logger().info('Opening main_door')
        for _ in range(100):
            targets['left'].publish(Float64(data=1.57))
            targets['right'].publish(Float64(data=-1.57))
            spin(0.1)
            if angles.get('left', 0) > 1.5 and angles.get('right', 0) < -1.5:
                break
        else:
            raise RuntimeError(f'Door did not open. Hinge feedback {angles}')
        spin(0.8)
        node.get_logger().info('Driving through main_door')
        drive(-1.1)
        node.get_logger().info('Goal reached')
        spin(3)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
