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

import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient

from .replan_obstacle_demo import make_navigation_goal


def main():
    """Stop in front of main_door so the scan and map can be compared."""
    rclpy.init()
    node = rclpy.create_node('office_mission')
    client = ActionClient(node, NavigateToPose, '/robot1/navigate_to_pose')
    try:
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
