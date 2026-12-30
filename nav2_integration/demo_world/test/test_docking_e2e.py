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

import json
import math
import os
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import launch_ros.actions
import launch_testing.actions
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav2_msgs.msg import Costmap
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_prototype_msgs.msg import (
    DestinationConstraints,
    Error as RmfError,
    GraphElementKey,
    Plan,
    PlanError,
    Progress,
    Region,
    SafeZone,
    TargetNode,
    TargetOrientation,
    TargetRegion,
    Waypoint,
)
from std_msgs.msg import Header

TEST_DOMAIN_ID = 50
os.environ['ROS_DOMAIN_ID'] = str(TEST_DOMAIN_ID)

MINIMAL_DOCK_SITE = {
    'format_version': '0.1',
    'properties': {'name': 'mock_dock_site'},
    'levels': {
        '1': {
            'properties': {'name': 'L1', 'elevation': 0.0},
            'anchors': {
                '21': {'Translate2D': [-1.0, 1.0]},
                '30': {'Translate2D': [-1.0, 2.0]},
            },
        }
    },
    'navigation': {
        'guided': {
            'graphs': {'100': {'name': 'default', 'color': [0.1, 0.5, 0.9]}},
            'ranking': [100],
            'lanes': {
                '101': {'anchors': [21, 30], 'graphs': {'Only': [100]}},
            },
            'locations': {
                '210': {
                    'anchor': 30,
                    'name': 'dock_north_1',
                    'tags': [],
                    'graphs': 'All',
                },
            },
        }
    },
}

_SITE_FILE = tempfile.NamedTemporaryFile(
    mode='w',
    suffix='.site.json',
    prefix='test_docking_e2e_',
    delete=False,
)
json.dump(MINIMAL_DOCK_SITE, _SITE_FILE)
_SITE_FILE.close()


@pytest.mark.launch_test
def generate_test_description():
    nav2_traffic_config = os.path.join(
        get_package_share_directory('rmf_nav2_traffic'),
        'config',
        'config.yaml',
    )

    nav2_traffic = launch_ros.actions.Node(
        package='rmf_nav2_traffic',
        executable='nav2_traffic',
        output='screen',
        arguments=['--config', nav2_traffic_config],
        parameters=[{'site_file': _SITE_FILE.name}],
    )

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(TEST_DOMAIN_ID)),
        nav2_traffic,
        launch_testing.actions.ReadyToTest(),
    ]), {
        'nav2_traffic': nav2_traffic,
    }


class TestDockingE2E(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init(domain_id=TEST_DOMAIN_ID)

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()
        if os.path.exists(_SITE_FILE.name):
            os.unlink(_SITE_FILE.name)

    def setUp(self):
        self.node = rclpy.create_node('test_docking_e2e_node')
        self.cb_group = ReentrantCallbackGroup()
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

    def tearDown(self):
        self.executor.shutdown()
        self.spin_thread.join(timeout=2.0)
        self.node.destroy_node()

    def make_amcl_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def make_safe_zone(
        self,
        session_byte,
        plan_version,
        safe_zone_version,
        x,
        y,
        yaw,
        last_wp,
        target_wp,
        progress,
        node_name=None,
    ):
        msg = SafeZone()
        msg.id.plan_id.destination_session.uuid = [session_byte] * 16
        msg.id.plan_id.plan_version = plan_version
        msg.id.safe_zone_version = safe_zone_version

        target_region = TargetRegion()
        target_region.tolerance = 0.25
        target_region.region.hint = Region.HINT_POINT
        target_region.region.points = [float(x), float(y)]
        orientation = TargetOrientation()
        orientation.orientation_radians = float(yaw)
        orientation.tolerance_radians = 0.25
        target_region.orientations.append(orientation)

        constraints = DestinationConstraints()
        constraints.regions.append(target_region)
        if node_name is not None:
            target_node = TargetNode()
            target_node.key = GraphElementKey()
            target_node.key.name = [node_name]
            constraints.nodes.append(target_node)
        msg.incremental_target = constraints

        msg.target_waypoint = [int(target_wp)]
        msg.last_waypoint = int(last_wp)
        msg.target_progress = float(progress)
        return msg

    def make_undock_plan(self, session_byte, plan_version):
        plan = Plan()
        plan.plan_id.destination_session.uuid = [session_byte] * 16
        plan.plan_id.plan_version = plan_version

        wp0 = Waypoint()
        wp0.position = [-1.0, 2.0]
        wp0.progress = 0.0
        dock_node = TargetNode()
        dock_node.key = GraphElementKey()
        dock_node.key.name = ['dock_north_1']
        wp0.arrival_constraints.nodes.append(dock_node)

        wp1 = Waypoint()
        wp1.position = [-1.0, 1.0]
        wp1.progress = 1.0

        plan.waypoints = [wp0, wp1]
        return plan

    def test_dock_and_undock_success_and_failure(self):
        nav_goals = []
        dock_goals = []
        undock_goals = []
        received_progress = []
        received_errors = []

        dock_should_fail = threading.Event()
        undock_should_fail = threading.Event()

        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        amcl_pub = self.node.create_publisher(
            PoseWithCovarianceStamped,
            'robot0/inner/amcl_pose',
            qos_profile=transient_qos,
        )

        def nav_execute_cb(goal_handle):
            pos = goal_handle.request.pose.pose.position
            nav_goals.append((pos.x, pos.y))
            goal_handle.succeed()
            return NavigateToPose.Result()

        def dock_execute_cb(goal_handle):
            dock_goals.append(goal_handle.request)
            result = DockRobot.Result()
            if dock_should_fail.is_set():
                result.success = False
                result.error_code = 905
                result.error_msg = 'mock dock failure'
                goal_handle.abort()
                return result
            amcl_pub.publish(self.make_amcl_pose(-1.0, 2.0, math.pi / 2.0))
            time.sleep(0.2)
            result.success = True
            goal_handle.succeed()
            return result

        def undock_execute_cb(goal_handle):
            undock_goals.append(goal_handle.request)
            result = UndockRobot.Result()
            if undock_should_fail.is_set():
                result.success = False
                result.error_code = 906
                result.error_msg = 'mock undock failure'
                goal_handle.abort()
                return result
            amcl_pub.publish(self.make_amcl_pose(-1.0, 1.0, math.pi / 2.0))
            time.sleep(0.2)
            result.success = True
            goal_handle.succeed()
            return result

        nav_server = ActionServer(
            self.node,
            NavigateToPose,
            'robot0/inner/navigate_to_pose',
            execute_callback=nav_execute_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        dock_server = ActionServer(
            self.node,
            DockRobot,
            'robot0/inner/dock_robot',
            execute_callback=dock_execute_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        undock_server = ActionServer(
            self.node,
            UndockRobot,
            'robot0/inner/undock_robot',
            execute_callback=undock_execute_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )

        costmap_ack_pub = self.node.create_publisher(
            Header,
            'robot0/inner/global_costmap/plan/costmap_updated',
            qos_profile=transient_qos,
        )
        self.node.create_subscription(
            Costmap,
            'robot0/inner/global_costmap/plan/costmap',
            lambda msg: costmap_ack_pub.publish(msg.header),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )
        self.node.create_subscription(
            Progress,
            'robot0/plan/progress',
            lambda msg: received_progress.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )
        self.node.create_subscription(
            PlanError,
            'robot0/plan/error',
            lambda msg: received_errors.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )

        safe_zone_pub = self.node.create_publisher(
            SafeZone,
            'robot0/plan/safe_zone',
            qos_profile=transient_qos,
        )
        plan_pub = self.node.create_publisher(
            Plan,
            'robot0/plan',
            qos_profile=transient_qos,
        )

        # Allow discovery and seed initial AMCL pose at staging (-1.0, 1.0, pi/2).
        time.sleep(2.0)
        amcl_pub.publish(self.make_amcl_pose(-1.0, 1.0, math.pi / 2.0))
        time.sleep(0.5)

        try:
            # 1. DockRobot success
            plan_dock_ok = Plan()
            plan_dock_ok.plan_id.destination_session.uuid = [1] * 16
            plan_dock_ok.plan_id.plan_version = 1
            plan_pub.publish(plan_dock_ok)
            sz_dock_ok = self.make_safe_zone(
                session_byte=1,
                plan_version=1,
                safe_zone_version=1,
                x=-1.0,
                y=2.0,
                yaw=math.pi / 2.0,
                last_wp=1,
                target_wp=2,
                progress=2.0,
                node_name='dock_north_1',
            )
            safe_zone_pub.publish(sz_dock_ok)

            deadline = time.time() + 10.0
            while time.time() < deadline:
                if (
                    len(dock_goals) == 1
                    and any(
                        p.plan_id.destination_session.uuid[0] == 1
                        and p.reached_waypoint == 2
                        for p in received_progress
                    )
                ):
                    break
                time.sleep(0.1)

            self.assertEqual(len(dock_goals), 1, 'Expected 1 DockRobot goal')
            self.assertEqual(len(nav_goals), 0, 'Docking should not invoke NavigateToPose')
            self.assertTrue(
                any(
                    p.plan_id.destination_session.uuid[0] == 1
                    and p.reached_waypoint == 2
                    for p in received_progress
                ),
                'Expected Progress to reach waypoint 2 after DockRobot succeeded',
            )
            self.assertEqual(len(received_errors), 0, 'Unexpected PlanError on DockRobot success')

            # 2. UndockRobot success (robot is now docked at dock_north_1)
            plan_undock_ok = Plan()
            plan_undock_ok.plan_id.destination_session.uuid = [2] * 16
            plan_undock_ok.plan_id.plan_version = 1
            plan_pub.publish(plan_undock_ok)
            sz_undock_ok = self.make_safe_zone(
                session_byte=2,
                plan_version=1,
                safe_zone_version=1,
                x=-1.0,
                y=1.0,
                yaw=math.pi / 2.0,
                last_wp=0,
                target_wp=1,
                progress=1.0,
            )
            safe_zone_pub.publish(sz_undock_ok)

            deadline = time.time() + 10.0
            while time.time() < deadline:
                if (
                    len(undock_goals) == 1
                    and any(
                        p.plan_id.destination_session.uuid[0] == 2
                        and p.reached_waypoint == 1
                        for p in received_progress
                    )
                ):
                    break
                time.sleep(0.1)

            self.assertEqual(len(undock_goals), 1, 'Expected 1 UndockRobot goal')
            self.assertTrue(
                any(
                    p.plan_id.destination_session.uuid[0] == 2
                    and p.reached_waypoint == 1
                    for p in received_progress
                ),
                'Expected Progress to reach waypoint 1 after UndockRobot succeeded',
            )
            self.assertEqual(
                len(received_errors),
                0,
                'Unexpected PlanError on UndockRobot success',
            )

            # 3. DockRobot failure -> CODE_UNSPECIFIED_ERROR, MODE_IDLE, and no retry/replan loop
            dock_should_fail.set()
            plan_dock_fail = Plan()
            plan_dock_fail.plan_id.destination_session.uuid = [3] * 16
            plan_dock_fail.plan_id.plan_version = 1
            plan_pub.publish(plan_dock_fail)
            sz_dock_fail = self.make_safe_zone(
                session_byte=3,
                plan_version=1,
                safe_zone_version=1,
                x=-1.0,
                y=2.0,
                yaw=math.pi / 2.0,
                last_wp=1,
                target_wp=2,
                progress=2.0,
                node_name='dock_north_1',
            )
            safe_zone_pub.publish(sz_dock_fail)

            deadline = time.time() + 10.0
            while time.time() < deadline:
                if len(received_errors) >= 1:
                    break
                time.sleep(0.1)

            self.assertEqual(len(received_errors), 1, 'Expected PlanError on DockRobot failure')
            self.assertEqual(
                received_errors[-1].error.code,
                RmfError.CODE_UNSPECIFIED_ERROR,
                'DockRobot failure must publish CODE_UNSPECIFIED_ERROR (no replan)',
            )
            self.assertEqual(received_errors[-1].plan_id.destination_session.uuid[0], 3)

            # Confirm no retry / replan loop occurs and progress transitions to MODE_IDLE.
            time.sleep(1.0)
            self.assertEqual(len(dock_goals), 2, 'DockRobot failure must not trigger retry loop')
            self.assertEqual(len(received_errors), 1)
            session3_progress = [
                p for p in received_progress
                if p.plan_id.destination_session.uuid[0] == 3
            ]
            self.assertTrue(session3_progress, 'Expected Progress updates for session 3')
            self.assertEqual(session3_progress[-1].mode, Progress.MODE_IDLE)

            # 4. UndockRobot failure -> CODE_UNSPECIFIED_ERROR, MODE_IDLE, and no retry/replan loop
            undock_should_fail.set()
            amcl_pub.publish(self.make_amcl_pose(-1.0, 2.0, math.pi / 2.0))
            plan_pub.publish(self.make_undock_plan(session_byte=4, plan_version=1))
            time.sleep(0.3)
            sz_undock_fail = self.make_safe_zone(
                session_byte=4,
                plan_version=1,
                safe_zone_version=1,
                x=-1.0,
                y=1.0,
                yaw=math.pi / 2.0,
                last_wp=0,
                target_wp=1,
                progress=1.0,
            )
            safe_zone_pub.publish(sz_undock_fail)

            deadline = time.time() + 10.0
            while time.time() < deadline:
                if len(received_errors) >= 2:
                    break
                time.sleep(0.1)

            self.assertEqual(len(received_errors), 2, 'Expected PlanError on UndockRobot failure')
            self.assertEqual(
                received_errors[-1].error.code,
                RmfError.CODE_UNSPECIFIED_ERROR,
                'UndockRobot failure must publish CODE_UNSPECIFIED_ERROR (no replan)',
            )
            self.assertEqual(received_errors[-1].plan_id.destination_session.uuid[0], 4)

            time.sleep(1.0)
            self.assertEqual(
                len(undock_goals),
                2,
                'UndockRobot failure must not trigger retry loop',
            )
            self.assertEqual(len(received_errors), 2)
            session4_progress = [
                p for p in received_progress
                if p.plan_id.destination_session.uuid[0] == 4
            ]
            self.assertTrue(session4_progress, 'Expected Progress updates for session 4')
            self.assertEqual(session4_progress[-1].mode, Progress.MODE_IDLE)
        finally:
            nav_server.destroy()
            dock_server.destroy()
            undock_server.destroy()
