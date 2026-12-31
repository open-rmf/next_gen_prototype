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

import os
import signal
import subprocess
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_prototype_msgs.msg import (
    DestinationConstraints,
    DestinationGoal,
    Plan,
    Region,
    SafeZone,
    TargetOrientation,
    TargetRegion,
)
from std_msgs.msg import Header


class TestNav2ActionServer(unittest.TestCase):
    _next_domain_id = 41

    def setUp(self):
        domain_id = type(self)._next_domain_id
        type(self)._next_domain_id += 1
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = str(domain_id)
        nav2_traffic_config = os.path.join(
            get_package_share_directory('rmf_nav2_traffic'),
            'config',
            'config.yaml',
        )
        self.nav2_traffic_proc = subprocess.Popen(
            [
                'ros2',
                'run',
                'rmf_nav2_traffic',
                'nav2_traffic',
                '--config',
                nav2_traffic_config,
            ],
            env=env,
            start_new_session=True,
        )
        self.context = rclpy.context.Context()
        self.context.init(domain_id=domain_id)
        self.node = rclpy.create_node(
            'test_nav2_action_server_node',
            context=self.context,
        )
        self.cb_group = ReentrantCallbackGroup()
        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        for robot_name in ('robot0', 'robot1'):
            ack_pub = self.node.create_publisher(
                Header,
                f'{robot_name}/inner/global_costmap/plan/costmap_updated',
                qos_profile=transient_qos,
            )
            self.node.create_subscription(
                Costmap,
                f'{robot_name}/inner/global_costmap/plan/costmap',
                lambda msg, pub=ack_pub: pub.publish(msg.header),
                qos_profile=transient_qos,
                callback_group=self.cb_group,
            )
        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()

    def tearDown(self):
        self.executor.shutdown()
        self.spin_thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()
        pgid = self.nav2_traffic_proc.pid
        try:
            os.killpg(pgid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            self.nav2_traffic_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.nav2_traffic_proc.wait(timeout=2.0)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                os.killpg(pgid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.05)
        else:
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def make_safe_zone(self, session_uuid, plan_version, safe_zone_version, x, y, yaw=0.0):
        msg = SafeZone()
        if isinstance(session_uuid, int):
            msg.id.plan_id.destination_session.uuid = [session_uuid] * 16
        else:
            msg.id.plan_id.destination_session.uuid = list(session_uuid)
        msg.id.plan_id.plan_version = plan_version
        msg.id.safe_zone_version = safe_zone_version

        target_region = TargetRegion()
        target_region.tolerance = 0.2
        target_region.region.hint = Region.HINT_POINT
        target_region.region.points = [float(x), float(y)]
        orientation = TargetOrientation()
        orientation.orientation_radians = float(yaw)
        target_region.orientations.append(orientation)

        constraints = DestinationConstraints()
        constraints.regions.append(target_region)
        msg.incremental_target = constraints

        msg.target_waypoint = [1]
        msg.last_waypoint = 0
        msg.target_progress = 1.0
        return msg

    def make_plan(self, session_uuid, plan_version):
        msg = Plan()
        if isinstance(session_uuid, int):
            msg.plan_id.destination_session.uuid = [session_uuid] * 16
        else:
            msg.plan_id.destination_session.uuid = list(session_uuid)
        msg.plan_id.plan_version = plan_version
        return msg

    def test_outer_navigate_to_pose_completion_and_pre_feedback_cancel(self):
        dest_goals_r0 = []
        dest_goals_r1 = []
        outer_feedback_r0 = []
        r0_inner_targets = []
        hold_r0_inner = threading.Event()
        inner_cancelled_r1 = threading.Event()
        inner_started_r1 = threading.Event()
        succeed_r1_inner = threading.Event()

        def execute_r0_inner(goal_handle):
            target_pose = goal_handle.request.pose
            r0_inner_targets.append(
                (target_pose.pose.position.x, target_pose.pose.position.y)
            )
            if hold_r0_inner.is_set():
                deadline = time.time() + 10.0
                while time.time() < deadline and hold_r0_inner.is_set():
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        return NavigateToPose.Result()
                    time.sleep(0.05)
            feedback = NavigateToPose.Feedback()
            feedback.current_pose = target_pose
            for _ in range(5):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                goal_handle.publish_feedback(feedback)
                time.sleep(0.1)
            goal_handle.succeed()
            return NavigateToPose.Result()

        def execute_r1_inner(goal_handle):
            inner_started_r1.set()
            if succeed_r1_inner.is_set():
                target_pose = goal_handle.request.pose
                feedback = NavigateToPose.Feedback()
                feedback.current_pose = target_pose
                for _ in range(5):
                    goal_handle.publish_feedback(feedback)
                    time.sleep(0.1)
                goal_handle.succeed()
                return NavigateToPose.Result()
            # Intentionally do NOT publish any feedback so robot1 has no AgentPose
            deadline = time.time() + 10.0
            while time.time() < deadline:
                if goal_handle.is_cancel_requested:
                    inner_cancelled_r1.set()
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                time.sleep(0.05)
            goal_handle.succeed()
            return NavigateToPose.Result()

        inner_server_r0 = ActionServer(
            self.node,
            NavigateToPose,
            'robot0/inner/navigate_to_pose',
            execute_callback=execute_r0_inner,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        inner_server_r1 = ActionServer(
            self.node,
            NavigateToPose,
            'robot1/inner/navigate_to_pose',
            execute_callback=execute_r1_inner,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )

        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.node.create_subscription(
            DestinationGoal,
            'robot0/destination/goal',
            lambda msg: dest_goals_r0.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )
        self.node.create_subscription(
            DestinationGoal,
            'robot1/destination/goal',
            lambda msg: dest_goals_r1.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )

        plan_pub_r0 = self.node.create_publisher(
            Plan,
            'robot0/plan',
            qos_profile=transient_qos,
        )
        plan_pub_r1 = self.node.create_publisher(
            Plan,
            'robot1/plan',
            qos_profile=transient_qos,
        )
        sz_pub_r0 = self.node.create_publisher(
            SafeZone,
            'robot0/plan/safe_zone',
            qos_profile=transient_qos,
        )
        sz_pub_r1 = self.node.create_publisher(
            SafeZone,
            'robot1/plan/safe_zone',
            qos_profile=transient_qos,
        )

        outer_client_r0 = ActionClient(
            self.node,
            NavigateToPose,
            'robot0/navigate_to_pose',
            callback_group=self.cb_group,
        )
        outer_client_r1 = ActionClient(
            self.node,
            NavigateToPose,
            'robot1/navigate_to_pose',
            callback_group=self.cb_group,
        )

        try:
            self.assertTrue(
                outer_client_r0.wait_for_server(timeout_sec=10.0),
                'robot0/navigate_to_pose action server not available',
            )
            self.assertTrue(
                outer_client_r1.wait_for_server(timeout_sec=10.0),
                'robot1/navigate_to_pose action server not available',
            )

            # Part 1: Send outer NavigateToPose goal to robot0 -> verify DestinationGoal,
            # feedback forwarding, and action completion.
            goal_r0 = NavigateToPose.Goal()
            goal_r0.pose = PoseStamped()
            goal_r0.pose.header.frame_id = 'map'
            goal_r0.pose.pose.position.x = 3.0
            goal_r0.pose.pose.position.y = 1.0
            goal_r0.pose.pose.orientation.w = 1.0

            send_future_r0 = outer_client_r0.send_goal_async(
                goal_r0,
                feedback_callback=lambda fb: outer_feedback_r0.append(fb.feedback),
            )
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r0.done():
                time.sleep(0.05)
            self.assertTrue(send_future_r0.done(), 'robot0 send_goal timed out')
            goal_handle_r0 = send_future_r0.result()
            self.assertTrue(goal_handle_r0.accepted, 'robot0 outer goal was not accepted')

            deadline = time.time() + 5.0
            while time.time() < deadline and not dest_goals_r0:
                time.sleep(0.05)
            self.assertGreater(len(dest_goals_r0), 0, 'Expected DestinationGoal on robot0')
            pts = dest_goals_r0[-1].one_of[0].regions[0].region.points
            self.assertAlmostEqual(pts[0], 3.0, places=3)
            self.assertAlmostEqual(pts[1], 1.0, places=3)

            # Publish Plan + SafeZone matching DestinationGoal.session and initial plan_version=0
            plan_pub_r0.publish(self.make_plan(dest_goals_r0[-1].session.uuid, 0))
            sz_pub_r0.publish(
                self.make_safe_zone(dest_goals_r0[-1].session.uuid, 0, 1, 3.0, 1.0)
            )

            result_future_r0 = goal_handle_r0.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r0.done():
                time.sleep(0.05)

            self.assertTrue(result_future_r0.done(), 'robot0 outer action did not complete')
            self.assertEqual(result_future_r0.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertGreater(len(outer_feedback_r0), 0, 'Expected outer feedback on robot0')

            # Part 2: Send outer NavigateToPose goal to robot1 and cancel BEFORE any
            # inner feedback (so robot1 has no AgentPose component).
            goal_r1 = NavigateToPose.Goal()
            goal_r1.pose = PoseStamped()
            goal_r1.pose.header.frame_id = 'map'
            goal_r1.pose.pose.position.x = 6.0
            goal_r1.pose.pose.position.y = 2.0
            goal_r1.pose.pose.orientation.w = 1.0

            send_future_r1 = outer_client_r1.send_goal_async(goal_r1)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r1.done():
                time.sleep(0.05)
            goal_handle_r1 = send_future_r1.result()
            self.assertTrue(goal_handle_r1.accepted, 'robot1 outer goal was not accepted')

            deadline = time.time() + 5.0
            while time.time() < deadline and not dest_goals_r1:
                time.sleep(0.05)
            self.assertGreater(len(dest_goals_r1), 0, 'Expected DestinationGoal on robot1')

            plan_pub_r1.publish(self.make_plan(dest_goals_r1[-1].session.uuid, 0))
            sz_pub_r1.publish(
                self.make_safe_zone(dest_goals_r1[-1].session.uuid, 0, 1, 6.0, 2.0)
            )
            self.assertTrue(
                inner_started_r1.wait(timeout=10.0),
                'robot1 inner goal did not start',
            )

            cancel_future_r1 = goal_handle_r1.cancel_goal_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not cancel_future_r1.done():
                time.sleep(0.05)

            self.assertTrue(
                inner_cancelled_r1.wait(timeout=10.0),
                'Expected robot1 inner goal to be cancelled even without AgentPose',
            )
            result_future_r1 = goal_handle_r1.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r1.done():
                time.sleep(0.05)
            self.assertTrue(result_future_r1.done(), 'robot1 cancel result timed out')
            self.assertEqual(result_future_r1.result().status, GoalStatus.STATUS_CANCELED)

            # Part 3: Preempt an active outer NavigateToPose goal on robot0 with an
            # external SafeZone (different destination_session UUID).
            hold_r0_inner.set()
            prev_dest_count_r0 = len(dest_goals_r0)
            goal_r0_preempt = NavigateToPose.Goal()
            goal_r0_preempt.pose = PoseStamped()
            goal_r0_preempt.pose.header.frame_id = 'map'
            goal_r0_preempt.pose.pose.position.x = 7.0
            goal_r0_preempt.pose.pose.position.y = 4.0
            goal_r0_preempt.pose.pose.orientation.w = 1.0

            send_future_r0_p = outer_client_r0.send_goal_async(goal_r0_preempt)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r0_p.done():
                time.sleep(0.05)
            goal_handle_r0_p = send_future_r0_p.result()
            self.assertTrue(goal_handle_r0_p.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r0) <= prev_dest_count_r0:
                time.sleep(0.05)
            self.assertGreater(len(dest_goals_r0), prev_dest_count_r0)

            plan_pub_r0.publish(self.make_plan(dest_goals_r0[-1].session.uuid, 0))
            sz_pub_r0.publish(
                self.make_safe_zone(dest_goals_r0[-1].session.uuid, 0, 1, 7.0, 4.0)
            )
            deadline = time.time() + 5.0
            while time.time() < deadline and len(r0_inner_targets) < 2:
                time.sleep(0.05)

            # A replan for the same destination_session with incremented plan_version
            # (e.g. when a second robot receives a goal) must NOT cancel the outer goal.
            result_future_r0_p = goal_handle_r0_p.get_result_async()
            plan_pub_r0.publish(self.make_plan(dest_goals_r0[-1].session.uuid, 1))
            sz_pub_r0.publish(
                self.make_safe_zone(dest_goals_r0[-1].session.uuid, 1, 1, 7.0, 4.0)
            )
            time.sleep(0.3)
            self.assertFalse(
                result_future_r0_p.done(),
                'Replan with incremented plan_version for same session '
                'should not cancel outer goal',
            )

            # Publish an external Plan + SafeZone (different session) -> cancels outer goal
            hold_r0_inner.clear()
            plan_pub_r0.publish(self.make_plan(99, 0))
            sz_pub_r0.publish(self.make_safe_zone(99, 0, 1, 9.0, 5.0))

            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r0_p.done():
                time.sleep(0.05)
            self.assertTrue(
                result_future_r0_p.done(),
                'Expected preempted robot0 outer NavigateToPose goal to terminate',
            )
            self.assertEqual(
                result_future_r0_p.result().status,
                GoalStatus.STATUS_CANCELED,
            )

            deadline = time.time() + 5.0
            while time.time() < deadline and len(r0_inner_targets) < 4:
                time.sleep(0.05)
            self.assertAlmostEqual(r0_inner_targets[-1][0], 9.0, places=3)
            self.assertAlmostEqual(r0_inner_targets[-1][1], 5.0, places=3)

            # Part 4: Preempt an active outer NavigateToPose goal on robot1 by sending
            # a second outer NavigateToPose goal on robot1.
            inner_started_r1.clear()
            inner_cancelled_r1.clear()
            prev_dest_count_r1 = len(dest_goals_r1)

            goal_r1_first = NavigateToPose.Goal()
            goal_r1_first.pose = PoseStamped()
            goal_r1_first.pose.header.frame_id = 'map'
            goal_r1_first.pose.pose.position.x = 8.0
            goal_r1_first.pose.pose.position.y = 3.0
            goal_r1_first.pose.pose.orientation.w = 1.0

            send_future_r1_first = outer_client_r1.send_goal_async(goal_r1_first)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r1_first.done():
                time.sleep(0.05)
            goal_handle_r1_first = send_future_r1_first.result()
            self.assertTrue(goal_handle_r1_first.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r1) <= prev_dest_count_r1:
                time.sleep(0.05)

            first_r1_session_uuid = list(dest_goals_r1[-1].session.uuid)
            plan_pub_r1.publish(self.make_plan(first_r1_session_uuid, 0))
            sz_pub_r1.publish(
                self.make_safe_zone(first_r1_session_uuid, 0, 1, 8.0, 3.0)
            )
            self.assertTrue(inner_started_r1.wait(timeout=10.0))

            # Send a second outer NavigateToPose goal to robot1 while first is still active
            succeed_r1_inner.set()
            prev_dest_count_r1 = len(dest_goals_r1)
            goal_r1_second = NavigateToPose.Goal()
            goal_r1_second.pose = PoseStamped()
            goal_r1_second.pose.header.frame_id = 'map'
            goal_r1_second.pose.pose.position.x = 2.0
            goal_r1_second.pose.pose.position.y = 4.0
            goal_r1_second.pose.pose.orientation.w = 1.0

            send_future_r1_second = outer_client_r1.send_goal_async(goal_r1_second)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r1_second.done():
                time.sleep(0.05)
            goal_handle_r1_second = send_future_r1_second.result()
            self.assertTrue(goal_handle_r1_second.accepted)

            result_future_r1_first = goal_handle_r1_first.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r1_first.done():
                time.sleep(0.05)
            self.assertTrue(
                result_future_r1_first.done(),
                'Expected first robot1 outer NavigateToPose goal to be cancelled when superseded',
            )
            self.assertEqual(
                result_future_r1_first.result().status,
                GoalStatus.STATUS_CANCELED,
            )
            self.assertTrue(
                inner_cancelled_r1.wait(timeout=10.0),
                'Expected first robot1 inner goal to be cancelled when superseded',
            )

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r1) <= prev_dest_count_r1:
                time.sleep(0.05)

            # An in-flight SafeZone for the superseded session with a bumped plan_version
            # (e.g. triggered by another robot's replan before the new session finishes planning)
            # must be ignored and must NOT cancel the new goal.
            plan_pub_r1.publish(self.make_plan(first_r1_session_uuid, 1))
            sz_pub_r1.publish(
                self.make_safe_zone(first_r1_session_uuid, 1, 2, 8.0, 3.0)
            )
            time.sleep(0.2)

            plan_pub_r1.publish(self.make_plan(dest_goals_r1[-1].session.uuid, 0))
            sz_pub_r1.publish(
                self.make_safe_zone(dest_goals_r1[-1].session.uuid, 0, 1, 2.0, 4.0)
            )

            result_future_r1_second = goal_handle_r1_second.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r1_second.done():
                time.sleep(0.05)
            self.assertTrue(result_future_r1_second.done())
            self.assertEqual(
                result_future_r1_second.result().status,
                GoalStatus.STATUS_SUCCEEDED,
            )
        finally:
            inner_server_r0.destroy()
            inner_server_r1.destroy()
            outer_client_r0.destroy()
            outer_client_r1.destroy()

    def test_cancel_follower_in_two_robot_scenario(self):
        dest_goals_r0 = []
        dest_goals_r1 = []
        r0_inner_targets = []
        r1_inner_targets = []
        r0_inner_started = threading.Event()
        r0_inner_cancelled = threading.Event()
        r0_lock = threading.Lock()
        r1_lock = threading.Lock()
        r0_pos = [0.0, 0.0]
        r1_pos = [3.0, 0.0]

        def execute_r0_inner(goal_handle):
            tx = float(goal_handle.request.pose.pose.position.x)
            ty = float(goal_handle.request.pose.pose.position.y)
            r0_inner_targets.append((tx, ty))
            r0_inner_started.set()
            dt = 0.05
            speed = 1.0
            while rclpy.ok(context=self.context):
                if goal_handle.is_cancel_requested:
                    r0_inner_cancelled.set()
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                with r0_lock:
                    dx = tx - r0_pos[0]
                    dy = ty - r0_pos[1]
                    dist = (dx * dx + dy * dy) ** 0.5
                    if dist <= speed * dt:
                        r0_pos[0] = tx
                        r0_pos[1] = ty
                        reached = True
                    else:
                        r0_pos[0] += (dx / dist) * speed * dt
                        r0_pos[1] += (dy / dist) * speed * dt
                        reached = False
                    cx, cy = r0_pos[0], r0_pos[1]

                feedback = NavigateToPose.Feedback()
                feedback.current_pose = PoseStamped()
                feedback.current_pose.header.frame_id = 'map'
                feedback.current_pose.pose.position.x = cx
                feedback.current_pose.pose.position.y = cy
                feedback.current_pose.pose.orientation.w = 1.0
                goal_handle.publish_feedback(feedback)

                if reached:
                    goal_handle.succeed()
                    return NavigateToPose.Result()
                time.sleep(dt)
            goal_handle.abort()
            return NavigateToPose.Result()

        def execute_r1_inner(goal_handle):
            tx = float(goal_handle.request.pose.pose.position.x)
            ty = float(goal_handle.request.pose.pose.position.y)
            r1_inner_targets.append((tx, ty))
            dt = 0.05
            speed = 5.0
            while rclpy.ok(context=self.context):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                with r1_lock:
                    dx = tx - r1_pos[0]
                    dy = ty - r1_pos[1]
                    dist = (dx * dx + dy * dy) ** 0.5
                    if dist <= speed * dt:
                        r1_pos[0] = tx
                        r1_pos[1] = ty
                        reached = True
                    else:
                        r1_pos[0] += (dx / dist) * speed * dt
                        r1_pos[1] += (dy / dist) * speed * dt
                        reached = False
                    cx, cy = r1_pos[0], r1_pos[1]

                feedback = NavigateToPose.Feedback()
                feedback.current_pose = PoseStamped()
                feedback.current_pose.header.frame_id = 'map'
                feedback.current_pose.pose.position.x = cx
                feedback.current_pose.pose.position.y = cy
                feedback.current_pose.pose.orientation.w = 1.0
                goal_handle.publish_feedback(feedback)

                if reached:
                    goal_handle.succeed()
                    return NavigateToPose.Result()
                time.sleep(dt)
            goal_handle.abort()
            return NavigateToPose.Result()

        inner_server_r0 = ActionServer(
            self.node,
            NavigateToPose,
            'robot0/inner/navigate_to_pose',
            execute_callback=execute_r0_inner,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        inner_server_r1 = ActionServer(
            self.node,
            NavigateToPose,
            'robot1/inner/navigate_to_pose',
            execute_callback=execute_r1_inner,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )

        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.node.create_subscription(
            DestinationGoal,
            'robot0/destination/goal',
            lambda msg: dest_goals_r0.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )
        self.node.create_subscription(
            DestinationGoal,
            'robot1/destination/goal',
            lambda msg: dest_goals_r1.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )

        plan_pub_r0 = self.node.create_publisher(
            Plan,
            'robot0/plan',
            qos_profile=transient_qos,
        )
        plan_pub_r1 = self.node.create_publisher(
            Plan,
            'robot1/plan',
            qos_profile=transient_qos,
        )
        sz_pub_r0 = self.node.create_publisher(
            SafeZone,
            'robot0/plan/safe_zone',
            qos_profile=transient_qos,
        )
        sz_pub_r1 = self.node.create_publisher(
            SafeZone,
            'robot1/plan/safe_zone',
            qos_profile=transient_qos,
        )

        outer_client_r0 = ActionClient(
            self.node,
            NavigateToPose,
            'robot0/navigate_to_pose',
            callback_group=self.cb_group,
        )
        outer_client_r1 = ActionClient(
            self.node,
            NavigateToPose,
            'robot1/navigate_to_pose',
            callback_group=self.cb_group,
        )

        try:
            self.assertTrue(outer_client_r0.wait_for_server(timeout_sec=10.0))
            self.assertTrue(outer_client_r1.wait_for_server(timeout_sec=10.0))

            # Clear any transient-local DestinationGoal messages from prior tests
            time.sleep(0.2)
            prev_r0_goals = len(dest_goals_r0)
            prev_r1_goals = len(dest_goals_r1)

            # Two-robot follower scenario:
            # robot1 (leader) starts at (3.0, 0.0) and goes to (10.0, 0.0)
            # robot0 (follower) starts at (0.0, 0.0) and goes to (9.0, 0.0)
            goal_r1 = NavigateToPose.Goal()
            goal_r1.pose.header.frame_id = 'map'
            goal_r1.pose.pose.position.x = 10.0
            goal_r1.pose.pose.position.y = 0.0
            goal_r1.pose.pose.orientation.w = 1.0

            goal_r0 = NavigateToPose.Goal()
            goal_r0.pose.header.frame_id = 'map'
            goal_r0.pose.pose.position.x = 9.0
            goal_r0.pose.pose.position.y = 0.0
            goal_r0.pose.pose.orientation.w = 1.0

            send_future_r1 = outer_client_r1.send_goal_async(goal_r1)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r1.done():
                time.sleep(0.05)
            goal_handle_r1 = send_future_r1.result()
            self.assertTrue(goal_handle_r1.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r1) <= prev_r1_goals:
                time.sleep(0.05)
            r1_session = list(dest_goals_r1[-1].session.uuid)

            send_future_r0 = outer_client_r0.send_goal_async(goal_r0)
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_future_r0.done():
                time.sleep(0.05)
            goal_handle_r0 = send_future_r0.result()
            self.assertTrue(goal_handle_r0.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r0) <= prev_r0_goals:
                time.sleep(0.05)
            r0_session = list(dest_goals_r0[-1].session.uuid)

            # Leader (robot1) gets Plan + SafeZone to (10.0, 0.0);
            # Follower (robot0) is initially gated behind robot1 at (2.0, 0.0).
            plan_pub_r1.publish(self.make_plan(r1_session, 1))
            sz_pub_r1.publish(self.make_safe_zone(r1_session, 1, 1, 10.0, 0.0))
            plan_pub_r0.publish(self.make_plan(r0_session, 1))
            sz_pub_r0.publish(self.make_safe_zone(r0_session, 1, 1, 2.0, 0.0))

            self.assertTrue(
                r0_inner_started.wait(timeout=10.0),
                'Follower robot0 inner goal did not start',
            )
            # Wait for follower robot0 to begin moving toward (2.0, 0.0)
            deadline = time.time() + 5.0
            while time.time() < deadline:
                with r0_lock:
                    if r0_pos[0] > 0.15:
                        break
                time.sleep(0.05)

            # Cancel the follower robot0's outer task
            cancel_future_r0 = goal_handle_r0.cancel_goal_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not cancel_future_r0.done():
                time.sleep(0.05)
            self.assertTrue(cancel_future_r0.done(), 'Follower cancel_goal_async timed out')

            result_future_r0 = goal_handle_r0.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r0.done():
                time.sleep(0.05)
            self.assertTrue(result_future_r0.done(), 'Follower outer goal result timed out')
            self.assertEqual(
                result_future_r0.result().status,
                GoalStatus.STATUS_CANCELED,
                'Follower outer action goal status should be CANCELED',
            )

            self.assertTrue(
                r0_inner_cancelled.wait(timeout=10.0),
                'Expected follower inner navigation goal to be cancelled',
            )
            with r0_lock:
                stopped_x, stopped_y = r0_pos[0], r0_pos[1]
            stopped_target_count = len(r0_inner_targets)

            # As the leader advances, rmf_plan_executor unblocks subsequent SafeZones
            # for the follower's cancelled session. These must be ignored so the
            # follower remains stationary.
            sz_pub_r0.publish(self.make_safe_zone(r0_session, 1, 2, 5.0, 0.0))
            time.sleep(0.2)
            sz_pub_r0.publish(self.make_safe_zone(r0_session, 1, 3, 9.0, 0.0))
            time.sleep(0.3)

            with r0_lock:
                final_x, final_y = r0_pos[0], r0_pos[1]
            self.assertAlmostEqual(
                final_x,
                stopped_x,
                places=4,
                msg='Follower robot0 should remain stationary after cancellation',
            )
            self.assertAlmostEqual(
                final_y,
                stopped_y,
                places=4,
                msg='Follower robot0 should remain stationary after cancellation',
            )
            self.assertEqual(
                len(r0_inner_targets),
                stopped_target_count,
                'Follower robot0 must not receive new inner goals for its cancelled session',
            )

            # Meanwhile leader robot1 should complete its goal normally
            result_future_r1 = goal_handle_r1.get_result_async()
            deadline = time.time() + 10.0
            while time.time() < deadline and not result_future_r1.done():
                time.sleep(0.05)
            self.assertTrue(result_future_r1.done(), 'Leader outer goal did not complete')
            self.assertEqual(
                result_future_r1.result().status,
                GoalStatus.STATUS_SUCCEEDED,
            )
        finally:
            inner_server_r0.destroy()
            inner_server_r1.destroy()
            outer_client_r0.destroy()
            outer_client_r1.destroy()

    def test_readme_two_stage_happy_path(self):
        dest_goals_r0 = []
        dest_goals_r1 = []
        r0_lock = threading.Lock()
        r1_lock = threading.Lock()
        # Initial poses from nav2_integration/README.md:
        # robot0=(0.0, 5.0), robot1=(3.0, 5.0)
        r0_pos = [0.0, 5.0]
        r1_pos = [3.0, 5.0]

        def make_execute_cb(pos, lock):
            def execute_cb(goal_handle):
                tx = float(goal_handle.request.pose.pose.position.x)
                ty = float(goal_handle.request.pose.pose.position.y)
                dt = 0.05
                speed = 8.0
                while rclpy.ok(context=self.context):
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        return NavigateToPose.Result()
                    with lock:
                        dx = tx - pos[0]
                        dy = ty - pos[1]
                        dist = (dx * dx + dy * dy) ** 0.5
                        if dist <= speed * dt:
                            pos[0] = tx
                            pos[1] = ty
                            reached = True
                        else:
                            pos[0] += (dx / dist) * speed * dt
                            pos[1] += (dy / dist) * speed * dt
                            reached = False
                        cx, cy = pos[0], pos[1]

                    feedback = NavigateToPose.Feedback()
                    feedback.current_pose = PoseStamped()
                    feedback.current_pose.header.frame_id = 'map'
                    feedback.current_pose.pose.position.x = cx
                    feedback.current_pose.pose.position.y = cy
                    feedback.current_pose.pose.orientation.w = 1.0
                    goal_handle.publish_feedback(feedback)

                    if reached:
                        goal_handle.succeed()
                        return NavigateToPose.Result()
                    time.sleep(dt)
                goal_handle.abort()
                return NavigateToPose.Result()
            return execute_cb

        inner_server_r0 = ActionServer(
            self.node,
            NavigateToPose,
            'robot0/inner/navigate_to_pose',
            execute_callback=make_execute_cb(r0_pos, r0_lock),
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        inner_server_r1 = ActionServer(
            self.node,
            NavigateToPose,
            'robot1/inner/navigate_to_pose',
            execute_callback=make_execute_cb(r1_pos, r1_lock),
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )

        transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.node.create_subscription(
            DestinationGoal,
            'robot0/destination/goal',
            lambda msg: dest_goals_r0.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )
        self.node.create_subscription(
            DestinationGoal,
            'robot1/destination/goal',
            lambda msg: dest_goals_r1.append(msg),
            qos_profile=transient_qos,
            callback_group=self.cb_group,
        )

        plan_pub_r0 = self.node.create_publisher(
            Plan,
            'robot0/plan',
            qos_profile=transient_qos,
        )
        plan_pub_r1 = self.node.create_publisher(
            Plan,
            'robot1/plan',
            qos_profile=transient_qos,
        )
        sz_pub_r0 = self.node.create_publisher(
            SafeZone,
            'robot0/plan/safe_zone',
            qos_profile=transient_qos,
        )
        sz_pub_r1 = self.node.create_publisher(
            SafeZone,
            'robot1/plan/safe_zone',
            qos_profile=transient_qos,
        )

        outer_client_r0 = ActionClient(
            self.node,
            NavigateToPose,
            'robot0/navigate_to_pose',
            callback_group=self.cb_group,
        )
        outer_client_r1 = ActionClient(
            self.node,
            NavigateToPose,
            'robot1/navigate_to_pose',
            callback_group=self.cb_group,
        )

        def make_goal(x, y):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.orientation.w = 1.0
            return goal

        try:
            self.assertTrue(outer_client_r0.wait_for_server(timeout_sec=10.0))
            self.assertTrue(outer_client_r1.wait_for_server(timeout_sec=10.0))

            time.sleep(0.2)
            prev_r0_goals = len(dest_goals_r0)
            prev_r1_goals = len(dest_goals_r1)

            # Stage 1 (from README):
            # robot0 -> (5.0, 5.0), robot1 -> (0.0, 3.0)
            fb_r0_stage1 = []
            fb_r1_stage1 = []

            send_r0_s1 = outer_client_r0.send_goal_async(
                make_goal(5.0, 5.0),
                feedback_callback=lambda fb: fb_r0_stage1.append(fb.feedback),
            )
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_r0_s1.done():
                time.sleep(0.05)
            handle_r0_s1 = send_r0_s1.result()
            self.assertTrue(handle_r0_s1.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r0) <= prev_r0_goals:
                time.sleep(0.05)
            r0_session_s1 = list(dest_goals_r0[-1].session.uuid)

            send_r1_s1 = outer_client_r1.send_goal_async(
                make_goal(0.0, 3.0),
                feedback_callback=lambda fb: fb_r1_stage1.append(fb.feedback),
            )
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_r1_s1.done():
                time.sleep(0.05)
            handle_r1_s1 = send_r1_s1.result()
            self.assertTrue(handle_r1_s1.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r1) <= prev_r1_goals:
                time.sleep(0.05)
            r1_session_s1 = list(dest_goals_r1[-1].session.uuid)

            # Publish initial Plan + SafeZone for robot0 (plan_version=0) followed by multi-robot
            # replanned Plan + SafeZones (plan_version=1) when robot1's destination is planned.
            plan_pub_r0.publish(self.make_plan(r0_session_s1, 0))
            sz_pub_r0.publish(self.make_safe_zone(r0_session_s1, 0, 1, 2.0, 5.0))
            time.sleep(0.1)
            plan_pub_r0.publish(self.make_plan(r0_session_s1, 1))
            sz_pub_r0.publish(self.make_safe_zone(r0_session_s1, 1, 1, 5.0, 5.0))
            plan_pub_r1.publish(self.make_plan(r1_session_s1, 1))
            sz_pub_r1.publish(self.make_safe_zone(r1_session_s1, 1, 1, 0.0, 3.0))

            res_r0_s1 = handle_r0_s1.get_result_async()
            res_r1_s1 = handle_r1_s1.get_result_async()
            deadline = time.time() + 15.0
            while time.time() < deadline and (not res_r0_s1.done() or not res_r1_s1.done()):
                time.sleep(0.05)

            self.assertTrue(res_r0_s1.done(), 'Stage 1 robot0 goal did not complete')
            self.assertTrue(res_r1_s1.done(), 'Stage 1 robot1 goal did not complete')
            self.assertEqual(res_r0_s1.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertEqual(res_r1_s1.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertGreater(len(fb_r0_stage1), 0, 'Expected Stage 1 feedback for robot0')
            self.assertGreater(len(fb_r1_stage1), 0, 'Expected Stage 1 feedback for robot1')

            # Stage 2 ("Alternate navigation goals" from README):
            # robot0 -> (9.0, 3.0), robot1 -> (9.0, 6.0)
            prev_r0_goals = len(dest_goals_r0)
            prev_r1_goals = len(dest_goals_r1)
            fb_r0_stage2 = []
            fb_r1_stage2 = []

            send_r0_s2 = outer_client_r0.send_goal_async(
                make_goal(9.0, 3.0),
                feedback_callback=lambda fb: fb_r0_stage2.append(fb.feedback),
            )
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_r0_s2.done():
                time.sleep(0.05)
            handle_r0_s2 = send_r0_s2.result()
            self.assertTrue(handle_r0_s2.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r0) <= prev_r0_goals:
                time.sleep(0.05)
            r0_session_s2 = list(dest_goals_r0[-1].session.uuid)

            send_r1_s2 = outer_client_r1.send_goal_async(
                make_goal(9.0, 6.0),
                feedback_callback=lambda fb: fb_r1_stage2.append(fb.feedback),
            )
            deadline = time.time() + 10.0
            while time.time() < deadline and not send_r1_s2.done():
                time.sleep(0.05)
            handle_r1_s2 = send_r1_s2.result()
            self.assertTrue(handle_r1_s2.accepted)

            deadline = time.time() + 5.0
            while time.time() < deadline and len(dest_goals_r1) <= prev_r1_goals:
                time.sleep(0.05)
            r1_session_s2 = list(dest_goals_r1[-1].session.uuid)

            plan_pub_r0.publish(self.make_plan(r0_session_s2, 2))
            sz_pub_r0.publish(self.make_safe_zone(r0_session_s2, 2, 1, 9.0, 3.0))
            plan_pub_r1.publish(self.make_plan(r1_session_s2, 3))
            sz_pub_r1.publish(self.make_safe_zone(r1_session_s2, 3, 1, 9.0, 6.0))
            plan_pub_r0.publish(self.make_plan(r0_session_s2, 3))
            sz_pub_r0.publish(self.make_safe_zone(r0_session_s2, 3, 2, 9.0, 3.0))

            res_r0_s2 = handle_r0_s2.get_result_async()
            res_r1_s2 = handle_r1_s2.get_result_async()
            deadline = time.time() + 15.0
            while time.time() < deadline and (not res_r0_s2.done() or not res_r1_s2.done()):
                time.sleep(0.05)

            self.assertTrue(res_r0_s2.done(), 'Stage 2 robot0 goal did not complete')
            self.assertTrue(res_r1_s2.done(), 'Stage 2 robot1 goal did not complete')
            self.assertEqual(res_r0_s2.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertEqual(res_r1_s2.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertGreater(len(fb_r0_stage2), 0, 'Expected Stage 2 feedback for robot0')
            self.assertGreater(len(fb_r1_stage2), 0, 'Expected Stage 2 feedback for robot1')
        finally:
            inner_server_r0.destroy()
            inner_server_r1.destroy()
            outer_client_r0.destroy()
            outer_client_r1.destroy()
