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

"""Single-process Python multi-robot swap simulator for large empty-space demos."""

from dataclasses import dataclass, field
import json
import math
from typing import Dict, List, Optional, Tuple
import uuid

from geometry_msgs.msg import Point, Quaternion
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_prototype_msgs.msg import (
    Destination,
    DestinationConstraints,
    Participant,
    ParticipantList,
    Plan,
    PlanRelease,
    Progress,
    Region,
    SafeZone,
    TargetRegion,
)

GRID_HALF = 15  # smallest arena; grid_half_size() grows it for bigger fleets
GRID_RESOLUTION = 1.0
ROW_SPACING = 2
BLOCK_OFFSET = 8


@dataclass
class SimulatedRobot:
    """In-memory kinematic state for one simulated robot."""

    name: str
    x: float
    y: float
    yaw: float
    start: Tuple[float, float]
    goal: Tuple[float, float]
    waypoints: List = field(default_factory=list)
    waypoint_idx: int = 0
    released_idx: int = 0
    plan_id: Optional[object] = None
    pending_release: Optional[object] = None
    plan_start_pos: Tuple[float, float] = (0.0, 0.0)
    latest_safe_zone_id: Optional[object] = None
    wait_remaining: float = 0.0
    wait_duration: float = 1.0
    progress_pub: Optional[object] = None
    dest_pub: Optional[object] = None

    def is_finished(self) -> bool:
        return bool(self.waypoints) and self.waypoint_idx >= len(self.waypoints)

    def is_blocked(self) -> bool:
        if not self.waypoints or self.waypoint_idx >= len(self.waypoints):
            return False
        return self.waypoint_idx > self.released_idx

    def _consume_wait(self, dt: float) -> bool:
        """Consume dwell time at the current waypoint; return True if still waiting."""
        if self.wait_remaining <= 0.0:
            prev_p = (
                self.waypoints[self.waypoint_idx - 1].progress
                if self.waypoint_idx > 0
                else 0.0
            )
            wp = self.waypoints[self.waypoint_idx]
            wait_d = max(0.0, float(wp.progress) - float(prev_p))
            if wait_d > 1e-3:
                self.wait_duration = wait_d
                self.wait_remaining = wait_d
        if self.wait_remaining <= 0.0:
            return False
        self.wait_remaining = max(0.0, self.wait_remaining - dt)
        return self.wait_remaining > 0.0

    def advance(self, speed: float, dt: float) -> None:
        """Move forward along released waypoints for one simulation tick."""
        if not self.waypoints:
            return
        remaining_dist = speed * dt
        while (
            remaining_dist > 1e-6
            and not self.is_finished()
            and not self.is_blocked()
        ):
            wp = self.waypoints[self.waypoint_idx]
            tx, ty = float(wp.position[0]), float(wp.position[1])
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= 1e-3:
                if self._consume_wait(dt):
                    return
                self.x, self.y = tx, ty
                self.waypoint_idx += 1
                continue
            self.yaw = math.atan2(dy, dx)
            if remaining_dist >= dist:
                self.x, self.y = tx, ty
                remaining_dist -= dist
                self.waypoint_idx += 1
            else:
                ratio = remaining_dist / dist
                self.x += dx * ratio
                self.y += dy * ratio
                remaining_dist = 0.0

    def compute_mode(self) -> int:
        if not self.plan_id or not self.waypoints or self.is_finished():
            return Progress.MODE_IDLE
        return Progress.MODE_WAITING if self.is_blocked() else Progress.MODE_NAVIGATING

    def compute_progress_triplet(self) -> Tuple[int, int, float]:
        """Return (reached_waypoint, target_waypoint, interpolated_progress)."""
        num_wp = len(self.waypoints)
        if self.waypoint_idx >= num_wp:
            last = num_wp - 1
            return last, last, float(self.waypoints[last].progress)
        if self.waypoint_idx == 0:
            return 0, 0, 0.0
        reached = self.waypoint_idx - 1
        if self.is_blocked():
            return reached, reached, float(self.waypoints[reached].progress)
        target = self.waypoint_idx
        prev_wp, next_wp = self.waypoints[reached], self.waypoints[target]
        seg = math.hypot(
            next_wp.position[0] - prev_wp.position[0],
            next_wp.position[1] - prev_wp.position[1],
        )
        if seg > 1e-3:
            traveled = math.hypot(
                self.x - prev_wp.position[0], self.y - prev_wp.position[1]
            )
            frac = min(1.0, max(0.0, traveled / seg))
        else:
            denom = self.wait_duration if self.wait_duration > 1e-6 else 1.0
            frac = min(1.0, max(0.0, 1.0 - self.wait_remaining / denom))
        interp = float(prev_wp.progress + frac * (next_wp.progress - prev_wp.progress))
        return reached, target, interp

    def build_progress_msg(self, stamp) -> Progress:
        msg = Progress()
        msg.pose.header.stamp = stamp
        msg.pose.header.frame_id = 'map'
        msg.pose.pose.position = Point(x=self.x, y=self.y, z=0.0)
        msg.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(self.yaw / 2.0), w=math.cos(self.yaw / 2.0)
        )
        msg.mode = self.compute_mode()
        if self.latest_safe_zone_id is not None and (
            self.plan_id is None
            or _plan_id_matches(self.latest_safe_zone_id.plan_id, self.plan_id)
        ):
            msg.safe_zone_id = [self.latest_safe_zone_id]
        if self.plan_id and self.waypoints:
            msg.plan_id = self.plan_id
            reached, target, prog = self.compute_progress_triplet()
            msg.reached_waypoint = reached
            msg.target_waypoint = target
            msg.progress = prog
        return msg


def _block_shape(half: int) -> Tuple[int, int]:
    """
    Return (rows, cols) of one block, at most 10 deep.

    Robots queue nose to tail along a row, so each extra column slows every step down.
    """
    rows = min(half, max(10, math.ceil(half / 10)))
    return rows, (half + rows - 1) // rows


def grid_half_size(num_robots: int) -> int:
    """Half the arena side in metres, grown so that both blocks fit with a margin."""
    rows, cols = _block_shape(num_robots // 2)
    return max(GRID_HALF, BLOCK_OFFSET + cols + 2, rows + 2)


def generate_swap_layout(
    num_robots: int,
) -> List[Tuple[str, Tuple[float, float, float], Tuple[float, float]]]:
    """Generate two opposing blocks of robots that swap across empty space."""
    if num_robots < 2 or num_robots % 2 != 0:
        raise ValueError(f'num_robots must be an even integer >= 2, got {num_robots}')

    half = num_robots // 2
    rows, cols = _block_shape(half)
    y_start = -((rows - 1) * ROW_SPACING) // 2

    layout: List[Tuple[str, Tuple[float, float, float], Tuple[float, float]]] = []
    idx = 0
    for c in range(cols):
        for r in range(rows):
            if idx >= half:
                break
            lx = float(-(BLOCK_OFFSET + c))
            rx = float(BLOCK_OFFSET + c)
            y = float(y_start + r * ROW_SPACING)
            layout.append((f'robot{idx}', (lx, y, 0.0), (rx, y)))
            layout.append((f'robot{idx + half}', (rx, y, math.pi), (lx, y)))
            idx += 1

    layout.sort(key=lambda item: int(item[0].removeprefix('robot')))
    return layout


def build_site_json(num_robots: int = 100) -> dict:
    """Build a matching rmf_site_editor .site.json for the empty swap arena."""
    layout = generate_swap_layout(num_robots)
    half = float(grid_half_size(num_robots))
    instances_inclusion = {}
    model_instances = {}
    for i, (name, (x, y, yaw), _) in enumerate(layout):
        key = str(301 + i)
        instances_inclusion[key] = {'inclusion': 'Included', 'on_level': 1}
        model_instances[key] = {
            'parent': 1,
            'name': name,
            'pose': {
                'trans': [x, y, 0.0],
                'rot': {'yaw': {'deg': math.degrees(yaw)}},
            },
            'description': 300,
        }

    return {
        'format_version': '0.1',
        'properties': {'name': f'empty_{num_robots}_robots'},
        'levels': {
            '1': {
                'properties': {'name': 'L1', 'elevation': 0.0},
                'anchors': {
                    '2': {'Translate2D': [-half, -half]},
                    '3': {'Translate2D': [half, -half]},
                    '4': {'Translate2D': [half, half]},
                    '5': {'Translate2D': [-half, half]},
                },
                'floors': {'10': {'anchors': [2, 3, 4, 5]}},
            }
        },
        'scenarios': {
            '200': {
                'instances': instances_inclusion,
                'name': 'Default Scenario',
                'parent_scenario': None,
            }
        },
        'model_descriptions': {
            '300': {
                'name': 'TinyRobot',
                'source': {'Search': 'Open-RMF/TinyRobot'},
            }
        },
        'robots': {
            '300': {
                'properties': {
                    'Collision': {
                        'config': {'offset': [0.0, 0.0], 'radius': 0.285},
                        'kind': 'Circle Collision',
                    },
                    'Mobility': {
                        'config': {
                            'bidirectional': True,
                            'rotation_center_offset': [0.0, 0.0],
                            'rotational_speed': 1.2,
                            'translational_speed': 1.5,
                        },
                        'kind': 'Differential Drive',
                    },
                }
            }
        },
        'model_instances': model_instances,
    }


def _plan_id_matches(left, right) -> bool:
    if left is None or right is None:
        return False
    return (
        list(left.destination_session.uuid) == list(right.destination_session.uuid)
        and int(left.plan_version) == int(right.plan_version)
    )


class FleetSwapDemoNode(Node):
    """Simulate N robots swapping across an empty grid in one ROS 2 node."""

    def __init__(self):
        super().__init__('fleet_swap_demo')
        self.num_robots = int(self.declare_parameter('num_robots', 100).value)
        self.speed = float(self.declare_parameter('speed', 1.5).value)
        self.update_rate = float(self.declare_parameter('update_rate', 10.0).value)
        self.start_delay_sec = float(
            self.declare_parameter('start_delay_sec', 2.0).value
        )
        self.loop = bool(self.declare_parameter('loop', True).value)
        self.loop_pause_sec = float(
            self.declare_parameter('loop_pause_sec', 2.0).value
        )
        self.trace_file = str(self.declare_parameter('trace_file', '').value)
        self._trace_fh = (
            open(self.trace_file, 'w', encoding='utf-8')
            if self.trace_file
            else None
        )
        self._trace_t0: Optional[float] = None
        self._round_completed_logged = False

        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        reliable_transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', transient_qos)
        self.discovery_pub = self.create_publisher(
            ParticipantList, '/destination/discovery', transient_qos
        )

        self.robots: Dict[str, SimulatedRobot] = {}
        self._subs = []
        for name, (x, y, yaw), goal in generate_swap_layout(self.num_robots):
            robot = SimulatedRobot(
                name=name,
                x=x,
                y=y,
                yaw=yaw,
                start=(x, y),
                goal=goal,
                plan_start_pos=(x, y),
                progress_pub=self.create_publisher(
                    Progress, f'/{name}/plan/progress', reliable_transient_qos
                ),
                dest_pub=self.create_publisher(
                    Destination, f'/{name}/destination', reliable_transient_qos
                ),
            )
            self.robots[name] = robot
            self._subs.append(
                self.create_subscription(
                    Plan,
                    f'/{name}/plan',
                    lambda msg, n=name: self._on_plan(n, msg),
                    reliable_transient_qos,
                )
            )
            self._subs.append(
                self.create_subscription(
                    PlanRelease,
                    f'/{name}/plan/release',
                    lambda msg, n=name: self._on_release(n, msg),
                    reliable_transient_qos,
                )
            )
            self._subs.append(
                self.create_subscription(
                    SafeZone,
                    f'/{name}/plan/safe_zone',
                    lambda msg, n=name: self._on_safe_zone(n, msg),
                    reliable_transient_qos,
                )
            )

        self._publish_empty_map()
        self._publish_discovery()
        for robot in self.robots.values():
            robot.progress_pub.publish(
                robot.build_progress_msg(self.get_clock().now().to_msg())
            )

        self.round_number = 0
        self.goals_sent = False
        self.waiting_for_next_round = False
        self.next_dispatch_time = (
            self.get_clock().now().nanoseconds * 1e-9 + self.start_delay_sec
        )
        self.last_tick_time = self.get_clock().now().nanoseconds * 1e-9
        self.last_status_log_time = self.last_tick_time
        self.timer = self.create_timer(1.0 / self.update_rate, self._tick)
        side = 2 * grid_half_size(self.num_robots)
        self.get_logger().info(
            f'Initialized {self.num_robots}-robot empty-space swap demo '
            f'({side}x{side}m, speed={self.speed} m/s, loop={self.loop})'
        )

    def _publish_empty_map(self):
        half = grid_half_size(self.num_robots)
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'
        grid.info.resolution = float(GRID_RESOLUTION)
        grid.info.width = 2 * half
        grid.info.height = 2 * half
        # Offset by half a cell: starts and goals are whole metres and must be cell centres,
        # or snapping the last waypoint to the goal makes neighbours block each other.
        grid.info.origin.position = Point(x=-half - 0.5, y=-half - 0.5, z=0.0)
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (4 * half * half)
        self.map_pub.publish(grid)

    def _publish_discovery(self):
        msg = ParticipantList()
        msg.participants = [Participant(name=name) for name in self.robots]
        self.discovery_pub.publish(msg)

    def _dispatch_goals(self):
        self.round_number += 1
        self.goals_sent = True
        self.waiting_for_next_round = False
        for robot in self.robots.values():
            dest = Destination()
            dest.session.uuid = list(uuid.uuid4().bytes)
            constraint = DestinationConstraints()
            target = TargetRegion()
            target.region.hint = Region.HINT_POINT
            target.region.points = [float(robot.goal[0]), float(robot.goal[1])]
            constraint.regions.append(target)
            dest.constraints = constraint
            robot.dest_pub.publish(dest)
        self.get_logger().info(
            f'Round {self.round_number}: sent swap goals for {len(self.robots)} robots'
        )

    def _on_plan(self, name: str, msg: Plan):
        robot = self.robots[name]
        robot.plan_id = msg.plan_id
        robot.waypoints = list(msg.waypoints)
        robot.waypoint_idx = 0
        robot.released_idx = 0
        if robot.pending_release is not None and _plan_id_matches(
            robot.pending_release.plan_id, msg.plan_id
        ):
            robot.released_idx = int(robot.pending_release.waypoint_id)
            robot.pending_release = None
        robot.plan_start_pos = (robot.x, robot.y)
        robot.wait_remaining = 0.0
        robot.wait_duration = 1.0
        if robot.latest_safe_zone_id is not None and not _plan_id_matches(
            robot.latest_safe_zone_id.plan_id, msg.plan_id
        ):
            robot.latest_safe_zone_id = None

    def _on_release(self, name: str, msg: PlanRelease):
        robot = self.robots[name]
        if _plan_id_matches(msg.plan_id, robot.plan_id):
            robot.released_idx = max(robot.released_idx, int(msg.waypoint_id))
        else:
            robot.pending_release = msg

    def _on_safe_zone(self, name: str, msg: SafeZone):
        robot = self.robots[name]
        if robot.plan_id is None or _plan_id_matches(
            msg.id.plan_id, robot.plan_id
        ):
            robot.latest_safe_zone_id = msg.id

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = min(0.25, max(0.0, now - self.last_tick_time))
        self.last_tick_time = now

        if not self.goals_sent and now >= self.next_dispatch_time:
            self._dispatch_goals()

        stamp = self.get_clock().now().to_msg()
        for robot in self.robots.values():
            robot.advance(self.speed, dt)
            robot.progress_pub.publish(robot.build_progress_msg(stamp))

        if self._trace_fh is not None and self.goals_sent:
            if self._trace_t0 is None:
                self._trace_t0 = now
            frame = {
                't': round(now - self._trace_t0, 4),
                'robots': [
                    [
                        r.name,
                        round(r.x, 3),
                        round(r.y, 3),
                        round(r.yaw, 3),
                        r.compute_mode(),
                        1 if r.is_finished() else 0,
                        r.goal[0],
                        r.goal[1],
                    ]
                    for r in self.robots.values()
                ],
            }
            self._trace_fh.write(json.dumps(frame) + '\n')

        if self.goals_sent and now - self.last_status_log_time >= 2.0:
            self.last_status_log_time = now
            finished = sum(1 for r in self.robots.values() if r.is_finished())
            blocked = sum(1 for r in self.robots.values() if r.is_blocked())
            no_plan = sum(1 for r in self.robots.values() if not r.waypoints)
            moving = len(self.robots) - finished - blocked - no_plan
            self.get_logger().info(
                f'Status: finished={finished}/{len(self.robots)} '
                f'moving={moving} blocked={blocked} no_plan={no_plan}'
            )
            if moving == 0 and blocked > 0 and no_plan == 0:
                samples = [r for r in self.robots.values() if r.is_blocked()][:5]
                for s in samples:
                    wp = s.waypoints[s.waypoint_idx]
                    blockers = [
                        f'{b.name}>={b.required_progress:.0f}'
                        f'(at {self.robots[b.name].waypoint_idx - 1}/'
                        f'{len(self.robots[b.name].waypoints) - 1} '
                        f'v{self.robots[b.name].plan_id.plan_version})'
                        for b in wp.departure_blockers
                        if b.name in self.robots
                    ]
                    self.get_logger().info(
                        f'  STUCK {s.name} v{s.plan_id.plan_version} '
                        f'wp={s.waypoint_idx}/{len(s.waypoints) - 1} '
                        f'rel={s.released_idx} blockers={blockers}'
                    )

        if (
            self.goals_sent
            and not self.waiting_for_next_round
            and not self._round_completed_logged
            and all(r.is_finished() for r in self.robots.values())
        ):
            self.get_logger().info(
                f'Round {self.round_number} complete: all {len(self.robots)} robots reached goals'
            )
            if self.loop:
                for robot in self.robots.values():
                    robot.start, robot.goal = robot.goal, robot.start
                self.waiting_for_next_round = True
                self.goals_sent = False
                self.next_dispatch_time = now + self.loop_pause_sec
            else:
                self._round_completed_logged = True
                if self._trace_fh is not None:
                    self._trace_fh.flush()


def main():
    import sys

    if '--write-site-json' in sys.argv:
        idx = sys.argv.index('--write-site-json')
        out_path = sys.argv[idx + 1]
        num = int(sys.argv[idx + 2]) if len(sys.argv) > idx + 2 else 100
        with open(out_path, 'w', encoding='utf-8') as f:
            json.dump(build_site_json(num), f, indent=2)
            f.write('\n')
        return

    rclpy.init()
    node = FleetSwapDemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._trace_fh is not None:
            node._trace_fh.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
