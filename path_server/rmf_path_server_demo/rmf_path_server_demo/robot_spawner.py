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

import http.server
import json
import os
import queue
import socketserver
import subprocess
import sys
import threading
from urllib.parse import parse_qs, urlparse

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_next_gen_reservation_msgs.msg import ReservationConfig
from rmf_prototype_msgs.msg import (
    Destination,
    DestinationConstraints,
    DestinationError,
    DestinationGoal,
    GraphElementKey,
    Participant,
    ParticipantList,
    Plan,
    Process,
    ProcessProgress,
    ProcessSpec,
    Progress,
    Region,
    TargetNode,
    TargetRegion,
)


# Global node reference for the HTTP request handler to access
spawner_node = None


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class DemoRequestHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def log_message(self, fmt, *args):
        # Direct server logs to ROS logger instead of stderr
        if spawner_node:
            spawner_node.get_logger().info(f'HTTP: {fmt % args}')
        else:
            super().log_message(fmt, *args)

    def do_GET(self):
        global spawner_node

        if self.path.startswith('/stream'):
            # Server-Sent Events (SSE) endpoint
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()

            q = queue.Queue(maxsize=1000)
            if spawner_node:
                spawner_node.add_client(q)
            try:
                while True:
                    try:
                        data = q.get(timeout=5.0)
                        self.wfile.write(f'data: {data}\n\n'.encode('utf-8'))
                        self.wfile.flush()
                    except queue.Empty:
                        # Send keep-alive comment to prevent connection timeouts
                        self.wfile.write(b': keep-alive\n\n')
                        self.wfile.flush()
            except Exception as e:
                if spawner_node:
                    spawner_node.get_logger().info(f'SSE Client disconnected: {e}')
            finally:
                if spawner_node:
                    spawner_node.remove_client(q)
            return

        elif self.path.startswith('/spawn'):
            # Parse query parameters
            query = parse_qs(urlparse(self.path).query)
            name = query.get('name', [''])[0]
            x = float(query.get('x', [0.0])[0])
            y = float(query.get('y', [0.0])[0])
            min_scale_str = query.get('min_action_scale', [None])[0]
            max_scale_str = query.get('max_action_scale', [None])[0]
            min_action_scale = float(min_scale_str) if min_scale_str is not None else None
            max_action_scale = float(max_scale_str) if max_scale_str is not None else None

            if spawner_node and name:
                spawner_node.spawn_robot(
                    name,
                    x,
                    y,
                    min_action_scale=min_action_scale,
                    max_action_scale=max_action_scale,
                )
                self.send_ok_response({'status': 'spawned', 'name': name, 'radius': 0.49})
            else:
                self.send_error_response('Missing name or spawner node inactive')
            return

        elif self.path.startswith('/reservation_config'):
            config = spawner_node.reservation_config if spawner_node else None
            self.send_ok_response(config or {})
            return

        elif self.path.startswith('/map'):
            map_data = spawner_node.current_map if spawner_node else None
            self.send_ok_response(map_data or {})
            return
        elif self.path.startswith('/config'):
            use_dest = spawner_node.use_destination_server if spawner_node else False
            site_file = spawner_node.site_file if spawner_node else ''
            docks = spawner_node.site_docks if spawner_node else []
            lanes = spawner_node.site_lanes if spawner_node else []
            locations = spawner_node.site_locations if spawner_node else []
            self.send_ok_response({
                'default_radius': 0.49,
                'use_destination_server': use_dest,
                'site_file': site_file,
                'docks': docks,
                'lanes': lanes,
                'locations': locations,
            })
            return

        elif self.path.startswith('/destination'):
            query = parse_qs(urlparse(self.path).query)
            name = query.get('name', [''])[0]
            x_str = query.get('x', [''])[0]
            y_str = query.get('y', [''])[0]
            arrival_process = query.get('arrival_process', [''])[0]
            departure_process = query.get('departure_process', [''])[0]

            if spawner_node and name:
                xs = [float(val) for val in x_str.split(',')] if x_str else []
                ys = [float(val) for val in y_str.split(',')] if y_str else []
                spawner_node.set_goals(
                    name,
                    xs,
                    ys,
                    arrival_process=arrival_process,
                    departure_process=departure_process,
                )
                self.send_ok_response({'status': 'goals_set', 'name': name})
            else:
                self.send_error_response('Missing name or spawner node inactive')
            return

        elif self.path.startswith('/send_scenario'):
            if spawner_node:
                spawner_node.send_scenario()
                self.send_ok_response({'status': 'scenario_sent'})
            else:
                self.send_error_response('Spawner node inactive')
            return

        elif self.path.startswith('/reset'):
            if spawner_node:
                spawner_node.reset_scenario()
                self.send_ok_response({'status': 'reset'})
            else:
                self.send_error_response('Spawner node inactive')
            return

        # Otherwise serve static files (rewrite '/' to configured default_page)
        if self.path == '/' or self.path.startswith('/?'):
            default_page = spawner_node.default_page if spawner_node else 'index.html'
            self.path = '/' + default_page.lstrip('/')
        super().do_GET()

    def send_ok_response(self, payload):
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(json.dumps(payload).encode('utf-8'))

    def send_error_response(self, message):
        self.send_response(400)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(json.dumps({'error': message}).encode('utf-8'))


class RobotSpawnerNode(Node):
    def __init__(self):
        super().__init__('robot_spawner')
        self.get_logger().info('Initializing Robot Spawner & HTTP Bridge Node...')

        # Parameters
        self.declare_parameter('use_destination_server', False)
        self.use_destination_server = self.get_parameter('use_destination_server').value
        self.declare_parameter('host', '127.0.0.1')
        self.host = str(self.get_parameter('host').value) or '127.0.0.1'
        self.declare_parameter('port', 8080)
        self.port = int(self.get_parameter('port').value)
        self.declare_parameter('site_file', '')
        self.site_file = str(self.get_parameter('site_file').value)
        self.declare_parameter('default_page', 'index.html')
        self.default_page = str(self.get_parameter('default_page').value) or 'index.html'
        self.site_docks, self.site_lanes, self.site_locations = self._load_site_docks(
            self.site_file
        )

        self.current_map = None
        self.active_processes = {}
        self.active_log_files = {}
        self.sse_clients = []
        self.sse_clients_lock = threading.Lock()
        self.robot_goals = {}
        self.robot_processes = {}
        self.odom_subs = {}
        self.plan_subs = {}
        self.progress_subs = {}
        self.process_subs = {}
        self.process_progress_subs = {}
        self.destination_subs = {}
        self.destination_error_subs = {}
        self.discovery_timer = None
        self.initial_goal_timer = None
        self.discovery_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST
        )

        self.reliable_transient_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.reliable_volatile_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Publishers for ROS 2 control plane
        self.discovery_pub = self.create_publisher(
            ParticipantList,
            '/destination/discovery',
            qos_profile=self.discovery_qos
        )
        self.plan_discovery_pub = self.create_publisher(
            ParticipantList,
            '/plan/discovery',
            qos_profile=self.discovery_qos
        )
        self.dest_publishers = {}
        self.dest_goal_publishers = {}

        # Forward the destination server's active reservation config.
        self.reservation_config = None
        self.reservation_config_sub = self.create_subscription(
            ReservationConfig,
            '/destination/reservation_config',
            self.reservation_config_callback,
            qos_profile=self.reliable_transient_qos
        )

        # Subscribe to map topic
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            qos_profile=self.reliable_transient_qos
        )
        # Get the package share directory and resolve static files path
        try:
            share_dir = get_package_share_directory('rmf_path_server_demo')
            self.web_dir = os.path.join(share_dir, 'www')
        except Exception as e:
            self.get_logger().error(f'Failed to locate share directory: {e}')
            self.web_dir = './www'

        # Start the HTTP server
        self.start_http_server(host=self.host, port=self.port)

    def start_http_server(self, host, port):
        def serve():
            def handler(*args, **kwargs):
                return DemoRequestHandler(
                    *args, directory=self.web_dir, **kwargs
                )
            try:
                with ThreadingHTTPServer((host, port), handler) as httpd:
                    self.get_logger().info(
                        f'Web server running on http://{host}:{port}/ serving {self.web_dir}'
                    )
                    httpd.serve_forever()
            except Exception as e:
                self.get_logger().error(f'HTTP Server error: {e}')

        self.web_thread = threading.Thread(target=serve, daemon=True)
        self.web_thread.start()

    # Client subscription handling for SSE
    def add_client(self, q):
        with self.sse_clients_lock:
            self.sse_clients.append(q)
            if self.current_map is not None:
                try:
                    q.put_nowait(json.dumps(self.current_map))
                except queue.Full:
                    pass
            self.get_logger().info(
                f'New SSE Client registered. Total clients: {len(self.sse_clients)}')

    def remove_client(self, q):
        with self.sse_clients_lock:
            if q in self.sse_clients:
                self.sse_clients.remove(q)
                self.get_logger().info(
                    f'SSE Client removed. Total clients: {len(self.sse_clients)}')

    def broadcast(self, data):
        with self.sse_clients_lock:
            for q in self.sse_clients:
                try:
                    q.put_nowait(data)
                except queue.Full:
                    # Drop messages for slow clients to avoid blocking ROS callbacks
                    pass

    def reservation_config_callback(self, msg):
        def region_to_dict(region):
            return {
                'hint': int(region.hint),
                'points': [float(point) for point in region.points],
            }

        config = {
            'type': 'reservation_config',
            'grid_size': float(msg.grid_size),
            'safe_sets': [
                {
                    'name': safe_set.name,
                    'region': region_to_dict(safe_set.region),
                }
                for safe_set in msg.safe_sets
            ],
            'parking_spots': [
                {
                    'name': spot.name,
                    'region': region_to_dict(spot.region),
                }
                for spot in msg.parking_spots
            ],
        }
        self.reservation_config = config
        self.get_logger().info(
            f"Received reservation config: {len(config['safe_sets'])} safe set(s), "
            f"{len(config['parking_spots'])} parking spot(s)"
        )
        self.broadcast(json.dumps(config))

    def map_callback(self, msg):
        data_list = list(msg.data)
        map_dict = {
            'type': 'map',
            'info': {
                'resolution': float(msg.info.resolution),
                'width': int(msg.info.width),
                'height': int(msg.info.height),
                'origin': {
                    'position': {
                        'x': float(msg.info.origin.position.x),
                        'y': float(msg.info.origin.position.y),
                        'z': float(msg.info.origin.position.z)
                    },
                    'orientation': {
                        'x': float(msg.info.origin.orientation.x),
                        'y': float(msg.info.origin.orientation.y),
                        'z': float(msg.info.origin.orientation.z),
                        'w': float(msg.info.origin.orientation.w)
                    }
                }
            },
            'data': data_list
        }
        self.current_map = map_dict
        self.broadcast(json.dumps(map_dict))

    def _load_site_docks(self, site_file_path):
        if not site_file_path or not os.path.exists(site_file_path):
            return [], [], []
        try:
            with open(site_file_path, 'r', encoding='utf-8') as f:
                site_data = json.load(f)
        except Exception as e:
            self.get_logger().error(f"Failed to read site_file '{site_file_path}': {e}")
            return [], [], []

        def extract_anchor_xy(pose):
            if isinstance(pose, list) and len(pose) >= 2:
                return (float(pose[0]), float(pose[1]))
            if isinstance(pose, dict):
                t2d = pose.get('Translate2D')
                if isinstance(t2d, list) and len(t2d) >= 2:
                    return (float(t2d[0]), float(t2d[1]))
            return None

        anchors = {}
        for anchor_id, pose in site_data.get('anchors', {}).items():
            xy = extract_anchor_xy(pose)
            if xy is not None:
                anchors[str(anchor_id)] = xy
        for level_data in site_data.get('levels', {}).values():
            if not isinstance(level_data, dict):
                continue
            for anchor_id, pose in level_data.get('anchors', {}).items():
                xy = extract_anchor_xy(pose)
                if xy is not None:
                    anchors[str(anchor_id)] = xy

        docks = []
        nav_lanes = []
        neighbors = {}
        guided = site_data.get('navigation', {}).get('guided', {})
        lanes = guided.get('lanes', {})
        for lane_id, lane_data in lanes.items():
            if not isinstance(lane_data, dict):
                continue
            lane_anchors = lane_data.get('anchors')
            if isinstance(lane_anchors, list) and len(lane_anchors) >= 2:
                left_id = str(lane_anchors[0])
                right_id = str(lane_anchors[1])
            else:
                left_id = str(lane_data.get('left', ''))
                right_id = str(lane_data.get('right', ''))
            if left_id not in anchors or right_id not in anchors:
                continue
            lx, ly = anchors[left_id]
            rx, ry = anchors[right_id]
            neighbors.setdefault(left_id, []).append((rx, ry))
            neighbors.setdefault(right_id, []).append((lx, ly))
            forward = lane_data.get('forward', {})
            is_dock = isinstance(forward, dict) and isinstance(forward.get('dock'), dict)
            nav_lanes.append({
                'x1': lx,
                'y1': ly,
                'x2': rx,
                'y2': ry,
                'is_dock': is_dock,
            })

        site_locations = []
        locations = guided.get('locations', {})
        for loc_id, loc_data in locations.items():
            if not isinstance(loc_data, dict):
                continue
            anchor_id = str(loc_data.get('anchor', ''))
            if anchor_id not in anchors:
                continue
            rx, ry = anchors[anchor_id]
            loc_name = str(loc_data.get('name', f'location_{loc_id}'))
            site_locations.append({
                'name': loc_name,
                'x': rx,
                'y': ry,
            })
            tags = loc_data.get('tags', [])
            if isinstance(tags, list) and any(
                t == 'ParkingSpot' or (isinstance(t, dict) and 'ParkingSpot' in t)
                for t in tags
            ):
                continue
            anchor_neighbors = neighbors.get(anchor_id, [])
            if len(anchor_neighbors) != 1:
                continue
            lx, ly = anchor_neighbors[0]
            duration = float(loc_data.get('dock_duration', 3.0))
            docks.append({
                'name': loc_name,
                'entry_x': lx,
                'entry_y': ly,
                'x': rx,
                'y': ry,
                'duration': duration,
            })
        return docks, nav_lanes, site_locations

    # Spawns a mock simulator node
    def spawn_robot(self, name, x, y, min_action_scale=None, max_action_scale=None):
        if name in self.active_processes:
            poll = self.active_processes[name].poll()
            if poll is None:
                self.get_logger().info(f"Robot '{name}' is already running.")
                return

        self.get_logger().info(f"Spawning robot '{name}' at ({x:.2f}, {y:.2f})")

        cmd = [
            'ros2', 'run', 'rmf_mock_robot_sim', 'rmf_mock_robot_sim',
            '--ros-args',
            '-p', f'robot_name:={name}',
            '-p', f'initial_x:={x}',
            '-p', f'initial_y:={y}',
            '-p', 'publish_discovery:=false'
        ]
        if self.site_file:
            cmd.extend(['-p', f'site_file:={self.site_file}'])
        if min_action_scale is not None:
            cmd.extend(['-p', f'action_time_min_scale:={float(min_action_scale)}'])
        if max_action_scale is not None:
            cmd.extend(['-p', f'action_time_max_scale:={float(max_action_scale)}'])

        try:
            os.makedirs('mock_sim_logs', exist_ok=True)
            log_file = open(f'mock_sim_logs/{name}.log', 'w')
            self.active_log_files[name] = log_file

            proc = subprocess.Popen(
                cmd,
                stdout=log_file,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid if sys.platform != 'win32' else None
            )
            self.active_processes[name] = proc
            self.get_logger().info(f"Spawned process for '{name}' successfully (PID {proc.pid})")

            # Subscribe to this robot's topics dynamically
            self.subscribe_to_odom(name)
            self.subscribe_to_plan(name)
            self.subscribe_to_progress(name)
            self.subscribe_to_process(name)
            self.subscribe_to_process_progress(name)
            self.subscribe_to_destination(name)
            self.subscribe_to_destination_error(name)

        except Exception as e:
            self.get_logger().error(f'Failed to spawn robot process: {e}')

    def subscribe_to_odom(self, name):
        if name in self.odom_subs:
            return

        self.get_logger().info(f"Subscribing to dynamic odom topic for '{name}'")

        # Capture the name closure correctly
        def odom_callback(msg, r_name=name):
            x = msg.pose.pose.position.x
            y = msg.pose.pose.position.y
            data = json.dumps({
                'type': 'odom',
                'name': r_name,
                'x': x,
                'y': y
            })
            self.broadcast(data)

        self.odom_subs[name] = self.create_subscription(
            Odometry,
            f'{name}/odom',
            odom_callback,
            qos_profile=10
        )

    def subscribe_to_plan(self, name):
        if name in self.plan_subs:
            return

        self.get_logger().info(f"Subscribing to dynamic plan topic for '{name}'")

        def plan_callback(msg, r_name=name):
            wps = []
            for wp in msg.waypoints:
                blockers = []
                for blocker in wp.departure_blockers:
                    blockers.append({
                        'name': blocker.name,
                        'required_progress': float(blocker.required_progress)
                    })
                wps.append({
                    'x': float(wp.position[0]),
                    'y': float(wp.position[1]),
                    'progress': float(wp.progress),
                    'departure_blockers': blockers,
                    'arrival_process': str(wp.arrival_process.body),
                    'departure_process': str(wp.departure_process.body),
                })
            data = json.dumps({
                'type': 'plan',
                'name': r_name,
                'plan_version': int(msg.plan_id.plan_version),
                'waypoints': wps
            })
            self.broadcast(data)

        self.plan_subs[name] = self.create_subscription(
            Plan,
            f'{name}/plan',
            plan_callback,
            qos_profile=self.reliable_transient_qos
        )

    def subscribe_to_progress(self, name):
        if name in self.progress_subs:
            return

        self.get_logger().info(f"Subscribing to dynamic progress topic for '{name}'")

        def progress_callback(msg, r_name=name):
            data = json.dumps({
                'type': 'progress',
                'name': r_name,
                'progress': float(msg.progress)
            })
            self.broadcast(data)

        self.progress_subs[name] = self.create_subscription(
            Progress,
            f'{name}/plan/progress',
            progress_callback,
            qos_profile=self.reliable_transient_qos
        )

    def subscribe_to_process(self, name):
        if name in self.process_subs:
            return

        self.get_logger().info(f"Subscribing to dynamic process topic for '{name}'")

        def process_callback(msg, r_name=name):
            data = json.dumps({
                'type': 'process',
                'name': r_name,
                'plan_version': int(msg.process_id.plan_id.plan_version),
                'waypoint_id': int(msg.process_id.waypoint_id),
                'phase': int(msg.process_id.phase),
                'process': str(msg.spec.body),
                'executor_type': str(msg.spec.executor_type),
                'interruptible': bool(msg.spec.interruptible),
            })
            self.broadcast(data)

        self.process_subs[name] = self.create_subscription(
            Process,
            f'{name}/plan/process',
            process_callback,
            qos_profile=self.reliable_transient_qos
        )

    def subscribe_to_process_progress(self, name):
        if name in self.process_progress_subs:
            return

        self.get_logger().info(
            f"Subscribing to dynamic process progress topic for '{name}'"
        )

        def process_progress_callback(msg, r_name=name):
            data = json.dumps({
                'type': 'process_progress',
                'name': r_name,
                'plan_version': int(msg.process_id.plan_id.plan_version),
                'waypoint_id': int(msg.process_id.waypoint_id),
                'phase': int(msg.process_id.phase),
                'status': int(msg.status),
                'error': '',
            })
            self.broadcast(data)

        self.process_progress_subs[name] = self.create_subscription(
            ProcessProgress,
            f'{name}/plan/process/progress',
            process_progress_callback,
            qos_profile=self.reliable_transient_qos
        )

    def subscribe_to_destination(self, name):
        if name in self.destination_subs:
            return

        self.get_logger().info(f"Subscribing to dynamic destination topic for '{name}'")

        def destination_callback(msg, r_name=name):
            try:
                if msg.constraints.regions:
                    region = msg.constraints.regions[0].region
                    if (region.hint == Region.HINT_AXIS_ALIGNED_RECTANGLE
                            and len(region.points) >= 2):
                        gx = region.points[0]
                        gy = region.points[1]
                        data = json.dumps({
                            'type': 'active_destination',
                            'name': r_name,
                            'x': gx,
                            'y': gy
                        })
                        self.broadcast(data)
            except Exception as e:
                self.get_logger().error(f'Error parsing destination message: {e}')

        self.destination_subs[name] = self.create_subscription(
            Destination,
            f'{name}/destination',
            destination_callback,
            qos_profile=self.reliable_volatile_qos
        )

    def subscribe_to_destination_error(self, name):
        if name in self.destination_error_subs:
            return

        self.get_logger().info(
            f"Subscribing to destination error topic for '{name}'")

        def error_callback(msg, r_name=name):
            data = json.dumps({
                'type': 'destination_error',
                'name': r_name,
                'code': int(msg.error.code),
                'message': msg.error.message,
            })
            self.get_logger().warn(
                f"Destination rejected for '{r_name}': {msg.error.message}")
            self.broadcast(data)

        self.destination_error_subs[name] = self.create_subscription(
            DestinationError,
            f'{name}/destination/error',
            error_callback,
            qos_profile=self.reliable_volatile_qos
        )

    def set_goal(self, name, x, y, arrival_process='', departure_process=''):
        self.set_goals(
            name,
            [x],
            [y],
            arrival_process=arrival_process,
            departure_process=departure_process,
        )

    def set_goals(self, name, xs, ys, arrival_process='', departure_process=''):
        goals = list(zip(xs, ys))
        self.get_logger().info(
            f"Setting goals for '{name}' to {goals} "
            f"(arrival_process='{arrival_process}', departure_process='{departure_process}')"
        )
        self.robot_goals[name] = goals
        self.robot_processes[name] = (str(arrival_process or ''), str(departure_process or ''))
        if self.discovery_timer:
            self.publish_destination(name)

    def ensure_destination_publisher(self, name):
        if self.use_destination_server:
            if name not in self.dest_goal_publishers:
                self.dest_goal_publishers[name] = self.create_publisher(
                    DestinationGoal,
                    f'{name}/destination/goal',
                    qos_profile=self.reliable_transient_qos
                )
            return

        if name not in self.dest_publishers:
            self.dest_publishers[name] = self.create_publisher(
                Destination,
                f'{name}/destination',
                qos_profile=self.reliable_transient_qos
            )

    def destination_subscription_ready(self, name):
        if self.use_destination_server:
            topic = f'{name}/destination/goal'
        else:
            topic = f'{name}/destination'
        return self.count_subscribers(topic) >= 1

    def _find_dock_node_name(self, gx, gy):
        for dock in self.site_docks:
            if abs(dock['x'] - float(gx)) < 0.35 and abs(dock['y'] - float(gy)) < 0.35:
                return dock['name']
        for loc in self.site_locations:
            if abs(loc['x'] - float(gx)) < 0.35 and abs(loc['y'] - float(gy)) < 0.35:
                return loc['name']
        return None

    def publish_destination(self, name):
        import uuid
        goals = self.robot_goals.get(name, [])
        if not goals:
            return

        self.ensure_destination_publisher(name)

        arrival_process, departure_process = self.robot_processes.get(name, ('', ''))

        if self.use_destination_server:
            goal_msg = DestinationGoal()
            goal_msg.session.uuid = list(uuid.uuid4().bytes)

            for gx, gy in goals:
                constraint = DestinationConstraints()
                target_region = TargetRegion()
                target_region.region.hint = Region.HINT_AXIS_ALIGNED_RECTANGLE
                target_region.region.points = [
                    float(gx),
                    float(gy),
                    float(gx + 1.0),
                    float(gy + 1.0)
                ]
                constraint.regions.append(target_region)
                dock_name = self._find_dock_node_name(gx, gy)
                if dock_name:
                    target_node = TargetNode()
                    target_node.key = GraphElementKey(name=[str(dock_name)])
                    constraint.nodes.append(target_node)
                constraint.arrival_process = ProcessSpec(
                    executor_type='crossflow' if arrival_process else '',
                    body=arrival_process,
                )
                constraint.departure_process = ProcessSpec(
                    executor_type='crossflow' if departure_process else '',
                    body=departure_process,
                )
                goal_msg.one_of.append(constraint)

            goal_msg.cost_bias = [0.0] * len(goals)

            self.dest_goal_publishers[name].publish(goal_msg)
            self.get_logger().info(
                f"Published DestinationGoal for '{name}' with {len(goals)} options, "
                f'session {goal_msg.session.uuid}'
            )

        else:
            gx, gy = goals[0]
            dest_msg = Destination()
            dest_msg.session.uuid = list(uuid.uuid4().bytes)

            constraint = DestinationConstraints()
            target_region = TargetRegion()
            target_region.region.hint = Region.HINT_AXIS_ALIGNED_RECTANGLE
            target_region.region.points = [
                float(gx),
                float(gy),
                float(gx + 1.0),
                float(gy + 1.0)
            ]
            constraint.regions.append(target_region)
            dock_name = self._find_dock_node_name(gx, gy)
            if dock_name:
                target_node = TargetNode()
                target_node.key = GraphElementKey(name=[str(dock_name)])
                constraint.nodes.append(target_node)
            constraint.arrival_process = ProcessSpec(
                executor_type='crossflow' if arrival_process else '',
                body=arrival_process,
            )
            constraint.departure_process = ProcessSpec(
                executor_type='crossflow' if departure_process else '',
                body=departure_process,
            )
            dest_msg.constraints = constraint

            self.dest_publishers[name].publish(dest_msg)
            self.get_logger().info(
                f"Published Destination for '{name}' to ({gx}, {gy}) with UUID "
                f'{dest_msg.session.uuid}'
            )

    def send_scenario(self):
        self.get_logger().info('Broadcasting scenario goals and discovery...')

        # 1. Publish discovery list containing all active robots
        discovery_msg = ParticipantList()
        for name in self.active_processes.keys():
            p = Participant()
            p.name = name
            p.components = []
            discovery_msg.participants.append(p)

        self.discovery_pub.publish(discovery_msg)
        self.plan_discovery_pub.publish(discovery_msg)

        # Set up a periodic timer in the ROS node to maintain the discovery heartbeats
        if self.discovery_timer:
            self.discovery_timer.cancel()

        def timer_callback():
            self.discovery_pub.publish(discovery_msg)
            self.plan_discovery_pub.publish(discovery_msg)

        self.discovery_timer = self.create_timer(1.0, timer_callback)

        if self.initial_goal_timer:
            self.initial_goal_timer.cancel()

        for name in self.robot_goals.keys():
            self.ensure_destination_publisher(name)

        def publish_initial_goals_when_ready():
            if not all(
                self.destination_subscription_ready(name)
                for name in self.robot_goals.keys()
            ):
                return

            self.initial_goal_timer.cancel()
            self.initial_goal_timer = None
            for name in self.robot_goals.keys():
                self.publish_destination(name)

        self.initial_goal_timer = self.create_timer(
            0.1, publish_initial_goals_when_ready)

    def reset_scenario(self):
        self.get_logger().info(
            'Resetting scenario, shutting down all simulator processes...')

        # Stop discovery timer
        if self.discovery_timer:
            self.discovery_timer.cancel()
            self.discovery_timer = None
        if self.initial_goal_timer:
            self.initial_goal_timer.cancel()
            self.initial_goal_timer = None

        # Kill all mock robot subprocesses
        for name, proc in self.active_processes.items():
            if proc.poll() is None:
                self.get_logger().info(f"Terminating '{name}' simulator process (PID {proc.pid})")
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()

        # Also run a clean pkill to kill any orphaned or untracked mock robot sims
        try:
            subprocess.run(
                ['pkill', '-f', 'rmf_mock_robot_sim'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )
        except Exception:
            pass

        self.active_processes.clear()
        for log_file in self.active_log_files.values():
            try:
                log_file.close()
            except Exception:
                pass
        self.active_log_files.clear()
        self.robot_goals.clear()
        self.robot_processes.clear()

        # Destroy subscriptions and publishers
        for sub in self.odom_subs.values():
            self.destroy_subscription(sub)
        self.odom_subs.clear()

        for sub in self.plan_subs.values():
            self.destroy_subscription(sub)
        self.plan_subs.clear()

        for sub in self.progress_subs.values():
            self.destroy_subscription(sub)
        self.progress_subs.clear()

        for sub in self.process_subs.values():
            self.destroy_subscription(sub)
        self.process_subs.clear()

        for sub in self.process_progress_subs.values():
            self.destroy_subscription(sub)
        self.process_progress_subs.clear()

        for sub in self.destination_subs.values():
            self.destroy_subscription(sub)
        self.destination_subs.clear()

        for sub in self.destination_error_subs.values():
            self.destroy_subscription(sub)
        self.destination_error_subs.clear()

        for pub in self.dest_publishers.values():
            self.destroy_publisher(pub)
        self.dest_publishers.clear()

        for pub in self.dest_goal_publishers.values():
            self.destroy_publisher(pub)
        self.dest_goal_publishers.clear()

        self.get_logger().info('Reset complete.')

    def shutdown(self):
        self.reset_scenario()


def main(args=None):
    global spawner_node
    rclpy.init(args=args)
    spawner_node = RobotSpawnerNode()
    try:
        rclpy.spin(spawner_node)
    except KeyboardInterrupt:
        pass
    finally:
        spawner_node.shutdown()
        spawner_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
