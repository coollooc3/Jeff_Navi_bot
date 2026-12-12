"""ROS-side controller for the local inspection console."""

from datetime import datetime, timezone
from math import atan2, cos, isfinite
import os
from queue import Empty
import signal
import time

import cv2
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from console import map_png
from inspect_station import image_stamp_ns
from inspection_patrol import InspectionPatrol
from leap_patrol.mission import BUSY, Mission
from patrol_scene import load_stations
from task_route import select_stations, station_rows


class ConsolePatrol(InspectionPatrol):
    def __init__(self, console, stations, directory):
        self.console = console
        self.directory = directory
        self.catalog = tuple(stations)
        self.run_open = False
        self.ready = False
        self.map_seen = False
        self.sign_queries = {}
        self.scene_at_start = {}
        self.last_image_time = None
        self.last_jpeg_ns = None
        self.next_camera_update = 0.0
        super().__init__(stations, directory, demo_swap=False)
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.sign_reader = self.create_client(GetEntityState, '/inspection_sim/get_entity_state')
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self.update_console, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish_camera_transform()

    def receive_image(self, msg):
        self.last_image_time = time.monotonic()
        super().receive_image(msg)

    def sync_sign(self, name, station):
        if name in self.scene_faces or self.scene_pending(name) or not self.sign_reader.service_is_ready():
            return
        query = self.sign_queries.get(name)
        if query is not None and not query.done():
            return
        request = GetEntityState.Request()
        request.name = station.board_name
        request.reference_frame = 'world'

        def on_reply(future):
            try:
                response = future.result()
            except Exception as error:
                self.get_logger().warning(f'Sign state unavailable: {error}')
                return
            if response.success and name not in self.scene_faces and not self.scene_pending(name):
                position = response.state.pose.position
                q = response.state.pose.orientation
                yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                if position.z < 0:
                    self.scene_faces[name] = 'hidden'
                else:
                    self.scene_faces[name] = 'back' if cos(yaw - station.waypoint.yaw) < 0 else 'front'

        self.sign_queries[name] = self.sign_reader.call_async(request)
        self.sign_queries[name].add_done_callback(on_reply)

    def on_map(self, msg):
        info = msg.info
        if not info.width or not info.height or info.resolution <= 0:
            return
        if any(abs(getattr(info.origin.orientation, axis)) > 1e-6 for axis in 'xyz'):
            self.get_logger().error('Inspection console expects an axis-aligned map')
            return
        rows = [msg.data[i:i + info.width] for i in range(0, len(msg.data), info.width)]
        rows.reverse()  # OccupancyGrid row 0 is at the bottom.
        self.console.set_map(*map_png(rows, info.resolution, info.origin.position.x, info.origin.position.y))
        self.map_seen = True

    def robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return None
        point, q = transform.translation, transform.rotation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(isfinite(value) for value in (point.x, point.y, yaw)):
            return dict(x=point.x, y=point.y, yaw=yaw)
        return None

    def update_camera(self):
        now = time.monotonic()
        if self.last_frame is None or now < self.next_camera_update:
            return
        stamp_ns = image_stamp_ns(self.last_frame)
        if stamp_ns == self.last_jpeg_ns:
            return
        self.next_camera_update = now + 0.25
        try:
            observation = self.detect(self.last_frame)
            image = cv2.cvtColor(observation.image, cv2.COLOR_RGB2BGR)
            if observation.ids is not None:
                cv2.aruco.drawDetectedMarkers(image, observation.corners, observation.ids)
            ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 76])
        except (ValueError, cv2.error) as error:
            self.get_logger().warning(f'Camera preview unavailable: {error}')
            return
        if ok:
            self.console.set_camera(encoded.tobytes(), stamp_ns)
            self.last_jpeg_ns = stamp_ns

    def scene_status(self):
        return {name: dict(face=self.scene_faces.get(name), pending=self.scene_pending(name),
                           available=self.ready and name in self.scene_faces and self.scene_editable(name))
                for name in self.scene_stations}

    def patrol_status(self):
        return dict(super().patrol_status(), catalog=station_rows(self.catalog), scene=self.scene_status(),
                    scene_at_start=self.scene_at_start)

    def write_status(self):
        if self.run_open:
            super().write_status()
        self.console.set_report(dict(self.patrol_status(), events=list(self.events)), self.output)

    def start_run(self, data):
        if not self.ready:
            raise ValueError('等待地图、定位、相机和 Nav2 就绪')
        if self.mission.state in BUSY or self.client.active is not None:
            raise ValueError('当前任务仍在运行')
        if any(self.scene_pending(name) for name in self.scene_stations):
            raise ValueError('请等待现场换牌确认')
        stations = (select_stations(self.catalog, data['route']) if 'route' in data else self.catalog)
        mission = Mission(station.waypoint.name for station in stations)
        now = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S-%fZ')
        output = self.directory / ('patrol-' + now)
        output.mkdir(parents=True)
        self.output = output
        self.stations = stations
        self.mission = self.client.mission = mission
        self.run_open = True
        self.inspection_started.clear()
        self.events.clear()
        self.scene_futures.clear()
        self.scene_at_start = self.scene_faces.copy()
        self.client.start()

    def dispatch_command(self):
        try:
            command, data, reply = self.console.commands.get_nowait()
        except Empty:
            return
        if not reply.set_running_or_notify_cancel():
            return
        try:
            if command == 'start':
                self.start_run(data)
                message = '巡检已开始'
            elif command == 'swap':
                self.request_swap(data['alternate'])
                message = '已提交换牌请求'
            elif command == 'scene':
                self.request_scene(data['name'], data['face'])
                message = '已提交现场布置请求'
            else:
                if not self.cancel_patrol():
                    raise ValueError('当前没有可取消的巡检')
                message = '已请求取消'
        except (ValueError, OSError) as error:
            reply.set_result((False, str(error)))
        else:
            reply.set_result((True, message))

    def update_console(self):
        for name, station in self.scene_stations.items():
            self.sync_sign(name, station)
        robot = self.robot_pose()
        camera_fresh = self.last_image_time is not None and time.monotonic() - self.last_image_time < 2.0
        self.ready = (self.map_seen and robot is not None and camera_fresh
                      and len(self.scene_faces) == len(self.scene_stations)
                      and self.get_clock().now().nanoseconds > 0 and self.action.server_is_ready()
                      and self.scene.service_is_ready())
        scene = self.scene_status()
        b = scene.get('B', {})
        sign = dict(alternate=b.get('face') == 'back', known=b.get('face') is not None,
                    pending=b.get('pending', False), available=b.get('available', False))
        self.console.update(ready=self.ready, robot=robot, scene=scene, sign=sign)
        self.dispatch_command()
        self.update_camera()


def run_live(console, route, output):
    if os.environ.get('ROS_DOMAIN_ID') != '178' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Run in the local simulation domain (ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1)')

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    stations = load_stations(route)
    old_term = signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ConsolePatrol(console, stations, output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_patrol()
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGTERM, old_term)
