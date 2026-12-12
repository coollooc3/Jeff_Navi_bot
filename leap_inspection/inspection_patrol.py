"""Drive a TurtleBot3 inspection route and save each station's camera evidence."""

import argparse
from dataclasses import dataclass
import json
from math import cos, hypot, sin
import os
from pathlib import Path
import signal
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import StaticTransformBroadcaster

from leap_patrol.client import PatrolClient
from leap_patrol.mission import BUSY, Mission
from inspect_station import IMAGE_TOPIC, InspectionProbe, save_station_capture, sign_pose_request
from patrol_scene import CAMERA_FRAME, CAMERA_X, CAMERA_Z, DEFAULT_ROUTE, load_stations
from settle_window import SettleWindow
from task_route import station_rows


# With this world and its 18 cm markers, station signs subtend at least this
# fraction of the image width. Smaller detections belong to the background.
MIN_STATION_MARKER_FRACTION = 0.075


@dataclass
class PendingSettle:
    window: SettleWindow
    deadline: float
    future: Future


class InspectionPatrol(InspectionProbe):
    def __init__(self, stations, output, demo_swap):
        super().__init__('inspection_patrol')
        self.stations, self.output = stations, output
        self.demo_swap = demo_swap
        self.scene_stations = {station.waypoint.name: station for station in stations}
        self.inspection_started = set()
        self.scene_futures = {}
        self.scene_faces = {}
        self.settling = None
        self.events = []
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.mission = Mission(station.waypoint.name for station in stations)
        self.client = PatrolClient(self.mission, self.send_goal, self.write_status,
                                   inspect_arrival=self.inspect_arrival)
        self.status = self.create_publisher(String, '/inspection_patrol/status',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/inspection_patrol/swap_b', self.swap_service)
        self.create_service(Trigger, '/inspection_patrol/cancel', self.cancel_service)
        self.create_subscription(Odometry, '/odom', self.check_stationary, qos_profile_sensor_data)
        self.create_timer(0.1, self.expire_settling, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.tf = StaticTransformBroadcaster(self)

    def publish_camera_transform(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = CAMERA_FRAME
        transform.transform.translation.x = CAMERA_X
        transform.transform.translation.z = CAMERA_Z
        rotation = transform.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = -0.5, 0.5, -0.5, 0.5
        self.tf.sendTransform(transform)

    def event(self, kind, station, **details):
        self.events.append(dict(event=kind, station=station,
                                stamp_ns=self.get_clock().now().nanoseconds, **details))

    def patrol_status(self):
        return dict(state=self.mission.state, current_station=self.mission.current_name,
                    inspecting=self.client.inspection is not None, completed=self.mission.completed,
                    total=len(self.stations), reason=self.mission.reason,
                    navigation_status=self.client.last_nav_status, stations=station_rows(self.stations),
                    results=self.client.inspection_results)

    def write_status(self):
        data = self.patrol_status()
        self.status.publish(String(data=json.dumps(data)))
        data['events'] = self.events
        target = self.output / 'report.json'
        temporary = target.with_suffix('.tmp')
        temporary.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
        temporary.replace(target)

    def send_goal(self, index):
        point = self.stations[index].waypoint
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = point.x, point.y
        orientation = goal.pose.pose.orientation
        orientation.z, orientation.w = sin(point.yaw / 2), cos(point.yaw / 2)
        self.event('navigation_requested', point.name)
        token = self.client.active

        def feedback(message):
            if (self.demo_swap and token is self.client.active and self.mission.state == 'RUNNING'
                    and point.name == 'B' and 'B' not in self.scene_futures
                    and message.feedback.distance_remaining > 0.4):
                try:
                    self.request_swap(True)
                except ValueError as error:
                    self.get_logger().warning(str(error))

        return self.action.send_goal_async(goal, feedback_callback=feedback)

    def request_swap(self, alternate):
        self.request_scene('B', 'back' if alternate else 'front')

    def scene_pending(self, name):
        future = self.scene_futures.get(name)
        return future is not None and not future.done()

    def scene_editable(self, name):
        if self.mission.state == 'RUNNING':
            return name not in self.inspection_started
        return self.mission.state != 'CANCELING' and self.client.active is None

    def request_scene(self, name, face):
        station = self.scene_stations.get(name)
        if station is None:
            raise ValueError('现场没有这个工位')
        if face not in ('front', 'back', 'hidden') or (face == 'back' and station.alternate_id is None):
            raise ValueError(f'{name} 工位没有这个牌面')
        if not self.scene_editable(name):
            raise ValueError(f'{name} 工位开始检查后不可修改现场')
        if self.scene_pending(name):
            raise ValueError(f'{name} 工位正在等待 Gazebo 确认')
        if not self.scene.service_is_ready():
            raise ValueError('Gazebo 场景服务暂不可用')
        recorded_mission = self.mission if self.mission.state == 'RUNNING' else None
        if recorded_mission is not None:
            self.event('swap_requested', name, face=face, alternate=face == 'back')
        future = self.scene.call_async(sign_pose_request(station.board_name, station.board_pose(face)))
        self.scene_futures[name] = future

        def record_reply(future):
            try:
                success = future.result().success
            except Exception as error:
                self.get_logger().error(f'Scene change failed: {error}')
                success = False
            if success:
                self.scene_faces[name] = face
            else:
                self.scene_faces.pop(name, None)
            if recorded_mission is self.mission:
                self.event('swap_finished', name, success=success, face=face, alternate=face == 'back')
                self.write_status()

        future.add_done_callback(record_reply)

    def swap_service(self, request, response):
        try:
            self.request_swap(request.data)
        except ValueError as error:
            response.success, response.message = False, str(error)
        else:
            response.success, response.message = True, 'Scene change requested. Check report.json for confirmation.'
        return response

    def inspect_arrival(self, index):
        station = self.stations[index]
        name = station.waypoint.name
        self.inspection_started.add(name)
        arrived_at = self.get_clock().now().nanoseconds
        self.event('arrived', name)
        outcome = Future()

        def capture_when_still(done):
            if outcome.cancelled():
                return
            try:
                settled_at = done.result()
                clock_now = self.get_clock().now().nanoseconds
                capture_after = max(clock_now, settled_at)
                self.event('settled', name, odom_stamp_ns=settled_at)
                capture = self.begin_capture(clock_now, timeout=5.0,
                                             min_marker_fraction=MIN_STATION_MARKER_FRACTION,
                                             min_frame_stamp_ns=capture_after)
                capture.add_done_callback(lambda frame: self.record_capture(frame, outcome, station,
                                                                              arrived_at, capture_after))
            except Exception as error:
                outcome.set_exception(error)

        def begin(swap):
            if outcome.cancelled():
                return
            try:
                if swap is not None and not swap.result().success:
                    raise RuntimeError('Gazebo did not apply the requested sign change')
                future = Future()
                start = self.get_clock().now().nanoseconds
                self.settling = PendingSettle(SettleWindow(start), time.monotonic() + 5.0, future)
                future.add_done_callback(capture_when_still)
            except Exception as error:
                outcome.set_exception(error)

        scene_change = self.scene_futures.get(name)
        if scene_change is not None and not scene_change.done():
            scene_change.add_done_callback(begin)
        else:
            begin(scene_change)
        return outcome

    def check_stationary(self, msg):
        pending = self.settling
        if pending is None:
            return
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        velocity = msg.twist.twist
        if pending.window.observe(stamp_ns, hypot(velocity.linear.x, velocity.linear.y), velocity.angular.z):
            self.settling = None
            pending.future.set_result(stamp_ns)

    def expire_settling(self):
        if self.settling is not None and time.monotonic() >= self.settling.deadline:
            pending, self.settling = self.settling, None
            pending.future.set_exception(TimeoutError('里程计未在限时内确认停车稳定'))

    def record_capture(self, done, outcome, station, arrived_at, capture_after):
        if outcome.cancelled():
            return
        try:
            name = station.waypoint.name
            directory = self.output / name
            directory.mkdir()
            result = save_station_capture(done.result(), arrived_at, station.expected_id, directory, station=name,
                                          capture_after_ns=capture_after)
            if result['evidence_image']:
                result['evidence_image'] = f'{name}/{result["evidence_image"]}'
            self.event('inspection_saved', name, status=result['status'])
        except Exception as error:
            outcome.set_exception(error)
        else:
            outcome.set_result(result)

    def cancel_patrol(self):
        inspection = self.client.inspection
        requested = self.client.cancel()
        if inspection is not None:
            inspection.cancel()
        if self.settling is not None:
            pending, self.settling = self.settling, None
            pending.future.cancel()
        if self.capture is not None:
            self.capture.future.cancel()
        return requested

    def cancel_service(self, request, response):
        del request
        response.success = self.cancel_patrol()
        response.message = 'Cancellation requested' if response.success else 'No active inspection patrol'
        return response

    def stop_patrol(self):
        self.cancel_patrol()
        deadline = time.monotonic() + 3.0
        while self.client.active is not None and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='new directory for patrol report and station evidence')
    parser.add_argument('--route', type=Path, default=DEFAULT_ROUTE)
    parser.add_argument('--demo-swap-b', action='store_true', help='flip B as soon as it is navigating toward B')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '178' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('Run in the local simulation domain (ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1)')
    stations = load_stations(args.route)
    args.output.mkdir(parents=True)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    old_term = signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = InspectionPatrol(stations, args.output, args.demo_swap_b)
    try:
        node.wait_for_sim_clock(10)
        if not node.action.wait_for_server(timeout_sec=10) or not node.scene.wait_for_service(timeout_sec=10):
            raise RuntimeError('Wait for the inspection simulation to finish starting')
        camera_deadline = time.monotonic() + 10
        while node.last_frame is None and time.monotonic() < camera_deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.last_frame is None:
            raise RuntimeError(f'No simulated camera images on {IMAGE_TOPIC}')
        node.publish_camera_transform()
        node.client.start()
        deadline = time.monotonic() + 180
        while node.mission.state in BUSY and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.mission.state in BUSY and rclpy.ok():
            raise TimeoutError('Patrol exceeded 180 seconds')
        print((args.output / 'report.json').resolve())
        return 0 if node.mission.state == 'COMPLETED' else 1
    except (RuntimeError, TimeoutError, KeyboardInterrupt) as error:
        print(str(error) or 'Patrol interrupted')
        return 1
    finally:
        if rclpy.ok():
            node.stop_patrol()
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGTERM, old_term)


if __name__ == '__main__':
    raise SystemExit(main())
