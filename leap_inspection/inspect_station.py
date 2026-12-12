"""Swap the simulated sign, sample the camera, or verify a live 7-to-9 change."""

import argparse
from dataclasses import dataclass
import json
from math import cos, sin
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from gazebo_msgs.srv import SetEntityState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import Image

from observation_window import REQUIRED_FRAMES, ObservationWindow
from scene import BACK_ID, BOARD_NAME, FRONT_ID, board_pose
from station_result import station_result
from vision import MarkerDetector


IMAGE_TOPIC = '/inspection/camera/image_raw'
STATE_SERVICE = '/inspection_sim/set_entity_state'


@dataclass
class Observation:
    stamp_ns: int
    image: np.ndarray
    corners: list
    ids: np.ndarray | None
    visible_ids: tuple[int, ...] | None = None

    @property
    def marker_ids(self):
        return () if self.ids is None else tuple(sorted(int(i) for i in self.ids.flat))

    def near_markers(self, min_image_fraction):
        if self.ids is None or min_image_fraction <= 0:
            return self
        minimum = self.image.shape[1] * min_image_fraction
        indices = []
        for index, corner in enumerate(self.corners):
            points = corner.reshape(4, 2)
            mean_side = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1).mean()
            if mean_side >= minimum:
                indices.append(index)
        return Observation(self.stamp_ns, self.image, [self.corners[index] for index in indices],
                           self.ids[indices] if indices else None, self.marker_ids)


@dataclass
class StationCapture:
    future: Future
    window: ObservationWindow
    deadline: float
    last_clock_ns: int
    min_marker_fraction: float
    observation: Observation | None = None


def image_stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def sign_pose_request(name, pose):
    request = SetEntityState.Request()
    request.state.name = name
    request.state.reference_frame = 'world'
    x, y, z, yaw = pose
    position = request.state.pose.position
    position.x, position.y, position.z = x, y, z
    orientation = request.state.pose.orientation
    orientation.z, orientation.w = sin(yaw / 2), cos(yaw / 2)
    return request


def rgb_frame(msg):
    """Read the Gazebo RGB camera, including any row padding in the ROS image."""
    if msg.encoding != 'rgb8':
        raise ValueError(f'Expected Gazebo rgb8 image, received {msg.encoding}')
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    return rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


class InspectionProbe(Node):
    def __init__(self, name='inspection_probe'):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.detector = MarkerDetector()
        self.last_frame = None
        self.capture = None
        self.create_subscription(Image, IMAGE_TOPIC, self.receive_image, qos_profile_sensor_data)
        self.scene = self.create_client(SetEntityState, STATE_SERVICE)
        self.create_timer(0.05, self.poll_capture, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_image(self, msg):
        self.last_frame = msg
        self.poll_capture()
        capture = self.capture
        if capture is None or not capture.window.accept_stamp(image_stamp_ns(msg)):
            return
        try:
            observation = self.detect(msg).near_markers(capture.min_marker_fraction)
        except (ValueError, cv2.error) as error:
            self.finish_capture(error=error)
            return
        capture.observation = observation
        stable = capture.window.record_ids(observation.marker_ids)
        if stable and observation.marker_ids:
            self.finish_capture()

    def detect(self, msg):
        image = rgb_frame(msg)
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        corners, ids = self.detector.detect(gray)
        return Observation(image_stamp_ns(msg), image, corners, ids)

    def wait_for_sim_clock(self, timeout):
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns > 0:
                return now_ns
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
        raise TimeoutError('No running Gazebo /clock')

    def begin_capture(self, arrived_at_ns, timeout, *, min_marker_fraction=0.0, min_frame_stamp_ns=0):
        """Open a bounded camera window and return immediately for the caller."""
        if self.capture is not None:
            raise RuntimeError('An inspection is already running')
        now_ns = self.get_clock().now().nanoseconds
        if not 0 < arrived_at_ns <= now_ns:
            raise ValueError('Arrival must be in the current Gazebo /clock timeline')
        future = Future()
        self.capture = StationCapture(future, ObservationWindow(max(arrived_at_ns, min_frame_stamp_ns)),
                                      time.monotonic() + timeout, now_ns, min_marker_fraction)
        return future

    def poll_capture(self):
        capture = self.capture
        if capture is None:
            return
        if capture.future.cancelled():
            self.capture = None
            return
        now_ns = self.get_clock().now().nanoseconds
        if now_ns < capture.last_clock_ns:
            self.finish_capture(error=RuntimeError('Gazebo clock went backwards during inspection'))
            return
        capture.last_clock_ns = now_ns
        if time.monotonic() >= capture.deadline:
            if capture.window.saw_marker:
                self.finish_capture(error=TimeoutError('Camera received frames but marker IDs were unstable'))
            else:
                self.finish_capture()

    def finish_capture(self, error=None):
        capture, self.capture = self.capture, None
        if error is not None:
            capture.future.set_exception(error)
        else:
            capture.future.set_result(capture)

    def swap_sign(self, face, timeout):
        if not self.scene.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'No Gazebo service at {STATE_SERVICE}')
        future = self.scene.call_async(sign_pose_request(BOARD_NAME, board_pose(face)))
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f'No reply from {STATE_SERVICE}')
        if not future.result().success:
            raise RuntimeError(f'Gazebo rejected the pose change for {BOARD_NAME}')

    def observe(self, timeout, after_stamp_ns=-1, expected_ids=None):
        deadline = time.monotonic() + timeout
        window = ObservationWindow(after_stamp_ns)
        while (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
            msg = self.last_frame
            if msg is None or not window.accept_stamp(image_stamp_ns(msg)):
                continue
            observation = self.detect(msg)
            marker_ids = observation.marker_ids
            if window.record_ids(marker_ids) and (expected_ids is None or marker_ids == expected_ids):
                return observation

        if window.last_ids is None:
            raise TimeoutError(f'No fresh camera images on {IMAGE_TOPIC}')
        raise TimeoutError(f'No matching stable observation. Last camera IDs were {list(window.last_ids)}')


def save_observation(observation, output, label, consecutive_frames=REQUIRED_FRAMES):
    data = {
        'observed_ids': list(observation.marker_ids),
        'image_stamp_ns': observation.stamp_ns,
        'consecutive_frames': consecutive_frames,
    }
    if observation.visible_ids is not None:
        data['visible_ids'] = list(observation.visible_ids)
    if output is not None:
        raw = cv2.cvtColor(observation.image, cv2.COLOR_RGB2BGR)
        marked = raw.copy()
        if observation.ids is not None:
            cv2.aruco.drawDetectedMarkers(marked, observation.corners, observation.ids)
        for kind, frame in (('raw', raw), ('marked', marked)):
            ok, png = cv2.imencode('.png', frame)
            if not ok:
                raise RuntimeError(f'Cannot encode {label}_{kind}.png')
            filename = f'{label}_{kind}.png'
            (output / filename).write_bytes(png.tobytes())
            data[f'{kind}_image'] = filename
    return data


def save_station_capture(capture, arrived_at_ns, expected_id, output, station='B', *, capture_after_ns=None):
    result = {'arrival_stamp_ns': arrived_at_ns, 'skipped_frames': capture.window.skipped_frames}
    if capture_after_ns is not None:
        result['capture_after_ns'] = capture_after_ns
    observation = capture.observation
    if observation is None:
        result.update(station_result(station, expected_id, None, None))
    else:
        result.update(save_observation(observation, output, f'station_{station.lower()}', capture.window.consecutive))
        result.update(station_result(station, expected_id, result['observed_ids'], result['marked_image']))
    (output / 'report.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=15.0, help='seconds per operation')
    commands = parser.add_subparsers(dest='command', required=True)
    swap = commands.add_parser('swap', help='show one face or remove the sign from view')
    swap.add_argument('face', choices=[str(FRONT_ID), str(BACK_ID), 'empty'])
    observe = commands.add_parser('observe', help='report IDs in three consecutive fresh camera frames')
    observe.add_argument('--output', type=Path, help='new folder for the camera images')
    inspect = commands.add_parser('inspect', help='inspect B using only frames captured after the command starts')
    inspect.add_argument('expected_id', type=int, choices=range(50), metavar='EXPECTED_ID')
    inspect.add_argument('output', type=Path, help='new folder for the report and camera images')
    verify = commands.add_parser('verify', help='change the live scene and save camera evidence')
    verify.add_argument('output', type=Path, help='new folder for PNGs and JSON')
    args = parser.parse_args()
    if not 0 < args.timeout < float('inf'):
        parser.error('--timeout must be finite and positive')

    rclpy.init(args=[])
    probe = InspectionProbe()
    try:
        if args.command == 'swap':
            probe.swap_sign(args.face, args.timeout)
            print(json.dumps({'scene_pose_set': args.face}))
        elif args.command == 'observe':
            observation = probe.observe(args.timeout)
            if args.output is not None:
                args.output.mkdir(parents=True)
            print(json.dumps(save_observation(observation, args.output, 'observation')))
        elif args.command == 'inspect':
            arrived_at_ns = probe.wait_for_sim_clock(args.timeout)
            future = probe.begin_capture(arrived_at_ns, args.timeout)
            rclpy.spin_until_future_complete(probe, future)
            args.output.mkdir(parents=True)
            print(json.dumps(save_station_capture(future.result(), arrived_at_ns, args.expected_id, args.output)))
        else:
            args.output.mkdir(parents=True)
            report = {}
            last_stamp_ns = -1
            for marker_id, label in ((FRONT_ID, 'before_swap'), (BACK_ID, 'after_swap')):
                probe.swap_sign(str(marker_id), args.timeout)
                observation = probe.observe(args.timeout, last_stamp_ns, (marker_id,))
                report[label] = save_observation(observation, args.output, label)
                last_stamp_ns = observation.stamp_ns
                print(json.dumps(report[label]), flush=True)
            (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n',
                                                     encoding='utf-8')
    except (RuntimeError, TimeoutError, OSError, ValueError, cv2.error) as error:
        parser.exit(1, f'{error}\n')
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
