"""Generate a TurtleBot3 world and robot model for the inspection patrol."""

import argparse
from dataclasses import dataclass
from math import cos, isfinite, pi, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from leap_patrol.route import Waypoint, load_route
from scene import add_board, add_camera, add_state_plugin


DEFAULT_ROUTE = Path(__file__).with_name('patrol_route.yaml')
CAMERA_X = 0.13
CAMERA_Z = 0.23
CAMERA_FRAME = 'inspection_camera_optical_frame'


@dataclass(frozen=True)
class Station:
    waypoint: Waypoint
    expected_id: int
    alternate_id: int | None
    board_distance: float

    @property
    def board_name(self):
        return f'patrol_sign_{self.waypoint.name}'

    def board_pose(self, face='front'):
        point = self.waypoint
        return (point.x + self.board_distance * cos(point.yaw),
                point.y + self.board_distance * sin(point.yaw),
                -2.0 if face == 'hidden' else CAMERA_Z + 0.01,
                point.yaw + (pi if face == 'back' else 0.0))


def load_stations(route):
    points = load_route(route)
    settings = yaml.safe_load(route.read_text(encoding='utf-8'))['waypoints']
    stations = []
    for point, row in zip(points, settings):
        expected = row.get('expected_id')
        alternate = row.get('alternate_id')
        distance = row.get('board_distance')
        if not point.name.isascii() or not point.name.isalnum():
            raise ValueError('Inspection station names must be ASCII letters or digits')
        if (type(expected) is not int or not 0 <= expected < 50 or
                (alternate is not None and (type(alternate) is not int or
                                            not 0 <= alternate < 50 or alternate == expected))):
            raise ValueError(f'{point.name}: invalid ArUco marker IDs')
        if type(distance) not in (int, float) or not isfinite(distance) or distance <= CAMERA_X:
            raise ValueError(f'{point.name}: board_distance must exceed the camera offset')
        stations.append(Station(point, expected, alternate, distance))
    return stations


def write_scene(tb3, stations, output):
    world_tree = ET.parse(tb3 / 'worlds/turtlebot3_world.world')
    world = world_tree.getroot().find('world')
    add_state_plugin(world)
    for station in stations:
        add_board(world, station.board_name, station.board_pose(), station.expected_id, station.alternate_id)

    robot_tree = ET.parse(tb3 / 'models/turtlebot3_burger/model.sdf')
    base_link = robot_tree.getroot().find("model/link[@name='base_link']")
    if base_link is None:
        raise ValueError('TurtleBot3 Burger model has no base_link for the camera')
    add_camera(base_link, pose=f'{CAMERA_X} 0 {CAMERA_Z} 0 0 0', fov='1.55')

    output.mkdir(parents=True, exist_ok=True)
    for tree, filename in ((world_tree, 'inspection.world'), (robot_tree, 'burger_camera.sdf')):
        ET.indent(tree)
        tree.write(output / filename, encoding='unicode')


if __name__ == '__main__':
    from ament_index_python.packages import get_package_share_directory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='directory for generated simulation assets')
    parser.add_argument('--route', type=Path, default=DEFAULT_ROUTE)
    args = parser.parse_args()
    stations = load_stations(args.route)
    write_scene(Path(get_package_share_directory('turtlebot3_gazebo')), stations, args.output)
