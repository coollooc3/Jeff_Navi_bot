"""Generate a Gazebo Classic workcell with a two-sided ArUco sign."""

import argparse
from math import pi
from pathlib import Path
import xml.etree.ElementTree as ET

from vision import marker_pixels


BOARD_NAME = 'inspection_station_b_sign'
BOARD_X = 0.85
CAMERA_HEIGHT = 0.22
FRONT_ID = 7
BACK_ID = 9
MARKER_CELLS = 6  # 4x4 payload plus a one-cell border.
CELL_M = 0.03


def board_pose(face):
    lateral = 2.0 if face == 'empty' else 0.0
    yaw = pi if face == str(BACK_ID) else 0.0
    return BOARD_X, lateral, CAMERA_HEIGHT, yaw


def element(parent, tag, content=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    child.text = content
    return child


def box(link, name, position, size, color):
    visual = element(link, 'visual', name=name)
    element(visual, 'pose', ' '.join(str(value) for value in (*position, 0, 0, 0)))
    shape = element(element(visual, 'geometry'), 'box')
    element(shape, 'size', ' '.join(str(value) for value in size))
    material = element(visual, 'material')
    # OGRE's unlit pass renders plain SDF boxes white. Use emission for stable contrast.
    element(material, 'ambient', '0 0 0 1')
    element(material, 'diffuse', '0 0 0 1')
    element(material, 'emissive', color)


def fixed_model(world, name, pose):
    model = element(world, 'model', name=name)
    element(model, 'static', 'true')
    element(model, 'pose', pose)
    return element(model, 'link', name='body')


def add_state_plugin(world):
    state = element(world, 'plugin', name='inspection_scene_state',
                    filename='libgazebo_ros_state.so')
    element(element(state, 'ros'), 'namespace', '/inspection_sim')
    element(state, 'update_rate', '20.0')


def add_camera(link, pose='0 0 0 0 0 0', fov='1.05'):
    sensor = element(link, 'sensor', name='station_camera', type='camera')
    element(sensor, 'pose', pose)
    element(sensor, 'always_on', 'true')
    element(sensor, 'update_rate', '12')
    camera = element(sensor, 'camera')
    element(camera, 'horizontal_fov', fov)
    image = element(camera, 'image')
    element(image, 'width', '640')
    element(image, 'height', '480')
    element(image, 'format', 'R8G8B8')
    clip = element(camera, 'clip')
    element(clip, 'near', '0.05')
    element(clip, 'far', '5.0')
    ros_camera = element(sensor, 'plugin', name='inspection_ros_camera',
                         filename='libgazebo_ros_camera.so')
    element(element(ros_camera, 'ros'), 'namespace', '/inspection')
    element(ros_camera, 'camera_name', 'camera')
    element(ros_camera, 'frame_name', 'inspection_camera_optical_frame')


def add_board(world, name, pose, front_id, back_id):
    x, y, z, yaw = pose
    sign = fixed_model(world, name, f'{x} {y} {z} 0 0 {yaw}')
    box(sign, 'white_board', (0, 0, 0), (0.008, 0.24, 0.24), '1 1 1 1')
    for side, marker_id in ((-1, front_id), (1, back_id)):
        if marker_id is None:
            continue
        pixels = marker_pixels(marker_id, MARKER_CELLS)
        for row, col in zip(*((pixels == 0).nonzero())):
            # The camera looks along +X. Its image right is world -Y.
            # The back must have opposite local Y so flipping the board keeps it readable.
            y = -side * (MARKER_CELLS / 2 - 0.5 - col) * CELL_M
            z = (MARKER_CELLS / 2 - 0.5 - row) * CELL_M
            box(sign, f'aruco_{marker_id}_{row}_{col}', (side * 0.0045, y, z),
                (0.001, CELL_M, CELL_M), '0 0 0 1')


def world_xml():
    sdf = ET.Element('sdf', version='1.6')
    world = element(sdf, 'world', name='inspection_workcell')
    scene = element(world, 'scene')
    element(scene, 'background', '0.19 0.22 0.26 1')
    element(scene, 'shadows', 'false')
    element(scene, 'grid', 'false')
    add_state_plugin(world)

    camera_link = fixed_model(world, 'inspection_camera', f'0 0 {CAMERA_HEIGHT} 0 0 0')
    add_camera(camera_link)

    furniture = fixed_model(world, 'station_b', f'{BOARD_X} 0 0 0 0 0')
    box(furniture, 'floor', (0, 0, -0.025), (4, 4, 0.05), '0.26 0.29 0.33 1')
    box(furniture, 'panel', (0.22, 0, 0.25), (0.04, 0.95, 0.5), '0.13 0.24 0.32 1')
    box(furniture, 'stand', (0, 0, 0.055), (0.035, 0.06, 0.11), '0.27 0.35 0.40 1')
    add_board(world, BOARD_NAME, board_pose(str(FRONT_ID)), FRONT_ID, BACK_ID)

    ET.indent(sdf)
    return ET.tostring(sdf, encoding='unicode') + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path, help='output .world path')
    args = parser.parse_args()
    args.world.write_text(world_xml(), encoding='utf-8')
    print(args.world.resolve())
