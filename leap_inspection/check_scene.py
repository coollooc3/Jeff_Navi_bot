"""Confirm OpenCV can decode each sign face from its SDF visual geometry."""

from math import cos, sin
import xml.etree.ElementTree as ET

import numpy as np

from scene import BACK_ID, BOARD_NAME, FRONT_ID, board_pose, world_xml
from vision import MarkerDetector


def project_board(visuals, marker_id):
    """Project the facing boxes onto an ideal camera plane looking along +X."""
    _, _, _, yaw = board_pose(str(marker_id))
    image = np.full((320, 320), 160, dtype=np.uint8)
    scale = 1000  # Pixels per metre for the ideal projection.
    center = len(image) // 2
    for visual in visuals:
        x, y, z, *_ = map(float, visual.findtext('pose').split())
        world_x = cos(yaw) * x - sin(yaw) * y
        world_y = sin(yaw) * x + cos(yaw) * y
        board = visual.get('name') == 'white_board'
        if not board and world_x > 0:
            continue  # Hidden by the opaque board.
        _, width, height = map(float, visual.findtext('geometry/box/size').split())
        left = round(center + (-world_y - width / 2) * scale)
        right = round(center + (-world_y + width / 2) * scale)
        top = round(center + (-z - height / 2) * scale)
        bottom = round(center + (-z + height / 2) * scale)
        image[top:bottom, left:right] = 255 if board else 0
    return image


def main():
    world = ET.fromstring(world_xml())
    visuals = world.findall(f"world/model[@name='{BOARD_NAME}']/link/visual")
    detector = MarkerDetector()
    for marker_id in (FRONT_ID, BACK_ID):
        _, ids = detector.detect(project_board(visuals, marker_id))
        if ids is None or ids.flatten().tolist() != [marker_id]:
            raise SystemExit(f'SDF projection failed for ID {marker_id}. Detected {ids}')
        print(f'PASS: SDF projection decoded as ID {marker_id}')
    print('Checked projected SDF geometry. Gazebo camera capture requires the live probe.')


if __name__ == '__main__':
    main()
