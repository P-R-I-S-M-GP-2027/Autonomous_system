"""Check the tape line detector on synthetic shiny, speckled floors."""

from autonomous_nav.camera_perception import CameraPerceptionNode
from autonomous_nav.lane_lines import find_tape_lines, pick_lane
import cv2
import numpy as np
import pytest
import rclpy

H, W = 480, 640
HORIZON = 0.235
ROW = 0.61 * H


def floor(slopes, vanish_x=320, glare=False):
    rng = np.random.default_rng(1)
    speckle = cv2.GaussianBlur(rng.normal(0, 90, (H, W)).astype(np.float32), (5, 3), 0)
    image = 150 + speckle
    y0 = H * HORIZON
    rows, cols = np.mgrid[0:H, 0:W]
    for slope in slopes:
        centre = vanish_x + slope * (rows - y0)
        tape = (rows > y0) & (np.abs(cols - centre) < 0.045 * (rows - y0))
        image[tape] *= 0.6
    if glare:
        blob = np.exp(-((cols - 330) / 25.0) ** 2 - ((rows - 230) / 90.0) ** 2)
        image += 110 * blob
        image[(rows > 260) & (rows < 300)] += 60
    return cv2.cvtColor(np.clip(image, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)


def lane(image):
    lines, horizon = find_tape_lines(image, HORIZON, 0.09, 0.10)
    return [t and t.x_at(ROW, horizon) for t in pick_lane(lines, horizon, H, W)]


@pytest.mark.parametrize('glare', [False, True])
@pytest.mark.parametrize('vanish_x', [220, 320, 430])
def test_finds_both_tapes(vanish_x, glare):
    depth = ROW - H * HORIZON
    left, right = lane(floor([-1.05, 1.05], vanish_x, glare))
    assert left == pytest.approx(vanish_x - 1.05 * depth, abs=8)
    assert right == pytest.approx(vanish_x + 1.05 * depth, abs=8)


@pytest.mark.parametrize('glare', [False, True])
def test_bare_floor_has_no_lane(glare):
    assert lane(floor([], glare=glare)) == [None, None]


def test_single_tape_keeps_its_side():
    left, right = lane(floor([-1.05]))
    assert left is not None
    assert right is None


def test_follows_the_last_piece_of_tape():
    whole, bare = floor([-1.05, 1.05]), floor([])
    for end_row, seen in ((200, True), (300, True), (350, True), (470, False)):
        image = whole.copy()
        image[:end_row] = bare[:end_row]
        assert any(x is not None for x in lane(image)) == seen, end_row


def test_only_objects_inside_the_lane_are_obstacles():
    rclpy.init()
    try:
        node = CameraPerceptionNode()
        node.lane_method = 'lines'
        clear = floor([-1.05, 1.05], glare=True)
        clear[:180, 200:440] = (200, 60, 0)  # A blue wall behind the lane
        in_lane, beside = clear.copy(), clear.copy()
        in_lane[150:240, 300:350] = (0, 0, 200)
        beside[150:240, 20:70] = (0, 0, 200)
        beside[380:392, 330:380] = (150, 150, 60)  # A flat mark inside the lane
        dark = clear.copy()
        dark[150:240, 300:350] = 15
        seen = [node.process_image(i)[3] for i in (clear, beside, in_lane, dark)]
        assert seen == [False, False, True, True]
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
