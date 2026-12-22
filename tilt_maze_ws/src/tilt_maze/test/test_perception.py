import math

import cv2
import numpy as np
import pytest
import synthetic
from tilt_maze.geometry import Grid
from tilt_maze.levels import cell_center, load_level
from tilt_maze.perception import (
    ColorRange, detect_ball, detect_markers, MapBuilder, OCCUPIED, PoseEstimator)
from tilt_maze.tracking import BallTracker
import yaml


@pytest.fixture(scope='module')
def vision(config_directory):
    text = (config_directory / 'vision.yaml').read_text(encoding='utf-8')
    return yaml.safe_load(text)['vision_node']['ros__parameters']


@pytest.fixture
def observe(vision, dimensions, camera):
    """Applique à une image la même chaîne que vision_node."""
    def run(image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        masks = {name: ColorRange(limits['low'], limits['high']).mask(hsv)
                 for name, limits in vision['colors'].items()}
        markers = detect_markers(masks['marker'], vision['pose']['min_marker_area'])
        estimator = PoseEstimator(dimensions, 1.0, 0.010, 0.05)
        return masks, estimator.estimate(markers, camera)
    return run


def find_ball(masks, pose, camera, dimensions, predicted=None):
    return detect_ball(masks['ball'], pose, camera, dimensions, 0.35, 0.60, predicted)


@pytest.mark.parametrize('roll, pitch', [(0, 0), (5, -4), (-6, 6)])
@pytest.mark.parametrize('ball', [(-0.27, 0.21), (0.27, -0.20), (0.03, 0.05)])
def test_ball_position(observe, camera, dimensions, roll, pitch, ball):
    masks, pose = observe(synthetic.render(ball=ball, roll=math.radians(roll),
                                           pitch=math.radians(pitch)))
    assert find_ball(masks, pose, camera, dimensions) == pytest.approx(ball, abs=0.001)


def test_ball_partly_hidden_by_a_wall(observe, camera, dimensions):
    """Bille collée au flanc d'un mur situé entre elle et la caméra."""
    wall = ((0.21, 0.0), (0.06, 0.06))
    ball = (0.24 + 0.012, 0.0)
    masks, pose = observe(synthetic.render(walls=[wall], ball=ball, pitch=math.radians(-6)))
    assert find_ball(masks, pose, camera, dimensions) == pytest.approx(ball, abs=0.002)


def test_no_ball_and_wrong_sizes(observe, camera, dimensions):
    masks, pose = observe(synthetic.render(goal=(0.27, -0.21)))
    assert find_ball(masks, pose, camera, dimensions) is None
    image = synthetic.render()
    cv2.circle(image, (500, 300), 30, synthetic.ORANGE, -1)      # trop grand
    cv2.circle(image, (400, 300), 4, synthetic.ORANGE, -1)       # trop petit
    masks, pose = observe(image)
    assert find_ball(masks, pose, camera, dimensions) is None


def test_prediction_picks_the_right_candidate(observe, camera, dimensions):
    image = synthetic.render(ball=(0.1, 0.1))
    decoy = synthetic.project([(-0.1, -0.1, 0.012)])[0]
    cv2.circle(image, tuple(int(v) for v in np.round(decoy)), 12, synthetic.ORANGE, -1)
    masks, pose = observe(image)
    assert find_ball(masks, pose, camera, dimensions) is None
    found = find_ball(masks, pose, camera, dimensions, predicted=np.array([0.11, 0.09]))
    assert found == pytest.approx((0.1, 0.1), abs=0.001)


def test_missing_marker_is_detected_on_the_image(observe):
    assert observe(synthetic.render(markers=(0, 1, 3)))[1] is None


def test_map_and_goal_from_images(observe, camera, dimensions, config_directory):
    level = load_level(config_directory / 'levels' / 'maze.yaml')
    walls = [(cell_center(i, j), (0.06, 0.06))
             for i in range(8) for j in range(10) if level.is_wall(i, j)]
    # La bille couvre une partie du disque : la cible doit rester bien placée.
    image = synthetic.render(walls=walls, goal=(0.27, -0.21), ball=(0.262, -0.205))
    masks, pose = observe(image)
    builder = MapBuilder(dimensions, 0.003, frames=3)
    ready = [builder.add(masks['wall'], masks['goal'], pose, camera) for _ in range(3)]
    assert ready == [False, False, True]
    assert builder.goal() == pytest.approx((0.27, -0.21), abs=0.0015)
    cells = builder.occupancy()
    assert cells.shape == (160, 200)
    grid = Grid(0.600, 0.480, 0.003)
    for i in range(8):
        for j in range(10):
            row, column = grid.to_cell(*cell_center(i, j))
            block = cells[row - 8:row + 8, column - 8:column + 8]
            assert (block == OCCUPIED).all() if level.is_wall(i, j) else (block == 0).all()


def make_tracker():
    return BallTracker(acceleration_noise=0.8, measurement_noise=0.0005, gate=0.030,
                       reset_after=0.20)


def test_tracker_estimates_velocity_with_irregular_dates():
    tracker = make_tracker()
    stamp = 0.0
    for k in range(60):
        stamp += 0.033 if k % 3 else 0.066
        assert tracker.update(stamp, (0.05 * stamp, -0.08 * stamp))
    assert tracker.velocity == pytest.approx((0.05, -0.08), abs=0.002)


def test_tracker_never_invents_a_measurement():
    tracker = make_tracker()
    tracker.update(1.0, (0.0, 0.0))
    tracker.update(1.033, (0.0, 0.0))
    tracker.predict_position(1.1)
    assert tracker.stamp == 1.033           # prédire ne rajeunit rien
    assert not tracker.update(1.033, (0.0, 0.0))    # même image reçue deux fois
    assert not tracker.update(0.9, (0.0, 0.0))      # image plus ancienne
    assert not tracker.update(1.066, (0.2, 0.0))    # saut impossible
    assert tracker.stamp == 1.033


def test_tracker_restarts_after_a_long_gap():
    tracker = make_tracker()
    for k in range(20):
        tracker.update(k * 0.033, (0.1 * k * 0.033, 0.0))
    assert tracker.predict_position(2.0) is None
    assert tracker.update(2.0, (-0.2, 0.1))
    assert tracker.position == pytest.approx((-0.2, 0.1))
    assert tracker.velocity == pytest.approx((0.0, 0.0))
