import math

import cv2
import numpy as np
import pytest
import synthetic
from tilt_maze.geometry import BoardPose, flip_rows, Grid, pixels_to_plane, rectify
from tilt_maze.perception import order_markers, PoseEstimator

ANGLES = [(0, 0), (1e-6, 0), (6, 0), (0, -6), (-4, 5), (6, 6), (0.5, -0.3)]
MARKERS = [(-0.34, 0.28, 0), (0.34, 0.28, 0), (0.34, -0.28, 0), (-0.34, -0.28, 0)]


@pytest.fixture
def estimator(dimensions):
    return PoseEstimator(dimensions, max_reprojection_error=1.0, max_center_jump=0.010,
                         max_tilt_jump=0.05)


@pytest.mark.parametrize('roll, pitch', ANGLES)
@pytest.mark.parametrize('height', [0.0, 0.012, 0.025])
def test_pixel_to_board_round_trip(estimator, camera, roll, pitch, height):
    roll, pitch = math.radians(roll), math.radians(pitch)
    pose = estimator.estimate(synthetic.project(MARKERS, roll, pitch), camera)
    points = [(-0.27, 0.21), (0.27, -0.21), (0.1, 0.15), (0.0, 0.0)]
    pixels = synthetic.project([(*p, height) for p in points], roll, pitch)
    assert pixels_to_plane(pixels, height, pose, camera) == pytest.approx(
        np.array(points), abs=2e-5)


def test_wrong_height_gives_a_visible_error(estimator, camera):
    """Vérifie que la hauteur compte : 12 mm oubliés décalent la bille de 4 mm."""
    pose = estimator.estimate(synthetic.project(MARKERS), camera)
    pixel = synthetic.project([(0.27, 0.0, 0.012)])
    x, _ = pixels_to_plane(pixel, 0.0, pose, camera)[0]
    assert 0.003 < x - 0.27 < 0.005


def test_y_axis_points_up_in_the_image(estimator, camera):
    pose = estimator.estimate(synthetic.project(MARKERS), camera)
    top, bottom = pixels_to_plane([(511.5, 100), (511.5, 600)], 0.0, pose, camera)
    assert top[1] > 0 > bottom[1]


def test_pose_matches_the_true_angles(estimator, camera):
    roll, pitch = math.radians(4), math.radians(-3)
    pose = estimator.estimate(synthetic.project(MARKERS, roll, pitch), camera)
    # Passage monde -> caméra : x inchangé, y et z opposés.
    expected = np.diag([1.0, -1.0, -1.0]) @ synthetic.board_rotation(roll, pitch)
    assert pose.rotation == pytest.approx(expected, abs=1e-4)
    assert pose.translation == pytest.approx([0, 0, 0.90], abs=1e-4)


@pytest.mark.parametrize('order', [(3, 1, 0, 2), (2, 3, 1, 0), (1, 0, 3, 2)])
def test_marker_order_does_not_depend_on_detection_order(order):
    pixels = synthetic.project(MARKERS, math.radians(5), math.radians(-5))
    assert order_markers(pixels[list(order)]) == pytest.approx(pixels)


def test_missing_marker_gives_no_pose(estimator, camera):
    assert estimator.estimate(None, camera) is None
    assert 'quatre repères' in estimator.reason


def test_inconsistent_markers_are_rejected(estimator, camera):
    pixels = synthetic.project(MARKERS)
    pixels[2] += (40, -30)      # un repère confondu avec un autre objet
    assert estimator.estimate(pixels, camera) is None


def test_sudden_pose_jump_is_rejected(estimator, camera):
    assert estimator.estimate(synthetic.project(MARKERS), camera) is not None
    jumped = synthetic.project(MARKERS, math.radians(6), 0)
    assert estimator.estimate(jumped, camera) is None
    assert estimator.reason == 'saut de pose'
    assert estimator.estimate(synthetic.project(MARKERS, math.radians(1), 0), camera) is not None


def test_noisy_flat_pose_stays_flat(dimensions, camera):
    """Presque à plat, les deux solutions planes sont proches : aucune ne doit dériver."""
    generator = np.random.default_rng(0)
    for _ in range(50):
        estimator = PoseEstimator(dimensions, 1.0, 0.010, 0.05)
        noisy = synthetic.project(MARKERS) + generator.normal(0, 0.05, (4, 2))
        pose = estimator.estimate(noisy, camera)
        assert pose is not None and math.degrees(pose.tilt) < 0.3


def test_parallel_and_backward_rays_are_rejected(camera):
    center = [(511.5, 383.5)]
    # Plateau vu exactement par la tranche.
    edge_on = BoardPose(cv2.Rodrigues(np.array([math.pi / 2, 0, 0]))[0], np.array([0, 0, 0.9]))
    assert np.isnan(pixels_to_plane(center, 0.0, edge_on, camera)).all()
    behind = BoardPose(np.diag([1.0, -1.0, -1.0]), np.array([0, 0, -0.9]))
    assert np.isnan(pixels_to_plane(center, 0.0, behind, camera)).all()


def test_grid_conversions():
    grid = Grid(0.600, 0.480, 0.003)
    assert (grid.columns, grid.rows) == (200, 160)
    assert grid.to_cell(-0.2999, -0.2399) == (0, 0)     # origine en bas à gauche
    assert grid.to_cell(0.2999, 0.2399) == (159, 199)
    assert grid.to_point(0, 0) == pytest.approx((-0.2985, -0.2385))
    for cell in ((0, 0), (17, 133), (159, 199)):
        assert grid.to_cell(*grid.to_point(*cell)) == cell
    assert not grid.contains(*grid.to_cell(0.301, 0))


def test_rectified_image_lines_up_with_the_grid(estimator, camera):
    """Un carré connu doit retomber sur les bonnes cellules, sans miroir."""
    grid = Grid(0.600, 0.480, 0.003)
    roll, pitch = math.radians(3), math.radians(-4)
    pose = estimator.estimate(synthetic.project(MARKERS, roll, pitch), camera)
    image = synthetic.render(walls=[((0.15, 0.09), (0.06, 0.06))], roll=roll, pitch=pitch)
    blue = (image == synthetic.BLUE).all(axis=2).astype(np.uint8) * 255
    cells = flip_rows(rectify(blue, 0.025, pose, camera, grid)) > 127
    rows, columns = np.nonzero(cells[10:-10, 10:-10])
    center = grid.to_point(rows.mean() + 10, columns.mean() + 10)
    assert center == pytest.approx((0.15, 0.09), abs=0.002)
