import math

import numpy as np
import pytest
import synthetic
from tilt_maze.camera_fault_node import parse_outages
from tilt_maze.evaluation import localization_errors, longest_stay, relative_positions


def quaternion(roll, pitch):
    """Quaternion xyzw du roulis suivi du tangage."""
    a, b = roll / 2, pitch / 2
    return (math.sin(a) * math.cos(b), math.cos(a) * math.sin(b),
            math.sin(a) * math.sin(b), math.cos(a) * math.cos(b))


def test_relative_position_removes_the_tilt():
    origin, expected = np.array([0, 0, 0.25]), np.array([0.2, -0.1, 0.012])
    roll, pitch = 0.08, -0.05
    world = origin + synthetic.board_rotation(roll, pitch) @ expected
    board = {5: (origin, quaternion(roll, pitch)), 7: (origin, (0, 0, 0, 1))}
    times, positions = relative_positions(board, {5: world, 6: world})
    assert times == pytest.approx([5e-9])       # seul instant commun
    assert positions[0] == pytest.approx(expected)


def test_longest_stay_needs_low_speed():
    times = np.arange(0, 4, 0.005)
    still = np.zeros((len(times), 3))
    still[times < 2, 0] = 0.1                    # hors cible pendant 2 s
    assert longest_stay(times, still, np.zeros(2), 0.015, 0.02) == pytest.approx(2, abs=0.03)
    shaking = np.zeros((len(times), 3))
    shaking[:, 0] = 0.010 * np.sin(2 * math.pi * times)     # dans la cible, trop rapide
    assert longest_stay(times, shaking, np.zeros(2), 0.015, 0.02) < 0.5


def test_errors_use_the_image_date():
    times = np.arange(0, 1, 0.005)
    positions = np.column_stack([0.1 * times, 0 * times, 0 * times])
    estimates = [(0.5025, 0.05025, 0.003), (5.0, 0.0, 0.0)]     # la seconde est hors plage
    assert localization_errors(estimates, times, positions) == pytest.approx([0.003])


def test_parse_outages():
    assert parse_outages('8.0:0.5,20:1') == [(8.0, 8.5), (20.0, 21.0)]
    assert parse_outages('') == []
