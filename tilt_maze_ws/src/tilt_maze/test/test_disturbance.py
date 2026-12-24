import cv2
import numpy as np
import pytest
import synthetic
from tilt_maze.disturbance import DisturbanceConfig, ImageDisturbance
from tilt_maze.perception import ColorRange, detect_ball, detect_markers, fit_goal, PoseEstimator
import yaml

QUIET = {'noise': 0.0, 'blur': 0.0, 'gradient': 0.0, 'flicker': 0.0, 'flicker_period': 7.0,
         'tint': 0.0}


@pytest.fixture(scope='module')
def config(config_directory):
    """Défauts livrés avec le projet."""
    text = (config_directory / 'disturbance.yaml').read_text(encoding='utf-8')
    parameters = yaml.safe_load(text)['camera_fault_node']['ros__parameters']
    return DisturbanceConfig(**parameters['disturbance'])


def test_zero_settings_leave_the_image_unchanged():
    image = synthetic.render(ball=(0.1, 0.1))
    assert (ImageDisturbance(DisturbanceConfig(**QUIET), 0).apply(image, 1.0) == image).all()


def test_noise_level_and_reproducibility():
    noisy = DisturbanceConfig(**{**QUIET, 'noise': 10.0})
    grey = np.full((768, 1024, 3), 128, np.uint8)
    disturbance = ImageDisturbance(noisy, 4)
    first, second = disturbance.apply(grey, 0.0), disturbance.apply(grey, 0.0)
    assert first.std() == pytest.approx(10, abs=0.3)
    assert first.mean() == pytest.approx(128, abs=0.3)
    assert (first != second).mean() > 0.5
    assert (ImageDisturbance(noisy, 4).apply(grey, 0.0) == first).all()


def test_brightness_varies_with_simulated_time():
    disturbance = ImageDisturbance(DisturbanceConfig(**{**QUIET, 'flicker': 0.2}), 0)
    levels = [disturbance.brightness(t) for t in np.linspace(0, 7, 200)]
    assert min(levels) == pytest.approx(0.8, abs=0.01)
    assert max(levels) == pytest.approx(1.2, abs=0.01)


@pytest.mark.parametrize('seed', range(10))
def test_vision_survives_the_shipped_disturbance(seed, config, config_directory, dimensions,
                                                 camera):
    text = (config_directory / 'vision.yaml').read_text(encoding='utf-8')
    colors = yaml.safe_load(text)['vision_node']['ros__parameters']['colors']
    disturbance = ImageDisturbance(config, seed)
    ball, goal = (-0.15, 0.10), (0.27, -0.21)
    image = synthetic.render(goal=goal, ball=ball, roll=0.05, pitch=-0.04)
    for stamp in (0.0, 1.75, 3.5, 5.25):
        hsv = cv2.cvtColor(disturbance.apply(image, stamp), cv2.COLOR_BGR2HSV)
        masks = {name: ColorRange(limits['low'], limits['high']).mask(hsv)
                 for name, limits in colors.items()}
        pose = PoseEstimator(dimensions, 1.0, 0.010, 0.05).estimate(
            detect_markers(masks['marker'], 100), camera)
        assert pose is not None
        found = detect_ball(masks['ball'], pose, camera, dimensions, 0.35, 0.60)
        assert found == pytest.approx(ball, abs=0.002)
        assert fit_goal(masks['goal'], pose, camera, dimensions) == pytest.approx(goal, abs=0.002)
