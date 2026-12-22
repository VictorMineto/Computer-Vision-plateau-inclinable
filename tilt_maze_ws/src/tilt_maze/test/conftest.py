from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).parent))

import synthetic  # noqa: E402
from tilt_maze.geometry import CameraModel  # noqa: E402
from tilt_maze.perception import BoardDimensions  # noqa: E402

CONFIG = Path(__file__).parents[1] / 'config'


@pytest.fixture(scope='session')
def config_directory():
    return CONFIG


@pytest.fixture(scope='session')
def dimensions():
    """Dimensions livrées avec le projet, pour tester la vraie configuration."""
    text = (CONFIG / 'board.yaml').read_text(encoding='utf-8')
    return BoardDimensions(**yaml.safe_load(text)['/**']['ros__parameters']['board'])


@pytest.fixture(scope='session')
def camera():
    return CameraModel(synthetic.MATRIX, np.zeros(5))
