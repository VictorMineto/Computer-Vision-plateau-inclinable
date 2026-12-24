"""
Tests d'intégration : lancent Gazebo et tous les nœuds, caméra comprise.

Ils durent plusieurs minutes et demandent un rendu EGL, d'où l'activation
explicite : TILT_MAZE_SIMULATION=1 python3 -m pytest test/test_simulation.py
"""

import csv
import os

import pytest
from tilt_maze.run_trials import run_trial

# Sans carte graphique, le rendu occupe presque tout le processeur. Ralentir
# l'horloge simulée laisse à la vision le temps de traiter chaque image.
SPEED = 0.4

pytestmark = pytest.mark.skipif(
    os.environ.get('TILT_MAZE_SIMULATION') != '1',
    reason='définir TILT_MAZE_SIMULATION=1 pour lancer Gazebo')


def simulate(level, directory, disturbance=False):
    """Lance un essai complet et renvoie le bilan de l'évaluateur."""
    report, log = directory / 'trials.csv', directory / 'launch.log'
    finished = run_trial(level, seed=0, report=report, log=log, wall_timeout=600,
                         disturbance=disturbance, speed=SPEED)
    assert finished and report.exists(), log.read_text(encoding='utf-8')[-4000:]
    with report.open(encoding='utf-8') as stream:
        row = next(csv.DictReader(stream))
    print(row, log.read_text(encoding='utf-8')[-6000:])     # montré en cas d'échec ou avec -rP
    return row


@pytest.mark.parametrize('level, disturbance', [
    ('open', False), ('maze', False), ('maze', True)])
def test_ball_reaches_the_goal(level, disturbance, tmp_path):
    row = simulate(level, tmp_path, disturbance)
    assert row['etat_final'] == 'SUCCESS'
    assert row['reussite_mesuree'] == '1'       # selon les poses exactes de Gazebo
    assert float(row['erreur_mediane_mm']) < 5
    assert float(row['duree_s']) < 60


def test_blocked_level_is_recognized(tmp_path):
    row = simulate('blocked', tmp_path)
    assert row['etat_final'] == 'NO_PATH'
    assert row['reussite_annoncee'] == row['reussite_mesuree'] == '0'
