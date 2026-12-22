import math

import numpy as np
import pytest
from tilt_maze.geometry import Grid
from tilt_maze.levels import cell_center, load_level
from tilt_maze.planning import clearance_map, distance_to_path, Planner, supercover

GRID = Grid(0.600, 0.480, 0.003)


def make_planner(cells, **options):
    settings = {'ball_radius': 0.012, 'margin': 0.005, 'preferred_clearance': 0.028,
                'wall_penalty': 3.0, 'max_start_shift': 0.018, **options}
    grid = Grid(cells.shape[1] * 0.003, cells.shape[0] * 0.003, 0.003)
    return Planner(cells, grid, **settings)


def level_cells(path):
    """Carte idéale d'un niveau : 20 cellules de 3 mm par case de 60 mm."""
    level = load_level(path)
    walls = np.array([[level.is_wall(i, j) for j in range(10)] for i in range(8)])
    return np.where(np.flipud(np.kron(walls, np.ones((20, 20), bool))), 100, 0).astype(np.int8)


def test_clearance_is_metric_and_includes_the_edge():
    cells = np.zeros((160, 200), np.int8)
    clearance = clearance_map(cells, 0.003)
    assert clearance[80, 0] == pytest.approx(0.0015)    # centre à une demi-cellule du bord
    assert clearance[80, 9] == pytest.approx(0.0285)
    cells[80, 100] = 100
    assert clearance_map(cells, 0.003)[80, 110] == pytest.approx(0.0285)


def test_unknown_cells_are_forbidden():
    cells = np.zeros((160, 200), np.int8)
    cells[:, 100] = -1
    planner = make_planner(cells)
    assert not planner.allowed[80, 100]
    assert planner.plan((-0.2, 0), (0.2, 0)) == []


@pytest.mark.parametrize('gap_cells, passes', [
    (7, False),     # 21 mm : plus étroit que la bille (24 mm)
    (9, False),     # 27 mm : la bille passe, pas la marge de 5 mm par côté
    (14, True)])    # 42 mm
def test_narrow_passage(gap_cells, passes):
    cells = np.zeros((160, 200), np.int8)
    cells[:, 98:102] = 100
    cells[70:70 + gap_cells, 98:102] = 0
    path = make_planner(cells).plan((-0.2, 0.0), (0.2, 0.0))
    assert bool(path) == passes


def test_no_diagonal_between_two_obstacles():
    """Deux blocs qui se touchent par un coin forment un mur continu."""
    cells = np.zeros((40, 40), np.int8)
    cells[:20, 20:] = 100
    cells[20:, :20] = 100
    planner = make_planner(cells, ball_radius=0.0, margin=0.0, max_start_shift=0.0)
    assert planner.is_allowed((19, 19)) and planner.is_allowed((20, 20))
    assert planner.search((5, 5), (35, 35)) == []
    assert not planner.segment_allowed((19, 19), (20, 20))


def test_supercover_visits_every_touched_cell():
    assert set(supercover((0, 0), (1, 1))) == {(0, 0), (0, 1), (1, 0), (1, 1)}
    # Comparaison à un échantillonnage très fin du segment.
    for end in ((7, 3), (-4, 9), (5, -5), (0, 6)):
        cells = set(supercover((0, 0), end))
        for s in np.linspace(0, 1, 5000):
            point = (s * end[0], s * end[1])
            assert (math.floor(point[0] + 0.5), math.floor(point[1] + 0.5)) in cells


def test_search_is_optimal_without_walls():
    planner = make_planner(np.zeros((160, 200), np.int8), wall_penalty=0.0)
    cells = planner.search((80, 50), (100, 120))
    length = sum(math.dist(a, b) for a, b in zip(cells[:-1], cells[1:]))
    assert length == pytest.approx(50 + 20 * math.sqrt(2))


def test_simplification_never_cuts_a_wall():
    cells = np.zeros((160, 200), np.int8)
    cells[60:, 95:105] = 100        # mur à contourner par le bas
    planner = make_planner(cells)
    raw = planner.search((120, 50), (120, 150))
    kept = planner.simplify(raw)
    assert len(kept) < len(raw) / 4
    assert not planner.segment_allowed(raw[0], raw[-1])
    assert all(planner.segment_allowed(a, b) for a, b in zip(kept[:-1], kept[1:]))


def test_maze_path_is_safe(config_directory):
    planner = make_planner(level_cells(config_directory / 'levels' / 'maze.yaml'))
    start, goal = cell_center(0, 0), cell_center(7, 9)
    path = planner.plan(start, goal)
    assert path[0] == start and path[-1] == goal
    assert all(planner.visible(a, b) for a, b in zip(path[:-1], path[1:]))
    # Marge appliquée une seule fois : le milieu des couloirs reste utilisé.
    clearances = [planner.clearance[GRID.to_cell(*p)] for p in path]
    assert min(clearances) >= 0.017
    assert max(clearances) > 0.026


def test_blocked_level_has_no_path(config_directory):
    planner = make_planner(level_cells(config_directory / 'levels' / 'blocked.yaml'))
    assert planner.plan(cell_center(0, 0), cell_center(7, 9)) == []


def test_start_against_walls():
    """Une bille posée dans un coin est hors zone autorisée mais peut repartir."""
    planner = make_planner(np.zeros((160, 200), np.int8))
    corner = (-0.288, 0.228)
    assert not planner.is_allowed(GRID.to_cell(*corner))
    path = planner.plan(corner, (0.0, 0.0))
    assert path[0] == corner and planner.is_allowed(GRID.to_cell(*path[1]))


def test_distance_to_path():
    path = [(0.0, 0.0), (0.1, 0.0), (0.1, 0.1)]
    assert distance_to_path((0.05, 0.02), path) == pytest.approx(0.02)
    assert distance_to_path((0.13, 0.14), path) == pytest.approx(0.05)
