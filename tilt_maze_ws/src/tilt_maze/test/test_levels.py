import xml.etree.ElementTree as ElementTree

import pytest
from tilt_maze.levels import cell_center, load_level, merge_walls, parse_level, shortest_moves
from tilt_maze.world_generator import build_world, load_config, start_offset


@pytest.fixture
def levels(config_directory):
    return {name: load_level(config_directory / 'levels' / f'{name}.yaml')
            for name in ('open', 'maze', 'blocked')}


def test_shortest_paths(levels):
    assert shortest_moves(levels['maze']) == 24
    assert shortest_moves(levels['open']) == 16
    assert shortest_moves(levels['blocked']) is None


def test_levels_are_variants_of_maze(levels):
    maze = levels['maze'].rows
    assert levels['open'].rows == tuple(row.replace('#', '.') for row in maze)
    assert levels['blocked'].rows[:-1] == maze[:-1]
    assert levels['blocked'].rows[-1] == '.#.#.####G'


def test_cell_center_follows_specification():
    assert cell_center(0, 0) == pytest.approx((-0.270, 0.210))
    assert cell_center(7, 9) == pytest.approx((0.270, -0.210))
    assert cell_center(2, 6) == pytest.approx((0.090, 0.090))


@pytest.mark.parametrize('rows', [
    ['S........G'],                                 # trop peu de lignes
    ['S........G'] + ['..........'] * 6 + ['...'],  # ligne trop courte
    ['S.........'] + ['..........'] * 7,            # pas d'arrivée
    ['SS.......G'] + ['..........'] * 7,            # deux départs
    ['S...x....G'] + ['..........'] * 7,            # symbole inconnu
])
def test_invalid_levels_are_rejected(rows):
    with pytest.raises(ValueError):
        parse_level(rows)


def test_merged_walls_cover_exactly_the_walls(levels):
    maze = levels['maze']
    covered = [(i + a, j + b) for i, j, height, width in merge_walls(maze)
               for a in range(height) for b in range(width)]
    walls = {(i, j) for i in range(8) for j in range(10) if maze.is_wall(i, j)}
    assert len(covered) == len(set(covered))
    assert set(covered) == walls


def test_start_offset_is_bounded_and_reproducible():
    assert start_offset(-1, 0.005) == (0.0, 0.0)
    offsets = [start_offset(seed, 0.005) for seed in range(10)]
    assert offsets == [start_offset(seed, 0.005) for seed in range(10)]
    assert len(set(offsets)) == 10
    assert all(abs(value) <= 0.005 for offset in offsets for value in offset)


def test_simulation_speed(levels, config_directory):
    board, world = load_config(config_directory)
    root = ElementTree.fromstring(build_world(levels['maze'], board, world, speed=0.4))
    assert float(root.find('.//real_time_factor').text) == 0.4


def test_world_physics(levels, config_directory):
    board, world = load_config(config_directory)
    root = ElementTree.fromstring(build_world(levels['maze'], board, world, seed=3))
    ball = root.find(".//model[@name='ball']")
    assert float(ball.find('.//mass').text) == pytest.approx(0.020)
    # Sphère pleine : 2/5 m r².
    assert float(ball.find('.//ixx').text) == pytest.approx(0.4 * 0.020 * 0.012 ** 2)
    x, y, z = [float(v) for v in ball.find('pose').text.split()[:3]]
    assert abs(x + 0.270) <= 0.005 and abs(y - 0.210) <= 0.005
    assert z == pytest.approx(world['surface_height'] + 0.012)
    # La cible est peinte : aucune collision ne porte son nom.
    names = [c.get('name') for c in root.iter('collision')]
    assert not any('goal' in name for name in names)
    axes = [axis.find('xyz').text for axis in root.iter('axis')]
    assert axes == ['1 0 0', '0 1 0']
