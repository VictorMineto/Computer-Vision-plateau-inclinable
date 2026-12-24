"""Garde-fou : aucun nœud de jeu ne peut lire la solution."""

import ast
from pathlib import Path

import pytest

PACKAGE = Path(__file__).parents[1] / 'tilt_maze'
PLAYERS = ('vision_node', 'planner_node', 'controller_node')
FORBIDDEN = {'tilt_maze.levels', 'tilt_maze.world_generator', 'tilt_maze.evaluation',
             'tilt_maze.evaluator_node', 'tilt_maze.maze_generator'}


def imported_modules(name, seen):
    """Imports directs et indirects d'un module du package."""
    if name in seen:
        return seen
    seen.add(name)
    path = PACKAGE / (name.split('.')[-1] + '.py')
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if isinstance(node, ast.ImportFrom) and node.module.startswith('tilt_maze.'):
            imported_modules(node.module, seen)
    return seen


@pytest.mark.parametrize('node', PLAYERS)
def test_node_does_not_read_the_level_or_the_truth(node):
    assert not imported_modules(f'tilt_maze.{node}', set()) & FORBIDDEN
    source = (PACKAGE / f'{node}.py').read_text(encoding='utf-8')
    assert '/evaluation' not in source and 'levels' not in source


def test_single_command_publisher():
    publishers = [path.name for path in PACKAGE.glob('*_node.py')
                  if "create_publisher(Float64, '/maze/" in path.read_text(encoding='utf-8')]
    assert publishers == ['controller_node.py']
