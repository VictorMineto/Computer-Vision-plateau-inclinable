import pytest
from tilt_maze.levels import COLUMNS, distances, load_level, parse_level, ROWS, shortest_moves
from tilt_maze.maze_generator import generate_level, MAX_MOVES, MIN_MOVES, save_level

SEEDS = range(500)
EXPECTED = (
    '.....#.#.#',
    '#.#.#.....',
    '..#...#.#.',
    '.#..#.#...',
    '.#.#..#.#.',
    'S.#.#...#.',
    '#....##.#.',
    '##.#....#G',
)


def free_cells(level):
    return {(i, j) for i in range(ROWS) for j in range(COLUMNS) if not level.is_wall(i, j)}


def test_same_seed_gives_same_maze():
    # Grille figée : changer l'algorithme invaliderait les résultats publiés.
    assert generate_level(0).rows == EXPECTED
    assert [generate_level(s) for s in range(20)] == [generate_level(s) for s in range(20)]


def test_seeds_give_different_mazes():
    assert len({generate_level(seed).rows for seed in SEEDS}) == len(SEEDS)


def test_every_maze_is_solvable_with_a_bounded_length():
    for seed in SEEDS:
        level = generate_level(seed)
        assert parse_level(level.rows) == level
        assert MIN_MOVES <= shortest_moves(level) <= MAX_MOVES
        # Aucune zone fermée : toutes les cases libres communiquent.
        free = free_cells(level)
        assert distances(level.find('S'), free.__contains__).keys() == free


def test_mazes_offer_several_routes():
    """Dans un arbre, il y a un passage de moins que de cases ; au-delà, des boucles."""
    for seed in SEEDS:
        free = free_cells(generate_level(seed))
        passages = sum(((i + 1, j) in free) + ((i, j + 1) in free) for i, j in free)
        assert passages >= len(free)


def test_saved_maze_is_read_back(tmp_path):
    path = tmp_path / 'random.yaml'
    save_level(generate_level(7), path, 'Essai.')
    assert load_level(path) == generate_level(7)


def test_negative_seed_is_rejected():
    with pytest.raises(ValueError):
        generate_level(-1)
