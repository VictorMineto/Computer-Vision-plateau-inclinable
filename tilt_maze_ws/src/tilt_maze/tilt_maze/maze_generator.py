"""
Labyrinthes aléatoires, reproductibles à partir d'une graine.

Comme levels.py, réservé à la construction du monde et à la notation : les
nœuds de vision, de planification et de commande ne voient que les images.
"""

import argparse
from pathlib import Path
import random

import yaml
from tilt_maze.levels import COLUMNS, distances, parse_level, ROWS, shortest_moves

# Un essai dure au plus 60 s et maze.yaml, avec 24 déplacements, en prend 32.
MIN_MOVES, MAX_MOVES = 18, 34
LOOPS = 3       # murs ouverts en plus, pour offrir plusieurs chemins


def _neighbours(cell):
    i, j = cell
    return [(a, b) for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1))
            if 0 <= a < ROWS and 0 <= b < COLUMNS]


def _carve(generator, start):
    """
    Creuse des couloirs par parcours en profondeur aléatoire.

    Une case n'est ouverte que si elle touche une seule case déjà ouverte. Le
    résultat est donc un arbre : tout est relié, sans boucle ni place vide.
    """
    free = {start}
    stack = [start]
    while stack:
        choices = [cell for cell in _neighbours(stack[-1])
                   if cell not in free and sum(n in free for n in _neighbours(cell)) == 1]
        if choices:
            cell = generator.choice(choices)
            free.add(cell)
            stack.append(cell)
        else:
            stack.pop()
    return free


def _open_loops(generator, free, count):
    """Ouvre jusqu'à count murs entre deux couloirs. Renvoie le nombre ouvert."""
    opened = 0
    walls = [(i, j) for i in range(ROWS) for j in range(COLUMNS) if (i, j) not in free]
    generator.shuffle(walls)
    for i, j in walls:
        if opened == count:
            break
        around = {cell for cell in _neighbours((i, j)) if cell in free}
        if around in ({(i - 1, j), (i + 1, j)}, {(i, j - 1), (i, j + 1)}):
            free.add((i, j))
            opened += 1
    return opened


def generate_level(seed):
    """Renvoie le Level associé à la graine, toujours le même."""
    if seed < 0:
        raise ValueError('la graine d\'un labyrinthe est un entier positif ou nul')
    # Préfixe : le décalage du départ est tiré de la même graine, à part.
    generator = random.Random(f'maze-{seed}')
    while True:
        start = generator.randrange(ROWS), generator.randrange(COLUMNS)
        free = _carve(generator, start)
        if not _open_loops(generator, free, LOOPS):
            continue
        reachable = {cell: moves for cell, moves in distances(start, free.__contains__).items()
                     if MIN_MOVES <= moves <= MAX_MOVES}
        if not reachable:
            continue
        farthest = max(reachable.values())
        goal = generator.choice(sorted(c for c, moves in reachable.items() if moves == farthest))
        symbols = {start: 'S', goal: 'G'}
        return parse_level(
            ''.join(symbols.get((i, j), '.' if (i, j) in free else '#') for j in range(COLUMNS))
            for i in range(ROWS))


def save_level(level, path, comment):
    """Écrit un niveau relisible par load_level."""
    text = yaml.safe_dump({'maze': list(level.rows)}, default_style='"')
    Path(path).write_text(f'# {comment}\n{text}', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description='Affiche ou enregistre un labyrinthe aléatoire.')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--output', help='fichier YAML à écrire')
    arguments = parser.parse_args()
    if arguments.seed < 0:
        parser.error('--seed doit être positif ou nul')
    level = generate_level(arguments.seed)
    print('\n'.join(level.rows))
    print(f'Graine {arguments.seed}, {shortest_moves(level)} déplacements de S à G')
    if arguments.output:
        save_level(level, arguments.output, f'Labyrinthe aléatoire, graine {arguments.seed}.')


if __name__ == '__main__':
    main()
