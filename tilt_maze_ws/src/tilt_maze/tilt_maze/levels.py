"""Lecture des niveaux. Réservé au générateur de monde et aux tests."""

from collections import deque
from dataclasses import dataclass
from pathlib import Path

import yaml

COLUMNS = 10
ROWS = 8


@dataclass(frozen=True)
class Level:
    rows: tuple

    def find(self, symbol):
        """Renvoie la case (ligne, colonne) du symbole."""
        for i, row in enumerate(self.rows):
            if symbol in row:
                return i, row.index(symbol)
        raise ValueError(f'symbole {symbol!r} absent du niveau')

    def is_wall(self, i, j):
        return self.rows[i][j] == '#'


def parse_level(rows):
    """Valide une grille et renvoie un Level."""
    rows = tuple(rows)
    if len(rows) != ROWS or any(len(row) != COLUMNS for row in rows):
        raise ValueError(f'un niveau contient {ROWS} lignes de {COLUMNS} caractères')
    text = ''.join(rows)
    unknown = set(text) - set('#.SG')
    if unknown:
        raise ValueError(f'caractères inconnus dans le niveau : {sorted(unknown)}')
    if text.count('S') != 1 or text.count('G') != 1:
        raise ValueError('un niveau contient exactement un S et un G')
    return Level(rows)


def load_level(path):
    with Path(path).open(encoding='utf-8') as stream:
        return parse_level(yaml.safe_load(stream)['maze'])


def cell_center(i, j, cell_size=0.060):
    """Centre (x, y) d'une case dans le repère du plateau."""
    x = (j + 0.5 - COLUMNS / 2) * cell_size
    y = (ROWS / 2 - i - 0.5) * cell_size
    return x, y


def distances(start, is_free):
    """Nombre de déplacements (4 voisins) de start à chaque case atteignable."""
    found = {start: 0}
    queue = deque([start])
    while queue:
        i, j = queue.popleft()
        for cell in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            inside = 0 <= cell[0] < ROWS and 0 <= cell[1] < COLUMNS
            if inside and cell not in found and is_free(cell):
                found[cell] = found[i, j] + 1
                queue.append(cell)
    return found


def shortest_moves(level):
    """Nombre minimal de déplacements de S à G, None si impasse."""
    found = distances(level.find('S'), lambda cell: not level.is_wall(*cell))
    return found.get(level.find('G'))


def merge_walls(level):
    """
    Regroupe les blocs voisins en rectangles (i, j, hauteur, largeur).

    Moins de boîtes, et surtout moins de joints entre boîtes coplanaires, sur
    lesquels une bille qui longe un mur peut accrocher.
    """
    remaining = {(i, j) for i in range(ROWS) for j in range(COLUMNS) if level.is_wall(i, j)}
    rectangles = []
    while remaining:
        i, j = min(remaining)
        width = 1
        while (i, j + width) in remaining:
            width += 1
        height = 1
        while all((i + height, j + k) in remaining for k in range(width)):
            height += 1
        remaining -= {(i + a, j + b) for a in range(height) for b in range(width)}
        rectangles.append((i, j, height, width))
    return rectangles
