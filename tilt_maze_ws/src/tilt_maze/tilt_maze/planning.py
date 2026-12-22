"""
Planification sur la carte d'occupation observée.

La marge de sécurité n'est appliquée qu'ici, en seuillant la distance aux
obstacles. La carte publiée par la vision reste brute.
"""

import heapq
import math

import cv2
import numpy as np

NEIGHBOURS = tuple((dr, dc, math.hypot(dr, dc))
                   for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc)


def clearance_map(occupancy, resolution):
    """
    Distance en mètres du centre de chaque cellule à l'obstacle le plus proche.

    Seule la valeur 0 est libre : l'inconnu et l'extérieur sont des obstacles.
    """
    free = np.pad((np.asarray(occupancy) == 0).astype(np.uint8), 1)
    cells = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
    # OpenCV mesure de centre à centre ; le bord de l'obstacle est une
    # demi-cellule plus près.
    return np.maximum(cells - 0.5, 0) * resolution


def supercover(start, end):
    """
    Toutes les cellules touchées par le segment entre deux centres de cellule.

    Quand il passe exactement par un coin, les deux cellules adjacentes sont
    incluses : un segment ne se faufile pas entre deux obstacles en diagonale.
    """
    (r, c), (r1, c1) = start, end
    nr, nc = abs(r1 - r), abs(c1 - c)
    sr, sc = (1 if r1 > r else -1), (1 if c1 > c else -1)
    cells = [(r, c)]
    ir = ic = 0
    while ir < nr or ic < nc:
        # Comparaison entière de (ir + 1/2) / nr et (ic + 1/2) / nc.
        decision = (1 + 2 * ic) * nr - (1 + 2 * ir) * nc
        if decision == 0:
            cells += [(r + sr, c), (r, c + sc)]
            r, c, ir, ic = r + sr, c + sc, ir + 1, ic + 1
        elif decision < 0:
            c, ic = c + sc, ic + 1
        else:
            r, ir = r + sr, ir + 1
        cells.append((r, c))
    return cells


class Planner:
    """A* à huit voisins, puis simplification contrôlée du tracé."""

    def __init__(self, occupancy, grid, ball_radius, margin, preferred_clearance,
                 wall_penalty, max_start_shift=0.0):
        self.grid = grid
        self.occupancy = np.asarray(occupancy)
        self.clearance = clearance_map(occupancy, grid.resolution)
        self.allowed = (self.occupancy == 0) & (self.clearance >= ball_radius + margin)
        shortage = np.clip(1 - self.clearance / preferred_clearance, 0, 1)
        self.weight = 1 + wall_penalty * shortage
        self.max_start_shift = max_start_shift

    def is_allowed(self, cell):
        return self.grid.contains(*cell) and bool(self.allowed[cell])

    def segment_allowed(self, start, end):
        """Vrai si toutes les cellules touchées par le segment sont autorisées."""
        return all(self.is_allowed(cell) for cell in supercover(start, end))

    def visible(self, start_point, end_point):
        """Comme segment_allowed, entre deux points en mètres."""
        return self.segment_allowed(self.grid.to_cell(*start_point),
                                    self.grid.to_cell(*end_point))

    def plan(self, start_point, goal_point):
        """Liste de points (x, y) de la bille à la cible, vide si aucun passage."""
        start = self._nearest_allowed(self.grid.to_cell(*start_point))
        goal = self.grid.to_cell(*goal_point)
        if start is None or not self.is_allowed(goal):
            return []
        cells = self.search(start, goal)
        if not cells:
            return []
        points = [self.grid.to_point(*cell) for cell in self.simplify(cells)]
        # Les extrémités exactes remplacent les centres de cellule. Si la bille
        # touchait un mur, on garde le point autorisé comme première étape.
        if start == self.grid.to_cell(*start_point) and len(points) > 1:
            points[0] = tuple(start_point)
        else:
            points.insert(0, tuple(start_point))
        points[-1] = tuple(goal_point)
        return points

    def _nearest_allowed(self, cell):
        """Case autorisée la plus proche, atteignable sans traverser d'obstacle."""
        if self.is_allowed(cell):
            return cell
        reach = int(self.max_start_shift / self.grid.resolution)
        candidates = sorted(
            (math.hypot(dr, dc), (cell[0] + dr, cell[1] + dc))
            for dr in range(-reach, reach + 1) for dc in range(-reach, reach + 1)
            if math.hypot(dr, dc) <= reach)
        for _, candidate in candidates:
            if self.is_allowed(candidate) and all(
                    self.grid.contains(*c) and self.occupancy[c] == 0
                    for c in supercover(cell, candidate)):
                return candidate
        return None

    def search(self, start, goal):
        """A* ; renvoie la liste des cellules, vide si la cible est inaccessible."""
        def heuristic(cell):
            # Distance octile. Elle minore le coût car le poids vaut au moins 1.
            a, b = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
            return max(a, b) + (math.sqrt(2) - 1) * min(a, b)

        cost = {start: 0.0}
        parent = {start: None}
        closed = set()
        heap = [(heuristic(start), start)]
        while heap:
            _, cell = heapq.heappop(heap)
            if cell in closed:
                continue
            if cell == goal:
                break
            closed.add(cell)
            r, c = cell
            for dr, dc, length in NEIGHBOURS:
                neighbour = (r + dr, c + dc)
                if neighbour in closed or not self.is_allowed(neighbour):
                    continue
                if dr and dc and not (self.is_allowed((r + dr, c))
                                      and self.is_allowed((r, c + dc))):
                    continue
                step = length * (self.weight[cell] + self.weight[neighbour]) / 2
                candidate = cost[cell] + step
                if candidate < cost.get(neighbour, math.inf):
                    cost[neighbour] = candidate
                    parent[neighbour] = cell
                    heapq.heappush(heap, (candidate + heuristic(neighbour), neighbour))
        else:
            return []
        cells = []
        while cell is not None:
            cells.append(cell)
            cell = parent[cell]
        return cells[::-1]

    def _segment_cost(self, start, end):
        cells = supercover(start, end)
        if not all(self.is_allowed(cell) for cell in cells):
            return math.inf
        return math.dist(start, end) * float(np.mean([self.weight[c] for c in cells]))

    def simplify(self, cells, tolerance=1.02):
        """
        Remplace des suites de cellules par des segments.

        Un segment doit rester entièrement autorisé et ne pas coûter plus que
        le tracé remplacé : sans cette seconde condition, la simplification
        ramènerait la bille contre les coins que A* a évités.
        """
        kept = [cells[0]]
        anchor = 0
        travelled = 0.0
        for k in range(1, len(cells)):
            travelled += self._segment_cost(cells[k - 1], cells[k])
            if k - anchor > 1 and (self._segment_cost(cells[anchor], cells[k])
                                   > tolerance * travelled):
                anchor = k - 1
                kept.append(cells[anchor])
                travelled = self._segment_cost(cells[k - 1], cells[k])
        if len(cells) > 1:
            kept.append(cells[-1])
        return kept


def distance_to_path(point, path):
    """Distance d'un point à une ligne brisée."""
    point = np.asarray(point)
    best = math.inf
    for a, b in zip(path[:-1], path[1:]):
        a, segment = np.asarray(a), np.subtract(b, a)
        length2 = float(segment @ segment)
        s = 0.0 if length2 == 0 else float(np.clip((point - a) @ segment / length2, 0, 1))
        best = min(best, float(np.linalg.norm(a + s * segment - point)))
    return best
