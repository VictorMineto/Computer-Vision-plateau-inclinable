"""
Images et projections de référence pour les tests.

Tout est recalculé ici à partir des matrices de rotation, sans appeler
tilt_maze.geometry : un même bug ne peut pas se compenser des deux côtés.
"""

import math

import cv2
import numpy as np

FOCAL = 512 / math.tan(math.radians(30))
CENTER = (511.5, 383.5)
MATRIX = np.array([[FOCAL, 0, CENTER[0]], [0, FOCAL, CENTER[1]], [0, 0, 1]])
CAMERA_HEIGHT = 0.90
BLUE, GREEN, ORANGE, MAGENTA = (217, 51, 13), (38, 178, 13), (5, 107, 255), (191, 13, 217)
FLOOR, WALL_SIDE = (204, 204, 204), (140, 140, 140)


def board_rotation(roll, pitch):
    """R_monde_plateau : roulis (axe X extérieur) puis tangage (axe Y)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return (np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
            @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]))


def project(points, roll=0.0, pitch=0.0):
    """Projette des points de board : calcul scalaire dans le monde."""
    rotation = board_rotation(roll, pitch)
    pixels = []
    for point in np.atleast_2d(np.asarray(points, dtype=float)):
        x, y, z = rotation @ point
        depth = CAMERA_HEIGHT - z
        # +x du monde va vers la droite, +y vers le haut donc vers v décroissant.
        pixels.append((CENTER[0] + FOCAL * x / depth, CENTER[1] - FOCAL * y / depth))
    return np.array(pixels)


def _fill(image, points, color, roll, pitch):
    # Coordonnées en 1/16 de pixel pour garder des centres précis.
    pixels = np.round(project(points, roll, pitch) * 16).astype(np.int32)
    cv2.fillPoly(image, [pixels], color, lineType=cv2.LINE_8, shift=4)


def _circle(center, radius, z):
    angles = np.linspace(0, 2 * math.pi, 90, endpoint=False)
    return [(center[0] + radius * math.cos(a), center[1] + radius * math.sin(a), z)
            for a in angles]


def _rectangle(center, size, z):
    (x, y), (a, b) = center, (size[0] / 2, size[1] / 2)
    return [(x - a, y - b, z), (x + a, y - b, z), (x + a, y + b, z), (x - a, y + b, z)]


def render(walls=(), goal=None, ball=None, roll=0.0, pitch=0.0, markers=(0, 1, 2, 3)):
    """Rend une image BGR du plateau. walls : liste de (centre, taille)."""
    image = np.full((768, 1024, 3), 60, np.uint8)
    _fill(image, _rectangle((0, 0), (0.74, 0.62), 0), FLOOR, roll, pitch)
    corners = ((-0.34, 0.28), (0.34, 0.28), (0.34, -0.28), (-0.34, -0.28))
    for index in markers:
        _fill(image, _circle(corners[index], 0.012, 0), MAGENTA, roll, pitch)
    if goal is not None:
        _fill(image, _circle(goal, 0.022, 0), GREEN, roll, pitch)
    if ball is not None:
        u, v = project([(*ball, 0.012)], roll, pitch)[0]
        depth = CAMERA_HEIGHT - (board_rotation(roll, pitch) @ [*ball, 0.012])[2]
        cv2.circle(image, (round(u * 16), round(v * 16)), round(16 * FOCAL * 0.012 / depth),
                   ORANGE, -1, shift=4)
    rims = [((0.3075, 0), (0.015, 0.51)), ((-0.3075, 0), (0.015, 0.51)),
            ((0, 0.2475), (0.6, 0.015)), ((0, -0.2475), (0.6, 0.015))]
    blocks = [*rims, *walls]
    for center, size in blocks:     # flancs neutres, vus en perspective
        for z in np.linspace(0, 0.025, 12)[:-1]:
            _fill(image, _rectangle(center, size, z), WALL_SIDE, roll, pitch)
    for center, size in blocks:
        _fill(image, _rectangle(center, size, 0.025), BLUE, roll, pitch)
    return image
