"""
Géométrie : pose du plateau, projections et grille métrique.

Conventions
- Repère board : origine au centre de la surface de jeu, x à droite, y vers le
  haut de l'image, z sortant du plateau.
- Repère caméra OpenCV : x à droite, y vers le bas, z vers l'avant.
- Pose : P_cam = R @ P_board + t.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class BoardPose:
    rotation: np.ndarray
    translation: np.ndarray

    @property
    def camera_center(self):
        """Centre optique exprimé dans board : C = -R^T t."""
        return -self.rotation.T @ self.translation

    @property
    def tilt(self):
        """Angle entre la normale du plateau et l'axe optique."""
        return math.acos(min(1.0, abs(float(self.rotation[2, 2]))))


@dataclass(frozen=True)
class CameraModel:
    matrix: np.ndarray
    distortion: np.ndarray

    def normalize(self, pixels):
        """Pixels -> coordonnées normalisées sans distorsion, forme (n, 2)."""
        points = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.undistortPoints(points, self.matrix, self.distortion).reshape(-1, 2)


def pixels_to_plane(pixels, height, pose, camera, min_slope=0.1):
    """
    Intersection des rayons avec le plan z = height du plateau.

    Renvoie un tableau (n, 2) de positions x, y. Une ligne vaut NaN si son rayon
    est presque parallèle au plan ou si l'intersection est derrière la caméra.
    """
    normalized = camera.normalize(pixels)
    rays = np.column_stack([normalized, np.ones(len(normalized))]) @ pose.rotation
    center = pose.camera_center
    slope = rays[:, 2]
    usable = np.abs(slope) > min_slope * np.linalg.norm(rays, axis=1)
    depth = np.full(len(rays), np.nan)
    depth[usable] = (height - center[2]) / slope[usable]
    depth[~(depth > 0)] = np.nan
    return center[:2] + depth[:, None] * rays[:, :2]


def plane_homography(height, pose, camera):
    """Homographie (x, y, 1) du plan z = height -> pixel, sans distorsion."""
    r = pose.rotation
    return camera.matrix @ np.column_stack([
        r[:, 0], r[:, 1], height * r[:, 2] + pose.translation])


@dataclass(frozen=True)
class Grid:
    """
    Grille métrique centrée sur le plateau.

    Les cellules suivent l'ordre d'OccupancyGrid : la ligne 0 est en bas
    (y minimal). Une image a sa ligne 0 en haut, d'où flip_rows.
    """

    width: float
    height: float
    resolution: float

    @property
    def columns(self):
        return round(self.width / self.resolution)

    @property
    def rows(self):
        return round(self.height / self.resolution)

    def to_cell(self, x, y):
        """Cellule (ligne, colonne) contenant le point, éventuellement hors grille."""
        return (math.floor((y + self.height / 2) / self.resolution),
                math.floor((x + self.width / 2) / self.resolution))

    def to_point(self, row, column):
        """Centre (x, y) d'une cellule."""
        return ((column + 0.5) * self.resolution - self.width / 2,
                (row + 0.5) * self.resolution - self.height / 2)

    def contains(self, row, column):
        return 0 <= row < self.rows and 0 <= column < self.columns


def flip_rows(array):
    """Passe de l'ordre image (y descendant) à l'ordre grille, et inversement."""
    return np.flipud(array)


def rectify(image, height, pose, camera, grid, interpolation=cv2.INTER_LINEAR, border=0):
    """Vue de dessus (ligne 0 en haut) du plan z = height, une cellule par pixel."""
    if np.any(camera.distortion):
        image = cv2.undistort(image, camera.matrix, camera.distortion)
    step = grid.resolution
    top_to_board = np.array([
        [step, 0, 0.5 * step - grid.width / 2],
        [0, -step, grid.height / 2 - 0.5 * step],
        [0, 0, 1]])
    matrix = plane_homography(height, pose, camera) @ top_to_board
    return cv2.warpPerspective(
        image, matrix, (grid.columns, grid.rows),
        flags=interpolation | cv2.WARP_INVERSE_MAP, borderValue=border)
