"""Traitement d'image : repères, pose du plateau, carte, cible et bille."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from tilt_maze.geometry import BoardPose, flip_rows, Grid, pixels_to_plane, rectify

FREE, OCCUPIED, UNKNOWN = 0, 100, -1


@dataclass(frozen=True)
class ColorRange:
    low: tuple
    high: tuple

    def mask(self, hsv):
        return cv2.inRange(hsv, np.array(self.low, np.uint8), np.array(self.high, np.uint8))


@dataclass(frozen=True)
class BoardDimensions:
    width: float
    height: float
    wall_height: float
    ball_radius: float
    goal_radius: float
    marker_x: float
    marker_y: float
    max_tilt: float

    @property
    def marker_points(self):
        """Repères dans board : haut-gauche, haut-droite, bas-droite, bas-gauche."""
        x, y = self.marker_x, self.marker_y
        return np.array([[-x, y, 0], [x, y, 0], [x, -y, 0], [-x, -y, 0]], dtype=np.float64)


def find_contours(mask):
    return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]


def detect_markers(mask, min_area):
    """Centres des quatre plus grandes taches, ou None s'il en manque une."""
    centers = []
    for contour in find_contours(mask):
        moments = cv2.moments(contour)
        if moments['m00'] >= min_area:
            centers.append((moments['m00'], moments['m10'] / moments['m00'],
                            moments['m01'] / moments['m00']))
    if len(centers) != 4:
        return None
    return order_markers(np.array(centers)[:, 1:])


def order_markers(centers):
    """
    Range les centres dans l'ordre de BoardDimensions.marker_points.

    L'inclinaison est trop faible pour qu'un repère change de quadrant autour
    du barycentre : le quadrant suffit à l'identifier, quel que soit l'ordre
    d'arrivée des contours.
    """
    offsets = centers - centers.mean(axis=0)
    # Dans l'image, v descend : le haut du plateau a un décalage v négatif.
    quadrants = {(u > 0, v > 0): index for index, (u, v) in enumerate(offsets)}
    order = ((False, False), (True, False), (True, True), (False, True))
    if any(quadrant not in quadrants for quadrant in order):
        return None
    return centers[[quadrants[quadrant] for quadrant in order]]


class PoseEstimator:
    """Pose du plateau par solvePnP, avec contrôle de cohérence."""

    def __init__(self, dimensions, max_reprojection_error, max_center_jump, max_tilt_jump):
        self.dimensions = dimensions
        self.max_reprojection_error = max_reprojection_error
        self.max_center_jump = max_center_jump
        self.max_tilt_jump = max_tilt_jump
        self.reset()

    def reset(self):
        self.previous = None
        self.rejected = 0
        self.reason = ''

    def estimate(self, markers, camera):
        """Renvoie une BoardPose, ou None avec la cause dans self.reason."""
        pose = self._solve(markers, camera) if markers is not None else None
        if markers is None:
            self.reason = 'il faut exactement quatre repères visibles'
        if pose is None:
            self.rejected += 1
            # Après une longue interruption, la pose passée ne prouve plus rien.
            if self.rejected > 10:
                self.previous = None
            return None
        self.previous = pose
        self.rejected = 0
        self.reason = ''
        return pose

    def _solve(self, markers, camera):
        points = self.dimensions.marker_points
        candidates = []
        for guess in self._initial_guesses(markers, camera):
            vector, translation = cv2.solvePnPRefineLM(
                points, markers.reshape(-1, 1, 2), camera.matrix, camera.distortion, *guess)
            rotation = cv2.Rodrigues(vector)[0]
            pose = BoardPose(rotation, np.asarray(translation).reshape(3))
            projected = cv2.projectPoints(points, vector, translation, camera.matrix,
                                          camera.distortion)[0].reshape(-1, 2)
            error = math.sqrt(np.mean(np.sum((projected - markers) ** 2, axis=1)))
            depths = points @ rotation.T[:, 2] + pose.translation[2]
            # Les deux axes en butée se combinent : racine de 2 fois la limite,
            # plus 10 % pour le dépassement du servomoteur.
            plausible = (np.all(depths > 0) and rotation[2, 2] < 0
                         and pose.tilt < 1.1 * math.sqrt(2) * self.dimensions.max_tilt)
            if plausible and error <= self.max_reprojection_error:
                candidates.append((error, pose))
        if not candidates:
            self.reason = 'reprojection ou inclinaison incohérente'
            return None
        if self.previous is not None:
            candidates = [c for c in candidates if self._is_continuous(c[1])]
            if not candidates:
                self.reason = 'saut de pose'
                return None
        best_error, best = min(candidates, key=lambda c: c[0])
        if self.previous is None and any(
                error < 1.5 * best_error
                and rotation_angle(pose.rotation, best.rotation) > self.max_tilt_jump
                for error, pose in candidates):
            self.reason = 'pose ambiguë'
            return None
        return best

    def _initial_guesses(self, markers, camera):
        """
        Points de départ du raffinement : les deux solutions d'IPPE et la vue frontale.

        Un plan admet deux poses proches en vue frontale, qu'IPPE donne toutes
        les deux. Mais il est mal conditionné presque à plat (1 degré d'erreur
        sur la première image Gazebo) et renvoie une rotation nulle, donc un
        plateau retourné, si les repères sont parfaitement symétriques.
        """
        points = self.dimensions.marker_points
        count, rotations, translations = cv2.solvePnPGeneric(
            points, markers.reshape(-1, 1, 2), camera.matrix, camera.distortion,
            flags=cv2.SOLVEPNP_IPPE)[:3]
        guesses = [(np.array(rotations[k], dtype=np.float64),
                    np.array(translations[k], dtype=np.float64)) for k in range(count)]
        normalized = camera.normalize(markers)
        spread = np.linalg.norm(normalized - normalized.mean(axis=0), axis=1).mean()
        depth = np.linalg.norm(points, axis=1).mean() / spread
        center = np.array([*(depth * normalized.mean(axis=0)), depth])
        guesses.append((np.array([[math.pi], [0.0], [0.0]]), center.reshape(3, 1)))
        return guesses

    def _is_continuous(self, pose):
        shift = np.linalg.norm(pose.translation - self.previous.translation)
        turn = rotation_angle(pose.rotation, self.previous.rotation)
        # Chaque image manquée laisse au plateau le temps de tourner davantage.
        return (shift <= self.max_center_jump
                and turn <= self.max_tilt_jump * (1 + self.rejected))


def rotation_angle(first, second):
    cosine = (np.trace(first.T @ second) - 1) / 2
    return math.acos(max(-1.0, min(1.0, float(cosine))))


def fit_goal(mask, pose, camera, dimensions):
    """Centre (x, y) du disque vert dans board, ou None."""
    contours = find_contours(mask)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea).reshape(-1, 2)
    outline = pixels_to_plane(contour, 0.0, pose, camera)
    if np.isnan(outline).any():
        return None
    # Le cercle englobant tolère que la bille ou un mur cache une partie du disque.
    center, radius = cv2.minEnclosingCircle((outline * 1000).astype(np.float32))
    if abs(radius / 1000 - dimensions.goal_radius) > 0.25 * dimensions.goal_radius:
        return None
    return np.array(center) / 1000


class MapBuilder:
    """Combine plusieurs images stables en une carte d'occupation et une cible."""

    FINE_STEPS = 3      # sous-échantillonnage de chaque cellule

    def __init__(self, dimensions, resolution, frames):
        self.dimensions = dimensions
        self.grid = Grid(dimensions.width, dimensions.height, resolution)
        self.fine_grid = Grid(dimensions.width, dimensions.height, resolution / self.FINE_STEPS)
        self.frames = frames
        self.reset()

    def reset(self):
        shape = self.grid.rows, self.grid.columns
        self.walls = np.zeros(shape, np.float32)
        self.seen = np.zeros(shape, np.float32)
        self.goals = []
        self.count = 0

    def add(self, wall_mask, goal_mask, pose, camera):
        """Ajoute une image. Renvoie True quand la carte et la cible sont prêtes."""
        goal = fit_goal(goal_mask, pose, camera, self.dimensions)
        if goal is None:
            return False
        self.goals.append(goal)
        # Le bleu est peint sur le dessus des murs : on rectifie à leur hauteur.
        self.walls += self._sample(wall_mask, pose, camera)
        self.seen += self._sample(np.full_like(wall_mask, 255), pose, camera)
        self.count += 1
        return self.count >= self.frames

    def _sample(self, mask, pose, camera):
        fine = rectify(mask, self.dimensions.wall_height, pose, camera, self.fine_grid)
        size = self.grid.columns, self.grid.rows
        return cv2.resize(fine, size, interpolation=cv2.INTER_AREA).astype(np.float32) / 255

    def occupancy(self):
        """Carte dans l'ordre d'OccupancyGrid (ligne 0 en bas)."""
        ratio = self.walls / max(self.count, 1)
        # Une cellule à cheval sur un bord de mur compte comme occupée dès 40 %.
        cells = np.where(ratio > 0.4, OCCUPIED, FREE).astype(np.int8)
        cells[self.seen / max(self.count, 1) < 0.99] = UNKNOWN
        return flip_rows(cells)

    def goal(self):
        return np.median(np.array(self.goals), axis=0)


def detect_ball(mask, pose, camera, dimensions, radius_tolerance, min_fill, predicted=None):
    """
    Position (x, y) du centre de la bille dans board, ou None.

    Le cercle englobant reste centré sur la bille même si un mur en cache un
    bord, ce qui n'est pas le cas du barycentre des pixels orange.
    """
    focal = camera.matrix[0, 0]
    candidates = []
    for contour in find_contours(mask):
        (u, v), radius = cv2.minEnclosingCircle(contour)
        if radius < 2:
            continue
        position = pixels_to_plane([(u, v)], dimensions.ball_radius, pose, camera)[0]
        if np.isnan(position).any():
            continue
        depth = float(pose.rotation[2] @ [*position, dimensions.ball_radius]
                      + pose.translation[2])
        expected = focal * dimensions.ball_radius / depth
        # findContours passe par le centre des pixels : il manque un demi-pixel.
        if abs(radius + 0.5 - expected) > radius_tolerance * expected:
            continue
        if cv2.contourArea(contour) < min_fill * math.pi * radius ** 2:
            continue
        inside = (abs(position[0]) <= dimensions.width / 2
                  and abs(position[1]) <= dimensions.height / 2)
        if inside:
            candidates.append(position)
    if not candidates:
        return None
    if predicted is None:
        # Sans prédiction, deux candidats sont indiscernables : on s'abstient.
        return candidates[0] if len(candidates) == 1 else None
    return min(candidates, key=lambda p: np.linalg.norm(p - predicted))
