"""Suivi de chemin et loi de commande, sans dépendance à ROS."""

from dataclasses import dataclass
import math

import numpy as np

# Accélération par radian d'une sphère pleine qui roule sans glisser. Un tiers
# environ de l'effet de la pesanteur part dans la rotation : 5/7 au lieu de 1.
ROLLING_GAIN = 5 * 9.81 / 7


class PathFollower:
    """Situe la bille sur le chemin et choisit le point visé."""

    def __init__(self, lookahead, corner_lookahead, corner_angle, search_window):
        self.lookahead = lookahead
        self.corner_lookahead = corner_lookahead
        self.corner_angle = corner_angle
        self.search_window = search_window
        self.clear()

    def clear(self):
        self.points = np.empty((0, 2))
        self.progress = 0.0

    def set_path(self, points):
        self.points = np.asarray(points, dtype=float)
        lengths = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.abscissa = np.concatenate([[0.0], np.cumsum(lengths)])
        self.progress = 0.0
        directions = np.diff(self.points, axis=0)
        headings = np.arctan2(directions[:, 1], directions[:, 0])
        turns = np.abs((np.diff(headings) + math.pi) % (2 * math.pi) - math.pi)
        self.corners = self.abscissa[1:-1][turns > self.corner_angle]

    @property
    def length(self):
        return float(self.abscissa[-1])

    @property
    def remaining(self):
        return self.length - self.progress

    def point_at(self, s):
        return np.array([np.interp(s, self.abscissa, self.points[:, k]) for k in (0, 1)])

    def advance(self, position):
        """
        Avance l'abscisse curviligne jusqu'au point du chemin proche de la bille.

        La recherche part de la progression acquise et reste bornée : la bille
        ne revient pas en arrière et ne saute pas vers un couloir voisin.
        """
        end = min(self.progress + self.search_window, self.length)
        samples = np.append(np.arange(self.progress, end, 0.002), end)
        points = np.column_stack([
            np.interp(samples, self.abscissa, self.points[:, k]) for k in (0, 1)])
        distances = np.linalg.norm(points - position, axis=1)
        self.progress = float(samples[int(np.argmin(distances))])

    def target(self, position, visible):
        """
        Point visé, au plus à lookahead devant la bille.

        Un virage reste la cible jusqu'à ce que la bille en soit proche : la
        distance au point visé diminue, donc la vitesse aussi. visible(a, b)
        dit si le segment est dégagé ; sinon on rapproche le point.
        """
        limit = min(self.progress + self.lookahead, self.length)
        for corner in self.corners:
            if corner - self.progress > self.corner_lookahead:
                limit = min(limit, float(corner))
                break
            if corner > self.progress:
                limit = min(limit, self.progress + self.corner_lookahead)
        s = limit
        while s > self.progress:
            point = self.point_at(s)
            if visible(position, point):
                return point
            s -= 0.004
        return self.point_at(min(self.progress + 0.006, self.length))


@dataclass(frozen=True)
class Gains:
    kp: float
    kd: float
    ki: float = 0.0
    integral_limit: float = 0.0


class TiltController:
    """Correcteur PD, ou PID si ki > 0, vers les angles du plateau."""

    def __init__(self, gains, max_tilt):
        self.gains = gains
        self.max_tilt = max_tilt
        self.reset()

    def reset(self):
        self.integral = np.zeros(2)

    def compute(self, position, velocity, target, dt):
        """Renvoie (roll, pitch) saturés, en radians."""
        gains = self.gains
        error = np.asarray(target) - position
        proportional = gains.kp * error - gains.kd * np.asarray(velocity)
        limit = self.max_tilt * ROLLING_GAIN
        # Anti-emballement : l'intégrale s'arrête sur un axe déjà saturé.
        free = np.abs(proportional + self.integral) < limit
        self.integral = np.clip(self.integral + gains.ki * error * dt * free,
                                -gains.integral_limit, gains.integral_limit)
        acceleration = np.clip(proportional + self.integral, -limit, limit)
        # Un tangage positif abaisse le côté +x, un roulis positif relève +y.
        return -acceleration[1] / ROLLING_GAIN, acceleration[0] / ROLLING_GAIN


class SlewLimiter:
    """Borne la vitesse de variation des deux consignes."""

    def __init__(self, max_rate):
        self.max_rate = max_rate
        self.reset()

    def reset(self):
        self.value = np.zeros(2)

    def step(self, desired, dt):
        change = self.max_rate * dt
        self.value = self.value + np.clip(np.asarray(desired) - self.value, -change, change)
        return self.value
