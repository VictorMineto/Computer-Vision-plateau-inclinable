"""Filtre de Kalman à vitesse constante pour la bille."""

import numpy as np


class BallTracker:
    """
    État [x, y, vx, vy]. Chaque mise à jour exige une mesure datée.

    L'accélération imposée par l'inclinaison est inconnue du filtre : elle est
    modélisée comme un bruit d'écart type acceleration_noise.
    """

    def __init__(self, acceleration_noise, measurement_noise, gate, reset_after):
        self.acceleration_variance = acceleration_noise ** 2
        self.measurement_variance = measurement_noise ** 2
        self.gate = gate
        self.reset_after = reset_after
        self.reset()

    def reset(self):
        self.stamp = None
        self.state = None
        self.covariance = None

    def _transition(self, dt):
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        return f, g @ g.T * self.acceleration_variance

    def expired(self, stamp):
        return self.stamp is None or stamp - self.stamp > self.reset_after

    def predict_position(self, stamp):
        """Position attendue, ou None si la dernière mesure est trop ancienne."""
        if self.expired(stamp):
            return None
        return self.state[:2] + (stamp - self.stamp) * self.state[2:]

    def update(self, stamp, position):
        """Intègre une mesure. Renvoie False si elle est rejetée."""
        if self.stamp is not None and stamp <= self.stamp:
            return False
        predicted = self.predict_position(stamp)
        if predicted is None:
            self.state = np.array([*position, 0.0, 0.0])
            self.covariance = np.diag([self.measurement_variance] * 2 + [0.04] * 2)
            self.stamp = stamp
            return True
        if np.linalg.norm(np.asarray(position) - predicted) > self.gate:
            return False
        f, q = self._transition(stamp - self.stamp)
        state = f @ self.state
        covariance = f @ self.covariance @ f.T + q
        innovation = covariance[:2, :2] + self.measurement_variance * np.eye(2)
        gain = covariance[:, :2] @ np.linalg.inv(innovation)
        self.state = state + gain @ (np.asarray(position) - state[:2])
        self.covariance = covariance - gain @ covariance[:2, :]
        self.stamp = stamp
        return True

    @property
    def position(self):
        return self.state[:2]

    @property
    def velocity(self):
        return self.state[2:]
