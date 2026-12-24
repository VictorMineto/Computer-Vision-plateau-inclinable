"""Dégrade une image parfaite : bruit, flou et éclairage inégal et variable."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class DisturbanceConfig:
    noise: float
    blur: float
    gradient: float
    flicker: float
    flicker_period: float
    tint: float


class ImageDisturbance:
    """
    Applique les défauts dans l'ordre physique : lumière, objectif, capteur.

    La graine fixe tout ce qui est aléatoire. Le bruit change à chaque image ;
    la direction de la lumière et la dominante de couleur durent tout l'essai.
    """

    MARGIN = 64     # le motif de bruit est plus grand que l'image, puis décalé

    def __init__(self, config, seed):
        self.config = config
        self.random = np.random.default_rng(max(seed, 0))
        self.angle = self.random.uniform(0, 2 * math.pi)
        self.phase = self.random.uniform(0, 2 * math.pi)
        self.tint = 1 + self.random.uniform(-config.tint, config.tint, 3)
        self.field = None
        self.patterns = []

    def _prepare(self, shape):
        height, width = shape[:2]
        v, u = np.mgrid[-1:1:height * 1j, -1:1:width * 1j]
        slope = (u * math.cos(self.angle) + v * math.sin(self.angle)) / math.sqrt(2)
        light = 1 + self.config.gradient * slope
        self.field = (light[:, :, None] * self.tint).astype(np.float32)
        size = height + self.MARGIN, width + self.MARGIN, 3
        self.patterns = [
            self.random.normal(0, self.config.noise, size).round().astype(np.int16)
            for _ in range(4)]

    def brightness(self, stamp):
        """Facteur de lumière commun à toute l'image à l'instant donné."""
        angle = 2 * math.pi * stamp / self.config.flicker_period + self.phase
        return 1 + self.config.flicker * math.sin(angle)

    def apply(self, image, stamp):
        """Renvoie une copie dégradée d'une image couleur sur 8 bits."""
        if self.field is None or self.field.shape != image.shape:
            self._prepare(image.shape)
        lit = cv2.multiply(image, self.field, scale=self.brightness(stamp), dtype=cv2.CV_8U)
        if self.config.blur > 0:
            lit = cv2.GaussianBlur(lit, (0, 0), self.config.blur)
        # Tirer 2,4 millions de valeurs par image serait trop lent : on décale
        # au hasard l'un des motifs préparés.
        pattern = self.patterns[self.random.integers(len(self.patterns))]
        top, left = self.random.integers(0, self.MARGIN, 2)
        noise = pattern[top:top + image.shape[0], left:left + image.shape[1]]
        return cv2.add(lit, noise, dtype=cv2.CV_8U)
