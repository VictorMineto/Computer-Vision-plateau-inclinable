"""Calculs de l'évaluateur : pose relative au plateau, erreurs, réussite."""

import numpy as np


def rotation_from_quaternion(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def relative_positions(board_poses, ball_positions):
    """
    Position de la bille dans board aux instants présents des deux côtés.

    board_poses : {instant en ns: (origine, quaternion xyzw)}
    ball_positions : {instant en ns: position dans le monde}
    Renvoie (instants en secondes, positions n x 3).
    """
    stamps = sorted(board_poses.keys() & ball_positions.keys())
    positions = np.empty((len(stamps), 3))
    for k, stamp in enumerate(stamps):
        origin, quaternion = board_poses[stamp]
        rotation = rotation_from_quaternion(*quaternion)
        positions[k] = rotation.T @ (np.asarray(ball_positions[stamp]) - np.asarray(origin))
    return np.array(stamps) * 1e-9, positions


def relative_speeds(times, positions, half_window=0.01):
    """Norme de la vitesse dans board, par différence centrée sur 20 ms."""
    before = np.clip(times - half_window, times[0], times[-1])
    after = np.clip(times + half_window, times[0], times[-1])
    delta = np.column_stack([
        np.interp(after, times, positions[:, k]) - np.interp(before, times, positions[:, k])
        for k in (0, 1)])
    return np.linalg.norm(delta, axis=1) / (after - before)


def longest_stay(times, positions, goal, max_distance, max_speed):
    """Plus longue durée continue dans la cible à faible vitesse, en secondes."""
    settled = ((np.linalg.norm(positions[:, :2] - goal, axis=1) <= max_distance)
               & (relative_speeds(times, positions) <= max_speed))
    best, start = 0.0, None
    for time, inside in zip(times, settled):
        if not inside:
            start = None
            continue
        start = time if start is None else start
        best = max(best, time - start)
    return float(best)


def localization_errors(estimates, times, positions):
    """
    Erreur horizontale des estimations (instant, x, y), en mètres.

    La référence est interpolée à la date de chaque image. Les estimations
    hors de l'intervalle couvert sont ignorées.
    """
    estimates = np.asarray(estimates, dtype=float).reshape(-1, 3)
    covered = (estimates[:, 0] >= times[0]) & (estimates[:, 0] <= times[-1])
    estimates = estimates[covered]
    reference = np.column_stack([
        np.interp(estimates[:, 0], times, positions[:, k]) for k in (0, 1)])
    return np.linalg.norm(estimates[:, 1:] - reference, axis=1)
