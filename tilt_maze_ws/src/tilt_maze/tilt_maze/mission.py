"""
Machine à états de la mission.

Mission reçoit des mesures datées et renvoie des consignes à chaque tick. Elle
ne connaît ni ROS ni Gazebo : les tests lui injectent directement le temps.
"""

from dataclasses import dataclass
import enum

import numpy as np


class State(enum.Enum):
    CALIBRATING = 'CALIBRATING'
    PLANNING = 'PLANNING'
    TRACKING = 'TRACKING'
    BRAKING = 'BRAKING'
    LOST = 'LOST'
    NO_PATH = 'NO_PATH'
    SUCCESS = 'SUCCESS'
    TIMEOUT = 'TIMEOUT'


MOVING = (State.TRACKING, State.BRAKING)


@dataclass(frozen=True)
class MissionConfig:
    loss_timeout: float
    recovery_observations: int
    max_observation_gap: float
    startup_timeout: float
    run_timeout: float
    success_distance: float
    success_speed: float
    success_duration: float
    braking_distance: float


class Mission:
    """Décide de l'état, du point visé et des consignes."""

    def __init__(self, config, follower, controller, limiter):
        self.config = config
        self.follower = follower
        self.controller = controller
        self.limiter = limiter
        self.reset()

    def reset(self):
        """Oublie tout l'essai, par exemple après un retour en arrière du temps."""
        self.state = State.CALIBRATING
        self.cause = ''
        self.goal = None
        self.visible = None
        self.position = self.velocity = None
        self.ball_stamp = None
        self.streak = 0             # observations valides consécutives
        self.streak_start = None
        self.settled_since = None   # début de la présence stable dans la cible
        self.started_at = None      # premier tick
        self.tracking_since = None  # première commande de suivi
        self.path_not_before = None
        self.target = None
        self.last_tick = None
        self.follower.clear()
        self.controller.reset()
        self.limiter.reset()

    def _enter(self, state, cause=''):
        self.state = state
        self.cause = cause
        if state not in MOVING and state is not State.SUCCESS:
            self.target = None
            self.controller.reset()

    # --- Entrées ---------------------------------------------------------

    def set_map(self, visible):
        """Reçoit le test de visibilité issu de la carte observée."""
        self.visible = visible

    def set_goal(self, goal):
        self.goal = np.asarray(goal, dtype=float)

    def observe(self, stamp, position, velocity):
        """Reçoit une mesure valide de la bille, datée par son image."""
        if self.ball_stamp is not None and stamp <= self.ball_stamp:
            return
        gap = None if self.ball_stamp is None else stamp - self.ball_stamp
        if gap is None or gap > self.config.max_observation_gap:
            self.streak = 0
            self.settled_since = None
        if self.streak == 0:
            self.streak_start = stamp
        self.streak += 1
        self.ball_stamp = stamp
        self.position = np.asarray(position, dtype=float)
        self.velocity = np.asarray(velocity, dtype=float)
        self._check_arrival(stamp)

    def miss(self, stamp):
        """
        Signale une image traitée sans mesure valide : la série est rompue.

        Une image simplement sautée, faute de temps de calcul, ne passe pas ici.
        Elle ne dit rien de la bille et reste tolérée jusqu'à max_observation_gap.
        """
        if self.ball_stamp is None or stamp > self.ball_stamp:
            self.streak = 0
            self.streak_start = None
            self.settled_since = None

    def _check_arrival(self, stamp):
        if self.state not in MOVING:
            self.settled_since = None
            return
        settled = (np.linalg.norm(self.position - self.goal) <= self.config.success_distance
                   and np.linalg.norm(self.velocity) <= self.config.success_speed)
        if not settled:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = stamp
        elif stamp - self.settled_since >= self.config.success_duration - 1e-6:
            self._enter(State.SUCCESS)

    def set_path(self, stamp, points):
        """Reçoit un chemin ; stamp est la date de la mesure dont il part."""
        if self.path_not_before is None or stamp < self.path_not_before:
            return
        if self.state not in (State.PLANNING, State.NO_PATH, *MOVING):
            return
        self.path_not_before = stamp
        if len(points) < 2:
            self.follower.clear()
            self._enter(State.NO_PATH, 'aucun passage vers la cible')
            return
        self.follower.set_path(points)
        if self.state not in MOVING:
            self._enter(State.TRACKING)

    # --- Boucle de commande ----------------------------------------------

    def tick(self, now):
        """Renvoie les consignes (roll, pitch) à appliquer."""
        dt = 0.0 if self.last_tick is None else max(0.0, now - self.last_tick)
        self.last_tick = now
        if self.started_at is None:
            self.started_at = now
        self._update_state(now)
        desired = (0.0, 0.0)
        # Après la réussite, le freinage reste actif tant que la bille est vue.
        holding = self.state is State.SUCCESS and not self._ball_is_lost(now)
        if self.state in MOVING or holding:
            desired = self._steer(dt)
        return self.limiter.step(desired, dt)

    def _ball_is_lost(self, now):
        return self.ball_stamp is None or now - self.ball_stamp > self.config.loss_timeout

    def _update_state(self, now):
        config = self.config
        state = self.state
        if state in (State.TIMEOUT, State.SUCCESS):
            return
        if self.tracking_since is None and state is not State.NO_PATH:
            if now - self.started_at > config.startup_timeout:
                self._enter(State.TIMEOUT, 'démarrage : ' + self._missing(now))
                return
        elif (self.tracking_since is not None
              and now - self.tracking_since > config.run_timeout):
            self.follower.clear()
            self._enter(State.TIMEOUT, f'cible non atteinte en {config.run_timeout:.0f} s')
            return

        if state is State.CALIBRATING:
            if self.goal is not None and self.visible is not None and self._observing(now):
                self.path_not_before = self.streak_start
                self._enter(State.PLANNING)
        elif state is State.LOST:
            if self._observing(now):
                self.path_not_before = self.streak_start
                self._enter(State.PLANNING)
        elif state is not State.NO_PATH and self._ball_is_lost(now):
            self.follower.clear()
            self.settled_since = None
            self._enter(State.LOST, f'aucune mesure depuis {config.loss_timeout:.2f} s')
        elif state in MOVING:
            if self.tracking_since is None:
                self.tracking_since = now
            near = self.follower.remaining <= config.braking_distance
            self.state = State.BRAKING if near else State.TRACKING

    def _observing(self, now):
        return (not self._ball_is_lost(now)
                and self.streak >= self.config.recovery_observations)

    def _missing(self, now):
        if self.goal is None or self.visible is None:
            return 'pas de carte ni de cible (caméra ou repères absents ?)'
        if self._ball_is_lost(now):
            return 'bille non détectée'
        return 'pas de réponse du planificateur'

    def _steer(self, dt):
        if self.state is State.SUCCESS:
            self.target = self.goal
        else:
            self.follower.advance(self.position)
            self.target = self.follower.target(self.position, self.visible)
        return self.controller.compute(self.position, self.velocity, self.target, dt)
