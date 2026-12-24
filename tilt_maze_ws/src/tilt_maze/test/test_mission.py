import math

import numpy as np
import pytest
from tilt_maze.control import Gains, PathFollower, ROLLING_GAIN, SlewLimiter, TiltController
from tilt_maze.mission import Mission, MissionConfig, State

MAX_TILT = math.radians(6)
MAX_RATE = math.radians(20)
FRAME = 1 / 30
GOAL = (0.20, 0.0)
PATH = [(0.0, 0.0), GOAL]


def make_mission():
    config = MissionConfig(
        loss_timeout=0.20, recovery_observations=5, max_observation_gap=0.110,
        startup_timeout=20.0, run_timeout=60.0, success_distance=0.015, success_speed=0.020,
        success_duration=1.0, braking_distance=0.080)
    return Mission(config, PathFollower(0.050, 0.018, 0.35, 0.080),
                   TiltController(Gains(7.0, 5.0), MAX_TILT), SlewLimiter(MAX_RATE))


class Simulation:
    """Fait avancer le temps d'une image à l'autre autour d'une Mission."""

    def __init__(self, mission=None):
        self.mission = mission or make_mission()
        self.now = 10.0
        self.mission.set_map(lambda a, b: True)
        self.mission.set_goal(GOAL)

    def step(self, position=None, velocity=(0.0, 0.0)):
        self.now += FRAME
        if position is not None:
            self.mission.observe(self.now, position, velocity)
        return self.mission.tick(self.now)

    def run(self, seconds, position=None, velocity=(0.0, 0.0)):
        return [self.step(position, velocity) for _ in range(round(seconds / FRAME))]

    def start_tracking(self, position=(0.0, 0.0)):
        self.run(0.3, position)
        assert self.mission.state is State.PLANNING
        self.mission.set_path(self.now, [position, GOAL])
        self.step(position)
        assert self.mission.state in (State.TRACKING, State.BRAKING)
        return self


# --- Loi de commande ------------------------------------------------------

@pytest.mark.parametrize('target, roll_sign, pitch_sign', [
    ((0.02, 0), 0, 1), ((-0.02, 0), 0, -1), ((0, 0.02), -1, 0), ((0, -0.02), 1, 0)])
def test_command_signs(target, roll_sign, pitch_sign):
    controller = TiltController(Gains(7.0, 5.0), MAX_TILT)
    roll, pitch = controller.compute(np.zeros(2), np.zeros(2), target, FRAME)
    assert np.sign([roll, pitch]).tolist() == [roll_sign, pitch_sign]
    assert abs(roll) + abs(pitch) == pytest.approx(7.0 * 0.02 / ROLLING_GAIN)


def test_command_brakes_a_ball_passing_over_the_target():
    controller = TiltController(Gains(7.0, 5.0), MAX_TILT)
    _, pitch = controller.compute(np.zeros(2), np.array([0.1, 0.0]), (0, 0), FRAME)
    assert pitch < 0


def test_saturation_and_integral_windup():
    controller = TiltController(Gains(7.0, 5.0, ki=5.0, integral_limit=0.1), MAX_TILT)
    for _ in range(300):
        command = controller.compute(np.zeros(2), np.zeros(2), (1.0, -1.0), FRAME)
    assert command == pytest.approx((MAX_TILT, MAX_TILT))
    assert controller.integral == pytest.approx([0, 0])     # figée pendant la saturation
    for _ in range(3000):
        controller.compute(np.zeros(2), np.zeros(2), (0.02, 0.0), FRAME)
    assert controller.integral[0] == pytest.approx(0.1)


def test_slew_limit():
    limiter = SlewLimiter(MAX_RATE)
    first = limiter.step((MAX_TILT, -MAX_TILT), FRAME)
    assert first == pytest.approx([MAX_RATE * FRAME, -MAX_RATE * FRAME])


# --- Suivi de chemin ------------------------------------------------------

def make_follower():
    follower = PathFollower(0.050, 0.018, 0.35, 0.080)
    follower.set_path([(0, 0), (0.2, 0), (0.2, 0.2)])
    return follower


def always(a, b):
    return True


def test_lookahead_waits_for_the_corner():
    follower = make_follower()
    for x in (0.06, 0.12, 0.17):
        follower.advance(np.array([x, 0.0]))
    assert follower.target((0.17, 0.0), always) == pytest.approx((0.2, 0.0))
    follower.advance(np.array([0.19, 0.0]))
    assert follower.target((0.19, 0.0), always) == pytest.approx((0.2, 0.008))


def test_progress_never_goes_back_nor_jumps():
    follower = make_follower()
    follower.advance(np.array([0.07, 0.0]))
    progress = follower.progress
    follower.advance(np.array([0.02, 0.0]))
    assert follower.progress == progress
    follower.set_path([(0, 0), (0.2, 0), (0.2, 0.03), (0, 0.03)])   # demi-tour serré
    follower.advance(np.array([0.05, 0.028]))
    assert follower.progress <= 0.08


def test_target_is_pulled_back_when_hidden():
    follower = make_follower()
    target = follower.target((0.0, 0.0), lambda a, b: b[0] <= 0.03)
    assert target[0] <= 0.03


# --- Machine à états ------------------------------------------------------

def test_no_command_before_everything_is_known():
    mission = make_mission()
    for k in range(60):
        now = 10 + k * FRAME
        mission.observe(now, (0, 0), (0, 0))
        assert mission.tick(now) == pytest.approx((0, 0))
    assert mission.state is State.CALIBRATING


def test_nominal_run_reaches_success():
    simulation = Simulation().start_tracking()
    simulation.run(1.2, position=(0.195, 0.0))
    assert simulation.mission.state is State.SUCCESS


def test_single_centered_image_is_not_a_success():
    simulation = Simulation().start_tracking((0.15, 0.0))
    simulation.step(GOAL)
    simulation.run(0.15)        # plus aucune mesure, sous le seuil de perte
    assert simulation.mission.state is not State.SUCCESS
    simulation.run(3.0)
    assert simulation.mission.state is State.LOST


def test_crossing_the_target_too_fast_is_not_a_success():
    simulation = Simulation().start_tracking((0.15, 0.0))
    simulation.run(2.0, position=GOAL, velocity=(0.05, 0.0))
    assert simulation.mission.state is State.BRAKING


def test_interruption_resets_the_success_counter():
    simulation = Simulation().start_tracking((0.15, 0.0))
    simulation.run(0.9, position=GOAL)
    simulation.run(3 * FRAME)       # trois images manquées, bille non déclarée perdue
    simulation.run(0.9, position=GOAL)
    assert simulation.mission.state is State.BRAKING
    simulation.run(0.2, position=GOAL)
    assert simulation.mission.state is State.SUCCESS


def test_skipped_images_are_tolerated_but_invalid_ones_are_not():
    """Sauter une image par manque de calcul n'est pas perdre la bille de vue."""
    simulation = Simulation().start_tracking((0.15, 0.0))
    for _ in range(5):
        simulation.run(0.1, position=GOAL)
        simulation.run(2 * FRAME)
    assert simulation.mission.state is State.BRAKING
    simulation.now += FRAME
    simulation.mission.miss(simulation.now)     # image traitée, bille absente
    simulation.run(0.9, position=GOAL)
    assert simulation.mission.state is State.BRAKING
    for _ in range(3):
        simulation.run(2 * FRAME)
        simulation.run(0.1, position=GOAL)
    assert simulation.mission.state is State.SUCCESS


def test_late_miss_does_not_break_a_newer_series():
    simulation = Simulation().start_tracking()
    before = simulation.mission.streak
    simulation.mission.miss(simulation.now - 1.0)
    assert simulation.mission.streak == before


def test_loss_returns_to_neutral_with_the_slew_limit():
    simulation = Simulation().start_tracking()
    simulation.run(0.5, position=(0.0, 0.0), velocity=(-0.3, 0.0))
    before = np.array(simulation.mission.limiter.value)
    assert abs(before[1]) > math.radians(3)
    commands = simulation.run(0.6)
    assert simulation.mission.state is State.LOST
    assert commands[-1] == pytest.approx((0, 0))
    steps = np.abs(np.diff([c[1] for c in commands]))
    assert steps.max() <= MAX_RATE * FRAME + 1e-9


def test_recovery_needs_five_observations_and_a_fresh_path():
    simulation = Simulation().start_tracking()
    old_stamp = simulation.now
    simulation.run(0.5)
    simulation.run(4 * FRAME, position=(0.05, 0.0))
    assert simulation.mission.state is State.LOST
    simulation.step((0.05, 0.0))
    assert simulation.mission.state is State.PLANNING
    simulation.mission.set_path(old_stamp, PATH)        # calculé avant la perte
    assert simulation.mission.state is State.PLANNING
    simulation.mission.set_path(simulation.now, PATH)
    assert simulation.mission.state is State.TRACKING


def test_stale_images_do_not_refresh_the_ball():
    simulation = Simulation().start_tracking()
    stale = simulation.now
    for _ in range(10):
        simulation.now += FRAME
        simulation.mission.observe(stale, (0.0, 0.0), (0.0, 0.0))
        simulation.mission.tick(simulation.now)
    assert simulation.mission.state is State.LOST


def test_empty_path_keeps_the_board_flat():
    simulation = Simulation()
    simulation.run(0.3, position=(0.0, 0.0))
    simulation.mission.set_path(simulation.now, [])
    commands = simulation.run(30.0, position=(0.0, 0.0))
    assert simulation.mission.state is State.NO_PATH
    assert np.abs(commands).max() == 0


def test_run_timeout_starts_with_the_first_command():
    simulation = Simulation()
    simulation.run(5.0, position=(0.0, 0.0))
    simulation.start_tracking()
    simulation.run(59.5, position=(0.0, 0.0), velocity=(0.0, 0.0))
    assert simulation.mission.state is State.TRACKING
    commands = simulation.run(1.5, position=(0.0, 0.0))
    assert simulation.mission.state is State.TIMEOUT
    assert commands[-1] == pytest.approx((0, 0))
    assert '60 s' in simulation.mission.cause


def test_startup_timeout_names_the_missing_part():
    mission = make_mission()
    for k in range(700):
        mission.tick(10 + k * FRAME)
    assert mission.state is State.TIMEOUT
    assert 'carte' in mission.cause


def test_pause_stops_every_timer():
    simulation = Simulation().start_tracking()
    before = simulation.mission.limiter.value.copy()
    for _ in range(1000):       # l'horloge simulée n'avance plus
        simulation.mission.tick(simulation.now)
    assert simulation.mission.state is State.TRACKING
    assert simulation.mission.limiter.value == pytest.approx(before)


def test_reset_after_time_jump():
    simulation = Simulation().start_tracking()
    simulation.run(0.3, position=(0.0, 0.0))
    simulation.mission.reset()
    assert simulation.mission.state is State.CALIBRATING
    assert simulation.mission.tick(0.1) == pytest.approx((0, 0))
    assert simulation.mission.ball_stamp is None
    assert len(simulation.mission.follower.points) == 0


def test_closed_loop_on_the_rolling_model():
    """Bille idéale (5/7 g sin θ) avec retard d'une image : arrêt dans la cible."""
    simulation = Simulation().start_tracking()
    position, velocity = np.zeros(2), np.zeros(2)
    delayed = [(position.copy(), velocity.copy())] * 2
    for _ in range(round(20 / FRAME)):
        roll, pitch = simulation.step(*delayed.pop(0))
        velocity = velocity + ROLLING_GAIN * np.array([math.sin(pitch), -math.sin(roll)]) * FRAME
        position = position + velocity * FRAME
        delayed.append((position.copy(), velocity.copy()))
        if simulation.mission.state is State.SUCCESS:
            break
    assert simulation.mission.state is State.SUCCESS
    assert np.linalg.norm(position - GOAL) < 0.010
