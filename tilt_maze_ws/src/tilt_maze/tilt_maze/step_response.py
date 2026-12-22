"""
Mesure le signe et le gain de chaque axe par de petits échelons.

À lancer avec control:=false sur le niveau open. L'outil fait rouler la bille
et lit sa position exacte : c'est un essai d'identification, il ne sert
jamais au pilotage.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage

STEP = math.radians(1.0)
HOLD = 0.8          # durée de l'échelon, en secondes simulées
SETTLED = 0.25      # début de la fenêtre d'ajustement, servo établi


class StepResponse(Node):
    """Enchaîne quatre échelons (+/- sur chaque axe), avec retour symétrique."""

    def __init__(self):
        super().__init__('step_response', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.publishers_ = {
            axis: self.create_publisher(Float64, f'/maze/{axis}_cmd', 1)
            for axis in ('roll', 'pitch')}
        # Impulsion puis freinage opposé : la bille revient presque à l'arrêt.
        # On commence vers l'intérieur du plateau, le départ étant dans un coin.
        self.sequence = [('pitch', 1), ('roll', 1), ('pitch', -1), ('roll', -1)]
        self.index = 0
        self.start = None
        self.samples = []
        self.angles = []
        self.results = []
        self.create_subscription(TFMessage, '/evaluation/ball_pose', self.on_ball, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_timer(0.01, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_ball(self, message):
        transform = message.transforms[0]
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
        position = transform.transform.translation
        self.samples.append((stamp, position.x, position.y))

    def on_joints(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        angles = dict(zip(message.name, message.position))
        self.angles.append((stamp, angles['roll'], angles['pitch']))

    def command(self, axis, value):
        for name, publisher in self.publishers_.items():
            publisher.publish(Float64(data=value if name == axis else 0.0))

    def tick(self):
        now = self.now()
        if not self.samples or now <= 1.0:
            return
        if self.start is None:
            self.start = now
        axis, sign = self.sequence[self.index]
        elapsed = now - self.start
        if elapsed < HOLD:
            self.command(axis, sign * STEP)
        elif elapsed < 2 * HOLD:
            self.command(axis, -sign * STEP)
        elif elapsed < 2 * HOLD + 0.5:
            self.command(axis, 0.0)
        else:
            self.report(axis, sign)
            self.index += 1
            self.start = None
            if self.index == len(self.sequence):
                raise SystemExit

    def report(self, axis, sign):
        """Ajuste une parabole sur la phase établie de l'échelon."""
        window = self.start + SETTLED, self.start + HOLD
        ball = np.array([s for s in self.samples if window[0] <= s[0] <= window[1]])
        joints = np.array([a for a in self.angles if window[0] <= a[0] <= window[1]])
        time = ball[:, 0] - window[0]
        acceleration = [2 * np.polyfit(time, ball[:, k], 2)[0] for k in (1, 2)]
        angle = joints[:, 1 if axis == 'roll' else 2].mean()
        along = acceleration[1] if axis == 'roll' else acceleration[0]
        rest = [a[1 if axis == 'roll' else 2] for a in self.angles[-10:]]
        print(f'{axis:5s} {math.degrees(sign * STEP):+.1f} deg : mesuré '
              f'{math.degrees(angle):+.3f} deg, ax={acceleration[0]:+.4f} '
              f'ay={acceleration[1]:+.4f} m/s2, gain={along / angle:+.3f} m/s2/rad '
              f'(modèle {(-1 if axis == "roll" else 1) * 5 * 9.81 / 7:+.3f}), '
              f'retour au neutre {math.degrees(np.mean(rest)):+.4f} deg', flush=True)


def main():
    rclpy.init()
    node = StepResponse()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
