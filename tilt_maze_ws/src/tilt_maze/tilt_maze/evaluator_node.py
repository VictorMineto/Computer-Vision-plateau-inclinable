"""
Évaluateur indépendant : compare ce que dit le système à l'état exact.

Il ne publie rien. Il attend un état final, écrit une ligne de CSV et s'arrête,
ce qui termine le lancement.
"""

import csv
import math
from pathlib import Path

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tilt_maze.evaluation import localization_errors, longest_stay, relative_positions
from tilt_maze.levels import cell_center, load_level
from tilt_maze.ros_utils import LATCHED, now_seconds, require, run_node, to_seconds

FINAL_STATES = 'SUCCESS', 'TIMEOUT', 'NO_PATH'
OBSERVE_AFTER_END = 1.0     # s simulées après l'état final
TRUTH_TIMEOUT = 20.0        # s simulées sans pose exacte avant d'abandonner
MAX_DISTANCE, MAX_SPEED, MIN_STAY = 0.015, 0.020, 1.0
FIELDS = ('niveau', 'graine', 'perturbations', 'depart_x_mm', 'depart_y_mm', 'duree_s',
          'etat_final', 'cause',
          'reussite_annoncee', 'reussite_mesuree', 'maintien_mesure_s', 'erreur_mediane_mm',
          'erreur_p95_mm', 'images_valides_pct', 'pertes_de_suivi')


def to_nanoseconds(stamp):
    return stamp.sec * 10 ** 9 + stamp.nanosec


class EvaluatorNode(Node):

    def __init__(self):
        super().__init__('evaluator_node')
        self.level = require(self, 'level')
        self.seed = require(self, 'seed')
        self.disturbed = require(self, 'disturb')
        self.report = require(self, 'report')
        # L'évaluateur est un arbitre : lui peut lire la position réelle de G.
        grid = load_level(require(self, 'level_file'))
        self.goal = np.array(cell_center(*grid.find('G')))
        self.board, self.ball = {}, {}
        self.estimates, self.frames = [], []
        self.history = []       # (instant, état)
        self.status = ''
        self.create_subscription(TFMessage, '/evaluation/board_pose', self.on_board, 200)
        self.create_subscription(TFMessage, '/evaluation/ball_pose', self.on_ball_truth, 200)
        self.create_subscription(Odometry, '/maze/ball', self.on_estimate, 50)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_frame, 50)
        self.create_subscription(String, '/maze/status', self.on_status, LATCHED)
        self.create_timer(0.1, self.check_end)

    def on_board(self, message):
        for transform in message.transforms:
            if transform.child_frame_id.endswith('board'):
                p, q = transform.transform.translation, transform.transform.rotation
                self.board[to_nanoseconds(transform.header.stamp)] = (
                    (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    def on_ball_truth(self, message):
        for transform in message.transforms:
            p = transform.transform.translation
            self.ball[to_nanoseconds(transform.header.stamp)] = (p.x, p.y, p.z)

    def on_estimate(self, message):
        position = message.pose.pose.position
        self.estimates.append((to_seconds(message.header.stamp), position.x, position.y))

    def on_frame(self, message):
        self.frames.append(to_seconds(message.header.stamp))

    def on_status(self, message):
        self.status = message.data
        self.history.append((now_seconds(self), message.data.split(':')[0]))

    def check_end(self):
        if not self.history or self.history[-1][1] not in FINAL_STATES:
            return
        now, end = now_seconds(self), self.history[-1][0]
        # Une impasse est annoncée dès la première seconde, parfois avant que
        # les poses exactes n'arrivent : on attend de les avoir observées aussi.
        common = self.board.keys() & self.ball.keys()
        if not common:
            if now - end > TRUTH_TIMEOUT:
                self.get_logger().error('Aucune pose exacte reçue : bilan impossible')
                raise SystemExit
            return
        if now - max(end, min(common) * 1e-9) < OBSERVE_AFTER_END:
            return
        self.write(self.summarize())
        raise SystemExit

    def summarize(self):
        times, positions = relative_positions(self.board, self.ball)
        end, state = self.history[-1]
        starts = [t for t, name in self.history if name == 'TRACKING']
        begin = starts[0] if starts else end
        row = {
            'niveau': Path(self.level).stem, 'graine': self.seed,
            'perturbations': int(self.disturbed),
            'depart_x_mm': f'{positions[0, 0] * 1000:.2f}',
            'depart_y_mm': f'{positions[0, 1] * 1000:.2f}',
            'duree_s': f'{end - begin:.2f}', 'etat_final': state,
            'cause': self.status.partition(': ')[2],
            'reussite_annoncee': int(state == 'SUCCESS'),
            'pertes_de_suivi': sum(name == 'LOST' for _, name in self.history)}
        stay = longest_stay(times, positions, self.goal, MAX_DISTANCE, MAX_SPEED)
        row['maintien_mesure_s'] = f'{stay:.2f}'
        # La référence échantillonnée à 5 ms peut perdre un pas à chaque bout.
        row['reussite_mesuree'] = int(stay >= MIN_STAY - 0.011)

        errors = 1000 * localization_errors(self.estimates, times, positions)
        row['erreur_mediane_mm'] = f'{np.median(errors):.2f}' if len(errors) else math.nan
        row['erreur_p95_mm'] = f'{np.percentile(errors, 95):.2f}' if len(errors) else math.nan
        frames = {round(t, 3) for t in self.frames if begin <= t <= end}
        valid = {round(t, 3) for t, _, _ in self.estimates} & frames
        row['images_valides_pct'] = f'{100 * len(valid) / len(frames):.1f}' if frames else math.nan
        return row

    def write(self, row):
        self.get_logger().info('Bilan : ' + ', '.join(f'{k}={v}' for k, v in row.items()))
        if row['reussite_annoncee'] != row['reussite_mesuree']:
            self.get_logger().warning('La réussite annoncée diffère de la réussite mesurée')
        if not self.report:
            return
        path = Path(self.report)
        path.parent.mkdir(parents=True, exist_ok=True)
        new = not path.exists()
        with path.open('a', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, FIELDS)
            if new:
                writer.writeheader()
            writer.writerow(row)


def main():
    run_node(EvaluatorNode)


if __name__ == '__main__':
    main()
