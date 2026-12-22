"""Vue de dessus annotée. Purement passif : son absence ne change rien au jeu."""

import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64, String
from tilt_maze.geometry import flip_rows
from tilt_maze.ros_utils import (
    declare_dimensions, declare_planning, FRESH, LATCHED, LATEST, on_time_reset,
    planner_from_message, run_node, to_seconds)

SCALE = 1.5                 # agrandissement de l'image rectifiée
PANEL = 300                 # largeur du bandeau de texte, en pixels
PLANNED = (200, 60, 200)    # violet, BGR
OBSERVED = (0, 90, 230)     # orange
TARGET = (0, 0, 220)
FORBIDDEN = (60, 60, 200)
STATE_COLORS = {'SUCCESS': (80, 200, 80), 'LOST': (60, 60, 230), 'NO_PATH': (60, 60, 230),
                'TIMEOUT': (60, 60, 230)}


class DebugViewNode(Node):

    def __init__(self):
        super().__init__('debug_view_node')
        self.dimensions = declare_dimensions(self)
        self.options = declare_planning(self)
        self.bridge = CvBridge()
        self.commands = {'roll': 0.0, 'pitch': 0.0}
        self.measured = {}
        self.status = ''
        self.clear()
        self.publisher = self.create_publisher(Image, '/maze/debug/image', 1)
        self.create_subscription(Image, '/maze/debug/rectified', self.on_view, LATEST)
        self.create_subscription(OccupancyGrid, '/maze/map', self.on_map, LATCHED)
        self.create_subscription(PointStamped, '/maze/goal', self.on_goal, LATCHED)
        self.create_subscription(Path, '/maze/path', self.on_path, LATCHED)
        self.create_subscription(String, '/maze/status', self.on_status, LATCHED)
        self.create_subscription(Odometry, '/maze/ball', self.on_ball, FRESH)
        self.create_subscription(PointStamped, '/maze/debug/target', self.on_target, 1)
        self.create_subscription(JointState, '/joint_states', self.on_joints, LATEST)
        for axis in self.commands:
            self.create_subscription(
                Float64, f'/maze/{axis}_cmd',
                lambda message, axis=axis: self.commands.update({axis: message.data}), 1)
        self.jump_handle = on_time_reset(self, self.clear)

    def clear(self):
        self.forbidden = None
        self.goal = None
        self.path = []
        self.trail = []
        self.ball = None
        self.target = None

    def on_map(self, message):
        self.forbidden = flip_rows(
            ~planner_from_message(message, self.dimensions, self.options).allowed)

    def on_goal(self, message):
        self.goal = message.point.x, message.point.y

    def on_path(self, message):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in message.poses]

    def on_status(self, message):
        self.status = message.data
        if self.status.split(':')[0] not in ('TRACKING', 'BRAKING', 'SUCCESS'):
            self.target = None

    def on_target(self, message):
        self.target = message.point.x, message.point.y

    def on_joints(self, message):
        self.measured = dict(zip(message.name, message.position))

    def on_ball(self, message):
        self.ball = message
        point = message.pose.pose.position.x, message.pose.pose.position.y
        if not self.trail or math.dist(point, self.trail[-1]) > 0.002:
            self.trail.append(point)

    def pixel(self, point, size):
        """Mètres -> pixel de la vue agrandie ; y monte, v descend."""
        width, height = size
        return (round((point[0] / self.dimensions.width + 0.5) * width),
                round((0.5 - point[1] / self.dimensions.height) * height))

    def on_view(self, message):
        view = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        view = cv2.resize(view, None, fx=SCALE, fy=SCALE)
        size = view.shape[1], view.shape[0]
        if self.forbidden is not None:
            mask = cv2.resize(self.forbidden.astype(np.uint8), size,
                              interpolation=cv2.INTER_NEAREST) > 0
            view[mask] = (0.7 * view[mask] + 0.3 * np.array(FORBIDDEN)).astype(np.uint8)
        self.draw_dashes(view, [self.pixel(p, size) for p in self.path], PLANNED)
        trail = np.array([self.pixel(p, size) for p in self.trail], np.int32)
        if len(trail) > 1:
            cv2.polylines(view, [trail], False, OBSERVED, 2, cv2.LINE_AA)
        if self.goal is not None:
            cv2.drawMarker(view, self.pixel(self.goal, size), (0, 80, 0), cv2.MARKER_CROSS, 24, 2)
        if self.target is not None:
            cv2.circle(view, self.pixel(self.target, size), 6, TARGET, 2, cv2.LINE_AA)
        stamp = to_seconds(message.header.stamp)
        speed = None
        # Une bille perdue ne doit pas rester dessinée comme si on la voyait.
        if self.ball is not None and stamp - to_seconds(self.ball.header.stamp) < 0.2:
            position, velocity = self.ball.pose.pose.position, self.ball.twist.twist.linear
            speed = math.hypot(velocity.x, velocity.y)
            center = self.pixel((position.x, position.y), size)
            tip = self.pixel((position.x + 0.5 * velocity.x, position.y + 0.5 * velocity.y), size)
            cv2.circle(view, center, round(self.dimensions.ball_radius / self.dimensions.width
                                           * size[0]), (0, 0, 0), 1, cv2.LINE_AA)
            cv2.arrowedLine(view, center, tip, (0, 0, 0), 2, cv2.LINE_AA, tipLength=0.3)
        output = self.bridge.cv2_to_imgmsg(
            np.hstack([view, self.panel(size[1], stamp, speed)]), 'bgr8')
        output.header = message.header
        self.publisher.publish(output)

    @staticmethod
    def draw_dashes(image, points, color):
        """Trait pointillé, pour distinguer le chemin prévu du trajet observé."""
        for a, b in zip(points[:-1], points[1:]):
            length = math.dist(a, b)
            for start in np.arange(0, length, 14):
                ends = [tuple(round(a[k] + (b[k] - a[k]) * s / length) for k in (0, 1))
                        for s in (start, min(start + 8, length))]
                cv2.line(image, *ends, color, 2, cv2.LINE_AA)

    def panel(self, height, stamp, speed):
        """Bandeau de texte. Les polices d'OpenCV n'ont pas d'accents."""
        panel = np.full((height, PANEL, 3), 30, np.uint8)
        state, _, cause = self.status.partition(': ')

        def write(text, y, color=(230, 230, 230), scale=0.5, x=16):
            cv2.putText(panel, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1,
                        cv2.LINE_AA)

        write(state or '...', 45, STATE_COLORS.get(state, (240, 200, 90)), 0.9)
        if cause:
            write(cause.encode('ascii', 'replace').decode()[:36], 72, scale=0.4)
        write(f'temps simule  {stamp:7.2f} s', 110)
        write('vitesse       ' + ('   --' if speed is None else f'{speed * 1000:5.0f} mm/s'), 135)
        write('angles (deg)   cmd    mes', 180)
        for row, axis in enumerate(('roll', 'pitch')):
            command = math.degrees(self.commands[axis])
            measured = math.degrees(self.measured.get(axis, math.nan))
            write(axis, 205 + 25 * row)
            write(f'{command:+5.2f}  {measured:+5.2f}', 205 + 25 * row, x=130)
        for row, (color, text) in enumerate((
                (PLANNED, 'chemin prevu'), (OBSERVED, 'trajet observe'),
                (TARGET, 'point vise'), (FORBIDDEN, 'zone interdite'))):
            y = height - 110 + 25 * row
            if color == PLANNED:
                self.draw_dashes(panel, [(16, y - 4), (52, y - 4)], color)
            elif color == TARGET:
                cv2.circle(panel, (34, y - 4), 6, color, 2, cv2.LINE_AA)
            elif color == FORBIDDEN:
                cv2.rectangle(panel, (16, y - 11), (52, y + 2), color, -1)
            else:
                cv2.line(panel, (16, y - 4), (52, y - 4), color, 2)
            write(text, y, x=66)
        return panel


def main():
    run_node(DebugViewNode)


if __name__ == '__main__':
    main()
