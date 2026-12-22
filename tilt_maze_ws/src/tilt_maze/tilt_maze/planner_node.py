"""Nœud de planification : carte + cible + bille -> chemin."""

import math

from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from tilt_maze.planning import distance_to_path
from tilt_maze.ros_utils import (
    declare_dimensions, declare_planning, FRAME, FRESH, LATCHED, on_time_reset,
    planner_from_message, require, run_node, to_seconds)


class PlannerNode(Node):
    """
    Calcule un chemin quand le contrôleur est en PLANNING, ou après un écart.

    Chaque chemin porte la date de la mesure dont il part : le contrôleur peut
    ainsi écarter un chemin calculé avant une perte de la bille.
    """

    def __init__(self):
        super().__init__('planner_node')
        self.dimensions = declare_dimensions(self)
        self.options = declare_planning(self)
        self.replan_distance = require(self, 'planning.replan_distance')
        self.min_period = require(self, 'planning.min_period')
        self.path_publisher = self.create_publisher(Path, '/maze/path', LATCHED)
        self.create_subscription(OccupancyGrid, '/maze/map', self.on_map, LATCHED)
        self.create_subscription(PointStamped, '/maze/goal', self.on_goal, LATCHED)
        self.create_subscription(String, '/maze/status', self.on_status, LATCHED)
        self.create_subscription(Odometry, '/maze/ball', self.on_ball, FRESH)
        self.clear()
        self.jump_handle = on_time_reset(self, self.reset)

    def clear(self):
        self.planner = None
        self.goal = None
        self.state = ''
        self.path = []
        self.last_attempt = -math.inf
        self.last_start = None

    def reset(self):
        self.clear()
        self.publish(self.get_clock().now().to_msg())

    def on_map(self, message):
        self.planner = planner_from_message(message, self.dimensions, self.options)

    def on_goal(self, message):
        self.goal = message.point.x, message.point.y

    def on_status(self, message):
        self.state = message.data.split(':')[0]

    def needs_path(self, position):
        if self.state == 'PLANNING':
            return True
        if self.state in ('TRACKING', 'BRAKING'):
            return bool(self.path) and distance_to_path(position, self.path) > self.replan_distance
        if self.state == 'NO_PATH':
            # La carte est figée : seul un autre départ peut changer le résultat.
            return math.dist(position, self.last_start) > self.replan_distance
        return False

    def on_ball(self, message):
        if self.planner is None or self.goal is None:
            return
        stamp = to_seconds(message.header.stamp)
        position = message.pose.pose.position.x, message.pose.pose.position.y
        if stamp - self.last_attempt < self.min_period or not self.needs_path(position):
            return
        self.last_attempt = stamp
        self.last_start = position
        self.path = self.planner.plan(position, self.goal)
        self.publish(message.header.stamp)
        length = sum(math.dist(a, b) for a, b in zip(self.path[:-1], self.path[1:]))
        self.get_logger().info(
            f'Chemin de {length:.2f} m en {len(self.path)} points' if self.path
            else 'Aucun passage entre la bille et la cible')

    def publish(self, stamp):
        message = Path()
        message.header.stamp = stamp
        message.header.frame_id = FRAME
        for x, y in self.path:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_publisher.publish(message)


def main():
    run_node(PlannerNode)


if __name__ == '__main__':
    main()
