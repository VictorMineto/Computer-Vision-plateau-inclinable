"""Nœud de commande : seul éditeur des consignes de roulis et de tangage."""

from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Float64, Header, String
from tilt_maze.control import Gains, PathFollower, SlewLimiter, TiltController
from tilt_maze.mission import Mission, MissionConfig
from tilt_maze.ros_utils import (
    declare_dimensions, declare_planning, FRAME, FRESH, LATCHED, now_seconds, on_time_reset,
    planner_from_message, require, run_node, to_seconds)


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')
        self.dimensions = declare_dimensions(self)
        self.planning = declare_planning(self)
        self.mission = Mission(
            MissionConfig(
                loss_timeout=require(self, 'mission.loss_timeout'),
                recovery_observations=require(self, 'mission.recovery_observations'),
                max_observation_gap=require(self, 'mission.max_observation_gap'),
                startup_timeout=require(self, 'mission.startup_timeout'),
                run_timeout=require(self, 'mission.run_timeout'),
                success_distance=require(self, 'mission.success_distance'),
                success_speed=require(self, 'mission.success_speed'),
                success_duration=require(self, 'mission.success_duration'),
                braking_distance=require(self, 'path.braking_distance')),
            PathFollower(
                lookahead=require(self, 'path.lookahead'),
                corner_lookahead=require(self, 'path.corner_lookahead'),
                corner_angle=require(self, 'path.corner_angle'),
                search_window=require(self, 'path.search_window')),
            TiltController(
                Gains(kp=require(self, 'gains.kp'), kd=require(self, 'gains.kd'),
                      ki=require(self, 'gains.ki'),
                      integral_limit=require(self, 'gains.integral_limit')),
                self.dimensions.max_tilt),
            SlewLimiter(require(self, 'command.max_rate')))
        self.published_status = None

        self.roll_publisher = self.create_publisher(Float64, '/maze/roll_cmd', 1)
        self.pitch_publisher = self.create_publisher(Float64, '/maze/pitch_cmd', 1)
        self.status_publisher = self.create_publisher(String, '/maze/status', LATCHED)
        self.target_publisher = self.create_publisher(PointStamped, '/maze/debug/target', 1)
        self.create_subscription(OccupancyGrid, '/maze/map', self.on_map, LATCHED)
        self.create_subscription(PointStamped, '/maze/goal', self.on_goal, LATCHED)
        self.create_subscription(Path, '/maze/path', self.on_path, LATCHED)
        self.create_subscription(Odometry, '/maze/ball', self.on_ball, FRESH)
        self.create_subscription(Header, '/maze/ball_missed', self.on_miss, FRESH)
        self.jump_handle = on_time_reset(self, self.reset)
        # Chronomètre en temps simulé : il s'arrête avec la simulation en pause,
        # mais continue si seules les images s'arrêtent.
        self.create_timer(1.0 / require(self, 'rate'), self.tick)

    def reset(self):
        self.get_logger().info('Retour en arrière du temps : mission réinitialisée')
        self.mission.reset()
        self.publish_status()

    def on_map(self, message):
        planner = planner_from_message(message, self.dimensions, self.planning)
        self.mission.set_map(planner.visible)

    def on_goal(self, message):
        self.mission.set_goal((message.point.x, message.point.y))

    def on_path(self, message):
        points = [(p.pose.position.x, p.pose.position.y) for p in message.poses]
        self.mission.set_path(to_seconds(message.header.stamp), points)

    def on_ball(self, message):
        stamp = to_seconds(message.header.stamp)
        # Une mesure « du futur » date d'avant un redémarrage de la simulation.
        if stamp > now_seconds(self) + 0.5:
            return
        position, velocity = message.pose.pose.position, message.twist.twist.linear
        self.mission.observe(stamp, (position.x, position.y), (velocity.x, velocity.y))

    def on_miss(self, message):
        stamp = to_seconds(message.stamp)
        if stamp <= now_seconds(self) + 0.5:
            self.mission.miss(stamp)

    def tick(self):
        now = now_seconds(self)
        if now <= 0.0:      # horloge simulée pas encore reçue
            return
        roll, pitch = self.mission.tick(now)
        self.roll_publisher.publish(Float64(data=float(roll)))
        self.pitch_publisher.publish(Float64(data=float(pitch)))
        self.publish_status()
        if self.mission.target is not None:
            message = PointStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = FRAME
            message.point.x, message.point.y = (float(v) for v in self.mission.target)
            self.target_publisher.publish(message)

    def publish_status(self):
        status = self.mission.state.value
        if self.mission.cause:
            status += ': ' + self.mission.cause
        if status != self.published_status:
            self.published_status = status
            self.status_publisher.publish(String(data=status))
            self.get_logger().info(f'État {status} à t={now_seconds(self):.2f} s')


def main():
    run_node(ControllerNode)


if __name__ == '__main__':
    main()
