"""Nœud de vision : image -> carte, cible, position et vitesse de la bille."""

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tilt_maze.geometry import Grid, rectify
from tilt_maze.perception import (
    ColorRange, detect_ball, detect_markers, MapBuilder, PoseEstimator)
from tilt_maze.ros_utils import (
    camera_from_info, declare_dimensions, FRAME, LATCHED, LATEST, on_time_reset,
    require, run_node, to_seconds)
from tilt_maze.tracking import BallTracker


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        self.dimensions = declare_dimensions(self)
        self.colors = {
            name: ColorRange(tuple(require(self, f'colors.{name}.low')),
                             tuple(require(self, f'colors.{name}.high')))
            for name in ('wall', 'goal', 'ball', 'marker')}
        self.min_marker_area = require(self, 'pose.min_marker_area')
        self.estimator = PoseEstimator(
            self.dimensions,
            require(self, 'pose.max_reprojection_error'),
            require(self, 'pose.max_center_jump'),
            require(self, 'pose.max_tilt_jump'))
        self.map_builder = MapBuilder(
            self.dimensions, require(self, 'map.resolution'),
            require(self, 'map.frames'))
        self.map_max_tilt = require(self, 'map.max_tilt')
        self.radius_tolerance = require(self, 'ball.radius_tolerance')
        self.min_fill = require(self, 'ball.min_fill')
        self.tracker = BallTracker(
            require(self, 'filter.acceleration_noise'),
            require(self, 'filter.measurement_noise'),
            require(self, 'ball.gate'),
            require(self, 'ball.reset_after'))
        self.view_grid = Grid(self.dimensions.width, self.dimensions.height,
                              require(self, 'rectified.resolution'))
        self.decimation = require(self, 'rectified.decimation')

        self.bridge = CvBridge()
        self.camera = None
        self.map_ready = False
        self.image_count = 0

        self.ball_publisher = self.create_publisher(Odometry, '/maze/ball', 10)
        # Date de chaque image traitée sans mesure valide de la bille.
        self.miss_publisher = self.create_publisher(Header, '/maze/ball_missed', 10)
        self.map_publisher = self.create_publisher(OccupancyGrid, '/maze/map', LATCHED)
        self.goal_publisher = self.create_publisher(PointStamped, '/maze/goal', LATCHED)
        self.view_publisher = self.create_publisher(Image, '/maze/debug/rectified', LATEST)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, LATEST)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, LATEST)
        self.jump_handle = on_time_reset(self, self.reset)

    def reset(self):
        self.get_logger().info('Retour en arrière du temps : vision réinitialisée')
        self.estimator.reset()
        self.map_builder.reset()
        self.tracker.reset()
        self.map_ready = False

    def on_info(self, message):
        self.camera = camera_from_info(message)

    def on_image(self, message):
        if self.camera is None:
            return
        stamp = to_seconds(message.header.stamp)
        image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        markers = detect_markers(self.colors['marker'].mask(hsv), self.min_marker_area)
        pose = self.estimator.estimate(markers, self.camera)
        if pose is None:
            self.get_logger().warning(f'Pose rejetée : {self.estimator.reason}',
                                      throttle_duration_sec=1.0)
            self.miss_publisher.publish(message.header)
            return
        if not self.map_ready and pose.tilt <= self.map_max_tilt:
            self.build_map(hsv, pose, message.header.stamp)
        self.track_ball(hsv, pose, stamp, message.header.stamp)
        self.image_count += 1
        if (self.image_count % self.decimation == 0
                and self.view_publisher.get_subscription_count() > 0):
            view = rectify(image, self.dimensions.ball_radius, pose, self.camera, self.view_grid)
            output = self.bridge.cv2_to_imgmsg(view, 'bgr8')
            output.header.stamp = message.header.stamp
            output.header.frame_id = FRAME
            self.view_publisher.publish(output)

    def build_map(self, hsv, pose, stamp):
        ready = self.map_builder.add(self.colors['wall'].mask(hsv), self.colors['goal'].mask(hsv),
                                     pose, self.camera)
        if not ready:
            return
        self.map_ready = True
        grid = self.map_builder.grid
        message = OccupancyGrid()
        message.header.stamp = stamp
        message.header.frame_id = FRAME
        message.info.map_load_time = stamp
        message.info.resolution = grid.resolution
        message.info.width, message.info.height = grid.columns, grid.rows
        message.info.origin.position.x = -grid.width / 2
        message.info.origin.position.y = -grid.height / 2
        message.info.origin.orientation.w = 1.0
        message.data = self.map_builder.occupancy().ravel().tolist()
        self.map_publisher.publish(message)

        goal = PointStamped()
        goal.header = message.header
        goal.point.x, goal.point.y = (float(value) for value in self.map_builder.goal())
        self.goal_publisher.publish(goal)
        self.get_logger().info(
            f'Carte construite, cible vue en ({goal.point.x:+.3f}, {goal.point.y:+.3f}) m')

    def track_ball(self, hsv, pose, stamp, ros_stamp):
        position = detect_ball(
            self.colors['ball'].mask(hsv), pose, self.camera, self.dimensions,
            self.radius_tolerance, self.min_fill, self.tracker.predict_position(stamp))
        # Seule une mesure acceptée est publiée, jamais une simple prédiction.
        if position is None or not self.tracker.update(stamp, position):
            self.miss_publisher.publish(Header(stamp=ros_stamp, frame_id=FRAME))
            return
        message = Odometry()
        message.header.stamp = ros_stamp
        message.header.frame_id = FRAME
        message.child_frame_id = FRAME
        message.pose.pose.position.x, message.pose.pose.position.y = (
            float(value) for value in self.tracker.position)
        message.pose.pose.position.z = self.dimensions.ball_radius
        message.pose.pose.orientation.w = 1.0
        message.twist.twist.linear.x, message.twist.twist.linear.y = (
            float(value) for value in self.tracker.velocity)
        variances = self.tracker.covariance.diagonal()
        for k in (0, 1):
            message.pose.covariance[7 * k] = float(variances[k])
            message.twist.covariance[7 * k] = float(variances[k + 2])
        self.ball_publisher.publish(message)


def main():
    run_node(VisionNode)


if __name__ == '__main__':
    main()
