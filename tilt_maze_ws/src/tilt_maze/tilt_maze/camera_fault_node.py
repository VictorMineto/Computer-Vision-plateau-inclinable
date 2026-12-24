"""Relais d'images qui simule les défauts d'une vraie caméra, pour les essais."""

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from tilt_maze.disturbance import DisturbanceConfig, ImageDisturbance
from tilt_maze.ros_utils import LATEST, require, run_node, to_seconds


def parse_outages(text):
    """'8.0:0.5,20:1' -> [(8.0, 8.5), (20.0, 21.0)], en secondes simulées."""
    outages = []
    for item in filter(None, text.split(',')):
        start, duration = (float(value) for value in item.split(':'))
        outages.append((start, start + duration))
    return outages


class CameraFaultNode(Node):

    def __init__(self):
        super().__init__('camera_fault_node')
        self.outages = parse_outages(require(self, 'outages'))
        self.disturbance = None
        if require(self, 'disturb'):
            config = DisturbanceConfig(**{
                name: require(self, f'disturbance.{name}')
                for name in DisturbanceConfig.__dataclass_fields__})
            self.disturbance = ImageDisturbance(config, require(self, 'seed'))
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/camera/image_faulty', LATEST)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, LATEST)

    def on_image(self, message):
        stamp = to_seconds(message.header.stamp)
        if any(start <= stamp < end for start, end in self.outages):
            self.get_logger().warning(f'Image retenue à t={stamp:.2f} s',
                                      throttle_duration_sec=0.3)
            return
        if self.disturbance is not None:
            image = self.disturbance.apply(self.bridge.imgmsg_to_cv2(message), stamp)
            output = self.bridge.cv2_to_imgmsg(image, message.encoding)
            output.header = message.header
            message = output
        self.publisher.publish(message)


def main():
    run_node(CameraFaultNode)


if __name__ == '__main__':
    main()
