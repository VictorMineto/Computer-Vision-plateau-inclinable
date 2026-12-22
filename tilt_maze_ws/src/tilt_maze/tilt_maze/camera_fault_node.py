"""Relais d'images qui simule des coupures de la caméra, pour les essais."""

from rclpy.node import Node
from sensor_msgs.msg import Image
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
        self.publisher = self.create_publisher(Image, '/camera/image_faulty', LATEST)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, LATEST)

    def on_image(self, message):
        stamp = to_seconds(message.header.stamp)
        if any(start <= stamp < end for start, end in self.outages):
            self.get_logger().warning(f'Image retenue à t={stamp:.2f} s',
                                      throttle_duration_sec=0.3)
            return
        self.publisher.publish(message)


def main():
    run_node(CameraFaultNode)


if __name__ == '__main__':
    main()
