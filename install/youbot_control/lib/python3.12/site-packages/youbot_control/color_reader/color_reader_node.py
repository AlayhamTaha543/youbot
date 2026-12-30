import rclpy
import cv2
import numpy as np

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
import json
from .position_mapper import PositionMapper
from .color_detector import ColorDetector
from .color_converter import ColorConverter
from .sequence_validator import SequenceValidator


class ColorReaderNode(Node):

    def __init__(self):
        super().__init__('color_reader_node')
        self.sequence_publisher = self.create_publisher(
            String,
            '/robot1/color_sequence',
            10
        )

        self.mapper = PositionMapper()
        self.detector = ColorDetector()
        self.converter = ColorConverter()
        self.validator = SequenceValidator()

        self.last_published = None

        self.subscription = self.create_subscription(
            Image,
            '/robot1/robot1/color_camera/image_color',
            self.image_callback,
            10
        )

        self.get_logger().info('Color Reader Node started.')

    def image_callback(self, msg):

        try:
            if msg.encoding != 'bgra8':
                raise ValueError(f'Unsupported encoding: {msg.encoding}')

            raw = np.frombuffer(msg.data, dtype=np.uint8)

            image = raw.reshape(
                msg.height,
                msg.step
            )[:, :msg.width * 4].reshape(
                msg.height,
                msg.width,
                4
            )

            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

            regions = self.mapper.extract_rois(image)

            results = self.detector.detect_all(regions)

            unread = {
                tile: result['rgb']
                for tile, result in results.items()
                if result['color'] is None
            }

            if unread:
                self.get_logger().warning(
                    f'Waiting: unreadable tiles (RGB) {unread}',
                    throttle_duration_sec=2.0
                )
                return

            sequence = self.converter.convert(results)

            if not self.validator.validate(sequence):
                self.get_logger().warning('Invalid color sequence.')
                return

            message = String()
            message.data = json.dumps(sequence)

            self.sequence_publisher.publish(message)

            if message.data != self.last_published:
                self.get_logger().info(
                    f'Published validated sequence: {message.data}'
                )
                self.last_published = message.data

        except Exception as error:
            self.get_logger().error(
                f'Processing failed: {error}',
                throttle_duration_sec=2.0
            )


def main(args=None):

    rclpy.init(args=args)

    node = ColorReaderNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()