"""Colorized, display-only ZED depth preview for the browser camera panel."""

import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def colorize_depth(depth, encoding, minimum=0.1, maximum=3.0):
    """Map metric depth to TURBO colors; invalid measurements remain black."""
    if encoding not in ('32FC1', '16UC1'):
        raise ValueError(f'Unsupported depth encoding: {encoding}')
    values = np.asarray(depth, dtype=np.float32)
    if encoding == '16UC1':
        values = values * 0.001
    valid = np.isfinite(values) & (values > 0)
    scaled = np.zeros(values.shape, dtype=np.float32)
    scaled[valid] = 1 - np.clip((values[valid] - minimum) / (maximum - minimum), 0, 1)
    colored = cv2.applyColorMap((scaled * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    colored[~valid] = 0
    return colored


class DepthPreview(Node):
    def __init__(self):
        super().__init__('head_depth_preview')
        defaults = {
            'input_topic': '/zed/zed_node/depth/depth_registered',
            'output_topic': '/preview/head_depth/image/compressed',
            'min_depth_m': 0.1, 'max_depth_m': 3.0,
            'publish_rate_hz': 10.0, 'stale_timeout_sec': 1.0,
            'jpeg_quality': 75,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        def value(name):
            return self.get_parameter(name).value

        self.minimum = float(value('min_depth_m'))
        self.maximum = float(value('max_depth_m'))
        rate = float(value('publish_rate_hz'))
        self.stale_timeout = float(value('stale_timeout_sec'))
        self.quality = int(value('jpeg_quality'))
        if not (all(math.isfinite(v) for v in
                    (self.minimum, self.maximum, rate, self.stale_timeout)) and
                0 <= self.minimum < self.maximum and rate > 0 and
                self.stale_timeout > 0 and 1 <= self.quality <= 100):
            raise ValueError('Invalid depth preview range, rate, timeout or JPEG quality')
        self.bridge = CvBridge()
        self.latest = None
        self.received_at = -math.inf
        # Reliable JPEG output matches web_video_server's ros_compressed subscriber.
        self.publisher = self.create_publisher(CompressedImage, value('output_topic'), 1)
        self.subscription = self.create_subscription(
            Image, value('input_topic'), self.receive, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / rate, self.publish_preview)

    def receive(self, message):
        self.latest = message
        self.received_at = time.monotonic()

    def publish_preview(self):
        if self.publisher.get_subscription_count() == 0:
            return
        fresh = self.latest is not None and time.monotonic() - self.received_at <= self.stale_timeout
        try:
            if fresh:
                image = self.bridge.imgmsg_to_cv2(self.latest, desired_encoding='passthrough')
                colored = colorize_depth(image, self.latest.encoding, self.minimum, self.maximum)
                frame = cv2.resize(colored, (640, 360), interpolation=cv2.INTER_NEAREST)
            else:
                frame = np.zeros((360, 640, 3), dtype=np.uint8)
                cv2.putText(frame, 'Waiting for head depth frames', (30, 180),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 1, cv2.LINE_AA)
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                raise ValueError('Depth preview JPEG encoding failed')
            message = CompressedImage()
            if fresh:
                message.header = self.latest.header
            else:
                message.header.stamp = self.get_clock().now().to_msg()
            message.format = 'jpeg'
            message.data = encoded.tobytes()
            self.publisher.publish(message)
        except (ValueError, CvBridgeError, cv2.error, RuntimeError) as exc:
            self.get_logger().error(f'Depth preview: {exc}', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = DepthPreview()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
