"""Live, calibrated RGB-D instance masks from the official teamROBI DA-Fusion model."""
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


def depth_mm(depth, encoding):
    if encoding not in ('32FC1', '16UC1'):
        raise ValueError(f'Unsupported depth encoding: {encoding}')
    values = np.asarray(depth, dtype=np.float32)
    if encoding == '32FC1':
        values = values * 1000.0
    return np.where(np.isfinite(values) & (values > 0), values, 0).astype(np.float32)


def overlay_instances(image, masks, scores, threshold=0.5):
    frame = image.copy()
    count = 0
    for mask, score in zip(masks, scores):
        if float(score) < threshold:
            continue
        mask = np.asarray(mask, dtype=bool)
        if not mask.any():
            continue
        count += 1
        hue = np.uint8([[[(count * 47) % 180, 210, 255]]])
        color = cv2.cvtColor(hue, cv2.COLOR_HSV2BGR)[0, 0]
        frame[mask] = (frame[mask] * 0.5 + color * 0.5).astype(np.uint8)
        contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(frame, contours, -1, tuple(int(c) for c in color), 2)
        y, x = np.argwhere(mask).mean(axis=0).astype(int)
        cv2.putText(frame, f'{count}: {float(score):.2f}', (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return frame, count


class DAFusionPreview(Node):
    def __init__(self):
        super().__init__('dafusion_preview')
        self.bridge = CvBridge()
        self.latest = None
        self.camera = None
        self.predictor = None
        self.next_load = 0
        self.error = 'Waiting for trained DA-Fusion checkpoint'
        self.repo = Path(os.environ.get('DAFUSION_REPO', '/workspace/DA-Fusion'))
        self.weights = Path(os.environ.get('DAFUSION_WEIGHTS', '/workspace/model/dafusion/model_final.pth'))
        self.config = os.environ.get('DAFUSION_CONFIG', str(self.repo / 'dafusion/configs/dafusion_rgbd_uoais_stage2.yaml'))
        self.publisher = self.create_publisher(CompressedImage, '/preview/dafusion/image/compressed', 1)
        self.rgb = Subscriber(self, Image, '/zed/zed_node/rgb/image_rect_color', qos_profile=qos_profile_sensor_data)
        self.depth = Subscriber(self, Image, '/zed/zed_node/depth/depth_registered', qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], queue_size=3, slop=0.08)
        self.sync.registerCallback(self.receive)
        self.info = self.create_subscription(CameraInfo, '/zed/zed_node/rgb/camera_info',
                                             self.receive_info, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0, self.publish_preview)

    def receive(self, rgb, depth):
        self.latest = (rgb, depth, time.monotonic())

    def receive_info(self, message):
        self.camera = message

    def load_model(self):
        if not self.weights.is_file():
            initialization = self.repo / 'data/checkpoints/mask2former/dafusion_swinL_dualinit.pkl'
            self.error = ('COCO init ready; DA-Fusion training required' if initialization.is_file()
                          else 'Trained DA-Fusion checkpoint required')
            return
        # Imports remain lazy so missing weights/dependencies are visible in the Record tab.
        import torch
        from detectron2.config import get_cfg
        from detectron2.projects.deeplab import add_deeplab_config
        from dafusion.config import add_dafusion_config
        from dafusion.engine.predictor import DAFusionPredictor
        cfg = get_cfg()
        add_deeplab_config(cfg)
        add_dafusion_config(cfg)
        cfg.merge_from_file(self.config)
        cfg.MODEL.WEIGHTS = str(self.weights)
        cfg.MODEL.DEVICE = 'cuda' if torch.cuda.is_available() else 'cpu'
        cfg.MODEL.MASK_FORMER.TEST.INSTANCE_ON = True
        cfg.MODEL.MASK_FORMER.TEST.SEMANTIC_ON = False
        cfg.freeze()
        self.predictor = DAFusionPredictor(cfg)

    def publish_preview(self):
        if self.publisher.get_subscription_count() == 0:
            return
        frame = np.zeros((360, 640, 3), dtype=np.uint8)
        header = None
        try:
            if self.predictor is None and time.monotonic() >= self.next_load:
                self.next_load = time.monotonic() + 15
                self.load_model()
            if self.predictor is None:
                label = self.error
            elif self.latest is None or time.monotonic() - self.latest[2] > 2:
                label = 'Waiting for synchronized RGB-D frames'
            elif self.camera is None:
                label = 'Waiting for camera calibration'
            else:
                rgb_msg, depth_msg, _ = self.latest
                header = rgb_msg.header
                rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
                raw = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
                if rgb.shape[:2] != raw.shape[:2]:
                    raise ValueError('Aligned RGB and depth dimensions differ')
                h, w = rgb.shape[:2]
                size = (640, max(32, round(h * 640 / w)))
                rgb = cv2.resize(rgb, size)
                depth = cv2.resize(depth_mm(raw, depth_msg.encoding), size, interpolation=cv2.INTER_NEAREST)
                if not np.any(depth > 0):
                    raise ValueError('No valid depth measurements')
                k = self.camera.k
                sx, sy = size[0] / self.camera.width, size[1] / self.camera.height
                self.predictor.intrinsics = (k[0] * sx, k[4] * sy, k[2] * sx, k[5] * sy)
                model_rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB) if self.predictor.cfg.INPUT.FORMAT == 'RGB' else rgb
                start = time.monotonic()
                instances = self.predictor(model_rgb, depth)
                frame, count = overlay_instances(rgb, instances.pred_masks.numpy(), instances.scores.numpy())
                label = f'DA-Fusion: {count} instances / {time.monotonic() - start:.1f}s'
            cv2.putText(frame, label[:75], (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1, cv2.LINE_AA)
        except Exception as exc:
            self.error = f'DA-Fusion unavailable: {str(exc)[:100]}'
            self.get_logger().error(self.error, throttle_duration_sec=15)
            cv2.putText(frame, self.error[:75], (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (100, 180, 255), 1, cv2.LINE_AA)
        ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            message = CompressedImage()
            if header is not None:
                message.header = header
            else:
                message.header.stamp = self.get_clock().now().to_msg()
            message.format = 'jpeg'
            message.data = encoded.tobytes()
            self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = DAFusionPreview()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
