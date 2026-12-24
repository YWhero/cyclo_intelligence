from types import SimpleNamespace
from unittest.mock import Mock
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from orchestrator.depth_preview import DepthPreview, colorize_depth


def test_depth_units_invalid_values_and_distance_colors():
    meters = np.array([[0.1, 1.0, 3.0, np.nan, np.inf, 0, -1]], dtype=np.float32)
    result = colorize_depth(meters, '32FC1')
    assert result.shape == (1, 7, 3)
    assert np.all(result[0, 3:] == 0)
    # Both float metres and uint16 millimetres produce the same valid colors.
    millimeters = np.array([[100, 1000, 3000]], dtype=np.uint16)
    assert np.array_equal(result[:, :3], colorize_depth(millimeters, '16UC1'))
    assert not np.array_equal(result[0, 0], result[0, 2])


def preview(frame, age=0, viewers=1):
    return SimpleNamespace(
        latest=frame, received_at=time.monotonic() - age,
        stale_timeout=1, minimum=.1, maximum=3, quality=75,
        bridge=CvBridge(), publisher=Mock(get_subscription_count=lambda: viewers),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Image().header.stamp)),
        get_logger=lambda: Mock(),
    )


def test_preview_is_browser_decodable_jpeg_and_retains_source_timestamp():
    message = CvBridge().cv2_to_imgmsg(np.full((12, 16), .5, dtype=np.float32), '32FC1')
    message.header.stamp.sec = 123
    state = preview(message)
    DepthPreview.publish_preview(state)
    output = state.publisher.publish.call_args.args[0]
    assert output.format == 'jpeg'
    assert output.header.stamp.sec == 123
    decoded = cv2.imdecode(np.frombuffer(output.data, np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (360, 640, 3)


def test_stale_or_missing_depth_replaces_image_and_idle_preview_skips_encoding():
    message = CvBridge().cv2_to_imgmsg(np.ones((12, 16), dtype=np.float32), '32FC1')
    for frame in (message, None):
        state = preview(frame, age=2)
        DepthPreview.publish_preview(state)
        output = state.publisher.publish.call_args.args[0]
        decoded = cv2.imdecode(np.frombuffer(output.data, np.uint8), cv2.IMREAD_COLOR)
        assert decoded[0, 0].max() == 0
        assert decoded.max() > 0  # Waiting message, rather than a frozen depth frame.
    state = preview(message, viewers=0)
    state.bridge = Mock()
    DepthPreview.publish_preview(state)
    state.bridge.imgmsg_to_cv2.assert_not_called()
    state.publisher.publish.assert_not_called()
