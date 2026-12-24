import numpy as np
import pytest
from orchestrator.dafusion_preview import depth_mm, overlay_instances


def test_depth_units_and_invalid_zed_samples():
    samples = np.array([[1.25, np.nan, np.inf, -1, 0]], dtype=np.float32)
    expected = [[1250, 0, 0, 0, 0]]
    np.testing.assert_array_equal(depth_mm(samples, '32FC1'), expected)
    np.testing.assert_array_equal(depth_mm(np.array(expected, dtype=np.uint16), '16UC1'), expected)
    with pytest.raises(ValueError):
        depth_mm(samples, 'rgb8')


def test_overlay_filters_low_confidence_and_preserves_source():
    image = np.zeros((100, 120, 3), dtype=np.uint8)
    masks = np.zeros((2, 100, 120), dtype=bool)
    masks[0, 10:40, 10:40] = True
    masks[1, 60:90, 60:90] = True
    overlay, count = overlay_instances(image, masks, [0.9, 0.1])
    assert count == 1
    assert overlay[20, 20].any()
    assert not overlay[70, 70].any()
    assert not image.any()
