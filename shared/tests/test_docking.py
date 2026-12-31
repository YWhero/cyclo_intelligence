"""Synthetic calibrated inputs. No ROS graph, camera or base needed."""

import json
import math

import cv2
import numpy as np
import pytest

from shared.docking import targets
from shared.docking.control import check_clear, Controller
from shared.docking.geometry import line_candidates, mask_for, rot

AREA = [{'type': 'area', 'xy': [10, 10, 620, 460]}]


def stereo(shift=0):
    rng = np.random.default_rng(115)
    image = cv2.GaussianBlur(rng.integers(0, 256, (480, 820), dtype=np.uint8), (5, 5), 0.85)
    # 1.2 m plane, 6 cm stereo baseline, camera facing base X.
    return dict(
        kind='VisionDock',
        left=image[:, 100 + shift : 740 + shift],
        right=image[:, 124 + shift : 764 + shift],
        baseline=0.06,
        K=np.array([[480.0, 0.0, 320.0], [0.0, 480.0, 240.0], [0.0, 0.0, 1.0]]),
        base_camera=np.array(
            [
                [0.0, 0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, -1.0, 0.0, 1.0],
                [0.0, 0.0, 0.0, 1.0],
            ]
        ),
    )


def scan(x=0.0, y=0.0, yaw=0.0):
    points = np.vstack(
        [np.linspace([1.0, -0.5], [1.0, 0.5], 60), np.linspace([0.7, -2], [-0.5, -2], 60)]
    )
    points = points @ rot(yaw).T + [x, y]
    return dict(kind='LidarDock', points=points, lines=line_candidates(points))


def test_stereo_metric_registration_and_approach():
    target = targets.teach('VisionDock', stereo(), AREA)
    pose, quality = targets.locate(target, stereo(32))
    np.testing.assert_allclose(pose, [0.0, 0.08, 0.0], atol=0.006)
    assert quality['support'] >= 10
    targets.add_approach(target, stereo(32), AREA)
    target['model']['desc'] = np.zeros_like(target['model']['desc']).tolist()
    pose, quality = targets.locate(target, stereo(38))
    assert quality['approach']
    np.testing.assert_allclose(pose, [0.0, 0.095, 0.0], atol=0.008)
    with pytest.raises(ValueError):
        targets.locate(target, stereo(38), allow_approach=False)


def test_line_mask_limits_feature_sampling_to_the_selected_strip():
    image = np.zeros((128, 240), dtype=np.uint8)
    line = {'type': 'line', 'xy': [40, 64, 200, 64]}
    mask = mask_for(image, [line])
    assert np.all(mask[46:83, 120] == 255)
    assert not mask[:46, 120].any() and not mask[83:, 120].any()
    assert not mask[64, 0] and not mask[64, -1]


def test_degenerate_stereo_and_masks():
    for selection in ([], AREA + [dict(type='exclude', xy=[0, 0, 639, 479])]):
        with pytest.raises(ValueError):
            targets.teach('VisionDock', stereo(), selection)
    bad = stereo()
    bad['right'] = bad['left']
    with pytest.raises(ValueError):
        targets.teach('VisionDock', bad, AREA)


def test_two_faces_and_offset():
    target = targets.teach('LidarDock', scan(), [0, 1])
    target['settings']['x_mm'] = 50.0
    pose, _ = targets.locate(target, scan(0.2, -0.06, 0.14))
    np.testing.assert_allclose(
        pose, [0.2 + 0.05 * math.cos(0.14), -0.06 + 0.05 * math.sin(0.14), 0.14], atol=1e-5
    )
    for indices in ([0], [0, 0], [0, 5]):
        with pytest.raises(ValueError):
            targets.teach('LidarDock', scan(), indices)
    ambiguous = scan()
    ambiguous['lines'].append(ambiguous['lines'][0])
    with pytest.raises(ValueError):
        targets.locate(target, ambiguous)


def test_catalog_reads_header_and_supports_original_records(tmp_path, monkeypatch):
    monkeypatch.setenv('CYCLO_DOCKING_DIR', str(tmp_path))
    record = targets.save(targets.teach('LidarDock', scan(), [0, 1]), 'Station')
    key = record['id']
    header = targets.load(key, 'LidarDock', metadata_only=True)
    assert 'model' not in header and header['name'] == 'Station'
    assert targets.load(key, 'LidarDock') == record
    targets.path(key).write_text(json.dumps(record))
    assert targets.load(key, 'LidarDock', metadata_only=True)['name'] == 'Station'


def test_versions_and_sensor_binding(tmp_path, monkeypatch):
    monkeypatch.setenv('CYCLO_DOCKING_DIR', str(tmp_path))
    target = targets.teach('LidarDock', scan(), [0, 1])
    old = targets.save(target, 'Station')
    target['settings']['x_mm'] = 40
    new = targets.save(target, 'Station')
    assert new['id'] != old['id']
    assert targets.load(old['id'], 'LidarDock')['settings']['x_mm'] == 0
    for key in ('../outside', old['id']):
        with pytest.raises(ValueError):
            targets.load(key, 'VisionDock')


@pytest.mark.parametrize(
    'params', [{'speed': 0.05}, {'speed': 0.101}, {'settle_s': 0}, {'yaw_rate': float('nan')}, {'other': 2}]
)
def test_bounds(params):
    with pytest.raises(ValueError):
        targets.settings(params)


def test_motion_confirmation():
    gate = Controller(targets.settings({}))
    err = np.array([0.18, 0.02, 0.21])
    assert not gate.update(err, 1.0, True, False)[0].any()
    cmd, done = gate.update(err, 1.1, True, False)
    assert not done and cmd.tolist() == [0.1, 0, 0]
    with pytest.raises(ValueError):
        gate.update(err, 1.1, False, False)
    gate.reset()
    z = np.zeros(3)
    for i in range(10):
        cmd, done = gate.update(z, 2.0 + i * 0.1, True, False)
        assert not cmd.any()
        if i < 8:
            assert not done
    assert done
    assert not gate.update(z, 3.0, False, False)[1]
    with pytest.raises(ValueError):
        gate.update(z, 3.1, True, True)


def test_stop_guards():
    a = np.linspace(-math.pi, math.pi, 100)
    p = np.array([np.cos(a), np.sin(a)]).T
    cmd = [0.05, 0.0, 0.0]
    check_clear(p, 0.4, cmd)
    for cloud in (p * 0.42, p[:20], np.empty((0, 2))):
        with pytest.raises(ValueError):
            check_clear(cloud, 0.4, cmd)


def test_legacy_limit_is_not_silently_raised(tmp_path, monkeypatch):
    monkeypatch.setenv('CYCLO_DOCKING_DIR', str(tmp_path))
    record = targets.save(targets.teach('LidarDock', scan(), [0, 1]), 'Old')
    record['settings']['speed'] = 0.05
    targets.path(record['id']).write_text(json.dumps(record))
    old = targets.load(record['id'], 'LidarDock')
    assert old['settings']['speed'] == 0.05
    with pytest.raises(ValueError, match='Edit / Copy'):
        Controller(old['settings'])


@pytest.mark.parametrize('initial', [
    [0.18, 0, 0], [0, -0.02, 0], [0.008, 0.008, 0], [-0.14, 0.14, -0.06],
    [0, 0, math.radians(3)], [0, 0, -math.radians(1.1)],
])
def test_sg2_axis_deadband_and_stopped_feedback(initial):
    gate = Controller(targets.settings({}))
    pose = np.asarray(initial, dtype=float)
    for tick in range(100):
        cmd, done = gate.update(pose.copy(), 1 + 0.4 * tick, True, False)
        # AI Worker 255571b rejects sub-threshold components independently.
        effective = np.where(np.abs(cmd) < 0.10, 0, cmd)
        assert np.array_equal(effective, cmd)
        assert np.linalg.norm(cmd) <= 0.10
        if done:
            assert np.linalg.norm(pose[:2]) <= 0.010 and abs(pose[2]) <= math.radians(1)
            return
        if cmd.any():
            assert 0 < gate.duration <= 0.16
            pose -= effective * gate.duration
    pytest.fail('SG2 did not converge')


def test_approach_and_stall():
    gate = Controller(targets.settings({}))
    pose = np.array([0.18, 0.02, 0.0])
    gate.update(pose, 1.0, True, True)
    assert not gate.update(pose, 1.1, False, True)[0].any()
    for i in range(5):
        cmd, _ = gate.update(pose, 1.2 + i * 0.1, True, True)
        assert cmd.tolist() == [0.1, 0, 0]
    with pytest.raises(ValueError, match='No docking progress'):
        gate.update(pose, 1.7, True, True)


def test_reversal_window_requires_a_failed_short_step_in_the_same_direction():
    gate = Controller(targets.settings({}))
    pose = np.array([0, 0, -0.02])
    gate.update(pose, 1.0, True, False)
    gate.update(pose, 1.1, True, False)
    assert gate.duration == pytest.approx(0.13)
    gate.update(pose, 1.5, True, False)
    assert gate.duration == 0.16
    gate.update(pose, 1.9, True, False)
    assert gate.duration == pytest.approx(0.13)
    gate.update(-pose, 2.3, True, False)
    assert gate.duration == pytest.approx(0.13)
