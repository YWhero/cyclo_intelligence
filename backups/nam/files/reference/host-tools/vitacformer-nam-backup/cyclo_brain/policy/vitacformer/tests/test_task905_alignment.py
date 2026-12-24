import numpy as np
import pytest
from vitacformer_engine.sensor_client import align_raw_observation
from vitacformer_engine.constants import CAMERA_NAME

def histories():
    times = np.arange(1000, 1101) / 100
    result = {'state': [(t, np.full(54, t, np.float32)) for t in times],
              'left_hand_pressure': [(t, np.full(45, t, np.float32)) for t in times],
              'right_hand_pressure': [(t+.002, np.full(45, t+.002, np.float32)) for t in times]}
    result[CAMERA_NAME] = [(10.9, np.zeros((720,1280,3),np.uint8)),(11.01,np.ones((720,1280,3),np.uint8))]
    return result

def test_shared_time_and_no_future_samples():
    state,raw,image,t=align_raw_observation(histories(),11.02)
    assert t==11
    assert state.shape==(6,54) and raw.shape==(18,90)
    assert not image.any()  # excludes 11.01 camera frame
    assert np.all(state[:,0] <= t-np.arange(5,-1,-1)/10+1e-6)
    assert np.all(raw[:,0] <= t-np.arange(17,-1,-1)/30+1e-6)
    assert np.all(raw[:,45] <= t-np.arange(17,-1,-1)/30+1e-6)

def test_wrong_camera_size_is_rejected():
    h=histories();h[CAMERA_NAME]=[(10.9,np.zeros((376,672,3),np.uint8))]
    with pytest.raises(RuntimeError,match='1280x720'):align_raw_observation(h,11.02)

def test_stale_sensor_rejected():
    with pytest.raises(RuntimeError,match='stale'):align_raw_observation(histories(),12)
