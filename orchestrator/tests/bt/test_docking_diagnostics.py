from types import SimpleNamespace as S
import json
import numpy as np
import pytest
from orchestrator.bt.docking.vision import MarkerDetector
from orchestrator.bt.docking.diagnostics import DockDiagnostics, feedback_problem
from orchestrator.bt.docking.core import DockConfig


def test_feedback_failure_identifies_missing_camera_without_blame_on_healthy_motion_sensors():
    assert feedback_problem(None, None, object(), object(), [11929.5, .021, .001]) == (
        'image: never received; CameraInfo: never received')


def test_feedback_failure_distinguishes_stale_data_from_missing_data():
    assert feedback_problem(object(), object(), object(), None, [1.25, .02, 9999]) == (
        'image: last received 1.250s ago (limit 0.500s); odometry: never received')
    assert feedback_problem(object(), object(), object(), object(), [.1, .02, .01]) == ''


def test_detection_failure_categories():
    detector=MarkerDetector(11,.18)
    detector.detector=S(detectMarkers=lambda image: ([],None,[]))
    image=np.zeros((240,320),np.uint8);k=[300,0,160,0,300,120,0,0,1]
    assert detector.detect(image,k,[0]*5) is None
    assert detector.diagnostics['reason']=='no_markers_detected'
    corner=np.array([[[100,100],[110,100],[110,110],[100,110]]],dtype=float)
    detector.detector=S(detectMarkers=lambda image: ([corner],np.array([[10]]),[]))
    assert detector.detect(image,k,[0]*5) is None
    assert detector.diagnostics['reason']=='target_id_absent'
    assert detector.diagnostics['detected_ids']==[10]
    detector.detector=S(detectMarkers=lambda image: ([corner],np.array([[11]]),[]))
    assert detector.detect(image,k,[0]*5) is None
    assert detector.diagnostics['reason']=='target_too_small'
    assert detector.diagnostics['min_edge_px']==10


def test_history_is_bounded_and_artifacts_keep_frame_metadata(tmp_path):
    diagnostics=DockDiagnostics(11,DockConfig(),'raw',tmp_path)
    image=np.zeros((24,32),np.uint8)
    for i in range(180):
        diagnostics.last_frame=0
        diagnostics.record({'image_stamp_s':i,'detection':{'reason':'target_too_small','min_edge_px':10}},image,image)
    assert len(diagnostics.events)==160
    assert len(diagnostics.frames)==32
    folder=tmp_path/'failure'
    diagnostics.write(folder,'Marker 11 too small',list(diagnostics.events),list(diagnostics.frames))
    report=json.loads((folder/'report.json').read_text())
    assert report['frames'][-1]['image_stamp_s']==179
    assert report['failure']=='Marker 11 too small'
    assert (folder/report['frames'][-1]['rectified_image']).exists()
    assert (folder/report['frames'][-1]['raw_image']).exists()
    assert (folder/report['frames'][-1]['overlay_image']).exists()


def test_feedback_timeline_survives_interrupted_image_write(tmp_path, monkeypatch):
    diagnostics = DockDiagnostics(12, DockConfig(), 'raw', tmp_path)
    diagnostics.record({'feedback_error': 'TF delayed'}, np.zeros((4, 4), np.uint8))
    monkeypatch.setattr('orchestrator.bt.docking.diagnostics.cv2.imwrite', lambda *args: False)
    folder = tmp_path/'failed'
    with pytest.raises(OSError):
        diagnostics.write(folder, 'feedback lost', list(diagnostics.events), list(diagnostics.frames))
    report = json.loads((folder/'report.json').read_text())
    assert report['events'][0]['feedback_error'] == 'TF delayed'
    assert report['frames'] == []


def test_dock_output_is_bounded_and_copied_off_control_thread(tmp_path, monkeypatch):
    import threading
    from copy import deepcopy
    from unittest.mock import Mock

    diagnostics = DockDiagnostics(11, DockConfig(), 'raw', tmp_path)
    entered, release = threading.Event(), threading.Event()
    copy_threads = []

    def copy_event(event):
        copy_threads.append(threading.current_thread())
        return deepcopy(event)

    def preview(*args):
        entered.set()
        release.wait(timeout=2.)

    monkeypatch.setattr('orchestrator.bt.docking.diagnostics.deepcopy', copy_event)
    image = np.zeros((24, 32), np.uint8)
    logger = Mock()
    diagnostics.start(preview, logger)
    try:
        diagnostics.record({'detection': {'target_corners': []}, 'command': [], 'error': []},
                           image, image)
        assert entered.wait(timeout=1.)
        for index in range(100):
            diagnostics.record({'index': index})
        assert len(diagnostics.pending) == diagnostics.pending.maxlen
    finally:
        release.set()
        diagnostics.close()
    logger.warning.assert_not_called()
    assert not diagnostics.worker.is_alive()
    assert all(thread is diagnostics.worker for thread in copy_threads)
    assert diagnostics.events[-1]['index'] == 99
    assert not np.shares_memory(diagnostics.frames[0][1], image)
