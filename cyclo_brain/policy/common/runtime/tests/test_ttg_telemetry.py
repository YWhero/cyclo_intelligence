import json
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main_runtime.ttg_telemetry import TtgTelemetry

class TtgTests(unittest.TestCase):
    def test_frames_convert_using_dataset_fps_and_timestamp_does_not_refresh(self):
        telemetry = TtgTelemetry(); generation = telemetry.configure('/checkpoint', 30)
        with patch('main_runtime.ttg_telemetry.time.time', return_value=123):
            telemetry.record(SimpleNamespace(success=True, timing_json=json.dumps({'time_to_goal': [[90]], 'time_to_goal_unit': 'frames'})), 'pick', generation)
        value = telemetry.snapshot()
        self.assertTrue(value['available']); self.assertEqual(value['seconds'], 3)
        self.assertEqual(value['frames'], 90); self.assertEqual(value['timestamp'], 123)
        self.assertEqual(value, telemetry.snapshot())

    def test_missing_invalid_and_failed_predictions_clear_value(self):
        telemetry = TtgTelemetry(); generation = telemetry.configure('/checkpoint', 30)
        for value, unit, success in [(None, 'frames', True), (-1, 'frames', True), (True, 'frames', True),
                                     ([1, 2], 'frames', True), (2, 'seconds', True), (2, 'frames', False),
                                     (float('nan'), 'frames', True)]:
            telemetry.record(SimpleNamespace(success=success, timing_json=json.dumps({'time_to_goal': value, 'time_to_goal_unit': unit})), 'pick', generation)
            self.assertFalse(telemetry.snapshot()['available'])

    def test_old_model_response_cannot_replace_new_model_telemetry(self):
        telemetry = TtgTelemetry(); old = telemetry.configure('/old', 30)
        telemetry.configure('/new', 15)
        telemetry.record(SimpleNamespace(success=True, timing_json='{"time_to_goal": 50, "time_to_goal_unit": "frames"}'), 'pick', old)
        self.assertEqual(telemetry.snapshot(), {'available': False, 'model_path': '/new'})

    def test_requester_forwards_prediction_and_unload_clears_it(self):
        from main_runtime.inference_requester import InferenceRequester
        from engine_process.protocol import EngineCommandResponse
        class Client:
            def call(self, request, timeout_s):
                return EngineCommandResponse(success=True, seq_id=request.seq_id,
                    timing_json='{"time_to_goal": [[60]], "time_to_goal_unit": "frames"}')
        requester = InferenceRequester(Client())
        requester.load_policy(SimpleNamespace(model_path='/model', inference_hz=30))
        requester.get_action('pick')
        self.assertEqual(requester.ttg.snapshot()['seconds'], 2)
        requester.unload_policy()
        self.assertFalse(requester.ttg.snapshot()['available'])

    def test_wakes_publisher_for_new_predictions_and_loss_of_feedback(self):
        telemetry = TtgTelemetry()
        generation = telemetry.configure('/checkpoint', 30)
        telemetry.updated.clear()
        response = SimpleNamespace(success=True, timing_json='{"time_to_goal":[[8]],"time_to_goal_unit":"frames"}')
        telemetry.record(response, 'pick', generation - 1)
        self.assertFalse(telemetry.updated.is_set())
        telemetry.record(response, 'pick', generation)
        self.assertTrue(telemetry.updated.is_set())
        telemetry.updated.clear()
        response.success = False
        telemetry.record(response, 'pick', generation)
        self.assertTrue(telemetry.updated.is_set())
        self.assertFalse(telemetry.snapshot()['available'])
