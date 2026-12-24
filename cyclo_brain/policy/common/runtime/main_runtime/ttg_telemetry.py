"""Latest inferred TTG; repeated publication never refreshes prediction age."""
import json
import math
import threading
import time


class TtgTelemetry:
    def __init__(self):
        self._lock = threading.Lock()
        self.updated = threading.Event()
        self._sample = None
        self._generation = 0
        self._model_path = ''
        self._fps = 0.

    def configure(self, model_path='', fps=0):
        with self._lock:
            self._generation += 1
            self._sample = None
            self._model_path = str(model_path)
            self._fps = float(fps or 0)
            self.updated.set()
            return self._generation

    def generation(self):
        with self._lock:
            return self._generation

    def record(self, response, instruction, generation):
        sample = None
        try:
            timing = json.loads(response.timing_json or '{}')
            value = timing.get('time_to_goal')
            while isinstance(value, list) and len(value) == 1:
                value = value[0]
            if (response.success and timing.get('time_to_goal_unit') == 'frames'
                    and isinstance(value, (int, float)) and not isinstance(value, bool)
                    and math.isfinite(value) and value >= 0):
                sample = {'frames': float(value), 'instruction': instruction,
                          'timestamp': time.time()}
        except (ValueError, TypeError, AttributeError):
            pass
        with self._lock:
            if generation == self._generation:
                if sample is not None or self._sample is not None:
                    self.updated.set()
                self._sample = sample

    def snapshot(self):
        with self._lock:
            result = {'available': self._sample is not None, 'model_path': self._model_path}
            if self._sample:
                result.update(self._sample)
                if math.isfinite(self._fps) and self._fps > 0:
                    result['seconds'] = self._sample['frames'] / self._fps
                    result['dataset_fps'] = self._fps
            return result
