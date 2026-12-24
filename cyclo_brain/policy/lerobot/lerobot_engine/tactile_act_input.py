"""Named 45-taxel right-hand input for the Task 1059 TactileACT contract."""
from threading import Event
import time

import numpy as np
from robot_client import RobotClient
import catd_stream


class TactileActInput(RobotClient):
    policy_groups = ['arm_left', 'arm_right', 'hand_left', 'hand_right']

    def __init__(self, robot_type, config):
        if (robot_type != 'ffw_sh5_rev1'
                or tuple(config.input_features['observation.state'].shape) != (54,)
                or tuple(config.output_features['action'].shape) != (54,)
                or tuple(config.input_features['observation.tactile.right'].shape) != (45,)):
            raise ValueError('Unsupported SH5 TactileACT observation/action contract')
        self.calibration = []
        self.calibrated = Event()
        self.baseline = None
        super().__init__(robot_type, tactile_names=['right_hand_pressure'])

    def _update_sensor(self, name, msg):
        super()._update_sensor(name, msg)
        if name != 'right_hand_pressure' or self.calibrated.is_set():
            return
        with self._lock:
            if catd_stream.ENABLED.is_file():
                self.calibration.clear()
                return
            if name not in self._sensors:
                return
            try:
                frame = self._parse_hand_pressures(msg, 'r')
            except (AttributeError, KeyError, TypeError, ValueError):
                return
            if len(self.calibration) < 20:
                self.calibration.append(frame)
                if len(self.calibration) == 20:
                    self.baseline = np.mean(self.calibration, axis=0)
                    self.calibrated.set()

    def policy_pressure(self):
        corrected = catd_stream.read()
        if corrected is not None:
            return corrected[0][0]
        if not self.calibrated.is_set():
            # An ON-started policy first collects raw calibration frames when
            # switched OFF. Allow the sensor callback to complete that window.
            self.calibrated.wait(timeout=1)
            corrected = catd_stream.read()
            if corrected is not None:
                return corrected[0][0]
        with self._lock:
            raw = self._sensors.get('right_hand_pressure', {}).get('pressures')
            age = time.monotonic() - self._sensor_received_monotonic.get('right_hand_pressure', 0)
            if raw is None or not 0 <= age <= .150 or self.baseline is None:
                raise RuntimeError('Waiting for 20 raw right-hand tactile calibration frames')
            return np.maximum(raw - self.baseline, 0)
