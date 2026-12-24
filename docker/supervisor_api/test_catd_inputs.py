from types import SimpleNamespace as Msg
import unittest

import numpy as np

try:
    from . import catd_inputs as inputs
except ImportError:
    import catd_inputs as inputs


class CatdInputsTest(unittest.TestCase):
    def test_pressure_is_ordered_signed_math(self):
        sensors = [Msg(sensor_name=name, pressure_names=inputs.PRESSURES[::-1],
                       pressure_values=bytes(range(9 * f + 8, 9 * f - 1, -1)))
                   for f, name in enumerate(inputs.SENSORS)]
        msg = Msg(hand_name='right', sensors=sensors[::-1])
        expected = np.arange(45, dtype=np.float32)
        np.testing.assert_array_equal(inputs.pressure(msg) - 200, expected - 200)
        msg.hand_name = 'left'
        with self.assertRaises(ValueError):
            inputs.pressure(msg)
        msg.hand_name = 'right'
        msg.sensors[0] = msg.sensors[1]
        with self.assertRaises(ValueError):
            inputs.pressure(msg)

    def test_named_state_rejects_nonfinite_effort_and_accepts_missing_temperature(self):
        row = Msg(interface_names=['effort', 'position', 'velocity'], values=[-230, 1, 2])
        msg = Msg(joint_names=inputs.JOINTS[::-1], interface_values=[row] * 20)
        q, dq, current, temperature = inputs.state(msg)
        self.assertIsNone(temperature)
        self.assertTrue(np.all(q == 1) and np.all(dq == 2) and np.all(current == -230))
        row.values[0] = np.nan
        with self.assertRaises(ValueError):
            inputs.state(msg)

    def test_future_trajectory_points_keep_their_due_times(self):
        zero = Msg(sec=0, nanosec=0)
        point = Msg(positions=list(reversed(range(20))), time_from_start=Msg(sec=0, nanosec=50000000))
        msg = Msg(joint_names=inputs.JOINTS[::-1], header=Msg(stamp=zero), points=[point])
        [(due, target)] = inputs.trajectory(msg, 100., 10.)
        self.assertAlmostEqual(due, 10.05)
        np.testing.assert_array_equal(target, np.arange(20))
