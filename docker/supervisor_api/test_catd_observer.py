"""Run in the SW supervisor image with the deployed Task 1059 bundle."""
import os
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
SDK = Path(os.getenv('ROBOT_CLIENT_SDK_PATH', '/root/ros2_ws/src/cyclo_intelligence/cyclo_brain/sdk/robot_client'))
if not SDK.is_dir():
    SDK = HERE.parents[1] / 'cyclo_brain/sdk/robot_client'
sys.path[:0] = [str(HERE), str(SDK)]
from catd_worker import BUNDLE, Observer


@unittest.skipUnless(BUNDLE.is_file(), 'Task 1059 CATD bundle is required')
class CatdObserverTest(unittest.TestCase):
    def setUp(self):
        self.observer = Observer(BUNDLE)
        self.observer.load()
        self.observer.enabled = True
        self.now = time.monotonic()
        self.zeros = np.zeros(20, np.float32)
        self.observer.samples = {
            'state': (self.now, (self.zeros, self.zeros, self.zeros, None)),
            'pressure': (self.now, np.zeros(45, np.float32)),
            'command': (self.now, [(self.now, self.zeros)]),
        }

    def test_stale_command_locks_all_fingers_and_keeps_later_contact(self):
        ob = self.observer
        ob.tick(self.now, time.time())
        b, v = ob.filter.b.copy(), ob.filter.v.copy()
        later = self.now + .2
        ob.samples['pressure'] = later, np.full(45, 80, np.float32)
        ob.samples['state'] = later, ob.samples['state'][1]
        frame = ob.tick(later, time.time())
        self.assertTrue(frame['locked_by_stale'])
        np.testing.assert_array_equal(frame['gf'], np.zeros(5))
        np.testing.assert_array_equal(frame['policy_tactile'], np.full(45, 80))
        np.testing.assert_array_equal(ob.filter.b, b)
        np.testing.assert_array_equal(ob.filter.v, v)
        stale = ob.tick(later + .031, time.time())
        self.assertTrue(stale['stale_pressure'])
        self.assertEqual(stale['policy_tactile'], frame['policy_tactile'])
        with patch('catd_worker.time.monotonic', return_value=later + .031):
            held = ob.read(None, 'monotonic')
        self.assertTrue(held['stale_pressure'])
        self.assertEqual(held['stamps'], [later])
        np.testing.assert_array_equal(held['frames'][0], np.full(45, 80))

    def test_future_command_does_not_initialize_the_observer(self):
        ob = self.observer
        ob.samples['command'] = self.now, [(self.now + .05, self.zeros)]
        frame = ob.tick(self.now, time.time())
        self.assertTrue(frame['locked_by_stale'])
        self.assertIsNone(frame['policy_tactile'])
        self.assertIsNone(ob.filter.b)

    def test_read_uses_latest_past_tick_and_rejects_older_history(self):
        ob = self.observer
        now = self.now
        for i in range(3):
            mono, wall = now - (2 - i) * .01, 100 + i * .01
            ob.history.append((mono, wall, np.full(45, i), mono, wall))
        np.testing.assert_array_equal(ob.read([100.009], 'wall')['frames'][0], np.zeros(45))
        with self.assertRaises(ValueError):
            ob.read([99.9], 'wall')
