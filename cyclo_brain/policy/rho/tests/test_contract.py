import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from rho_engine.engine import RhoEngine, task_id, task_prompt, execution_chunk
from rho_engine.sensor_client import align_raw_observation, RhoSensorClient


class ContractTests(unittest.TestCase):
    def test_custom_prompts_are_not_restricted_to_training_aliases(self):
        self.assertEqual(task_id('Task905'), 0)
        self.assertEqual(task_id('Task943'), 1)
        self.assertEqual(task_id('Pick up the object with the left hand'), 1)
        self.assertEqual(task_id('Pick something', default=1), 1)
        self.assertEqual(task_prompt('Pick the blue box'), 'Pick the blue box')
        self.assertIsNone(task_prompt('Task905'))

    def test_action_order_and_execution_prefix(self):
        actions = np.tile(np.arange(54), (50, 1))
        for task, indices in [(0, list(range(7, 14)) + list(range(34, 54))),
                              (1, list(range(7)) + list(range(14, 34)))]:
            chunk = execution_chunk(actions, task, 25)
            self.assertEqual(chunk.shape, (25, 27))
            np.testing.assert_array_equal(chunk[0], indices)
        actions = actions.astype(float)
        actions[49, 0] = np.nan
        with self.assertRaises(ValueError):
            execution_chunk(actions, 0, 25)

    def test_named_pressure_order(self):
        sensors = [SimpleNamespace(sensor_name=f'finger_l_sensor{i}',
                     pressure_names=[f'Present Pressure {j}' for j in range(9, 0, -1)],
                     pressure_values=[10*i+j for j in range(9, 0, -1)])
                   for i in range(5, 0, -1)]
        actual = RhoSensorClient._ordered_pressure(SimpleNamespace(sensors=sensors), 'left_hand_pressure')
        np.testing.assert_array_equal(actual, [10*i+j for i in range(1, 6) for j in range(1, 10)])

    def test_single_aligned_sample_and_stale_rejection(self):
        image = np.zeros((720, 1280, 3), np.uint8)
        h = {'state': [(100., np.arange(54))],
             'left_hand_pressure': [(100., np.arange(45))],
             'right_hand_pressure': [(100., np.arange(45)+45)],
             'cam_left_head': [(100., image)]}
        state, touch, rgb, stamp = align_raw_observation(h, 100.01)
        self.assertEqual(state.shape, (1, 54))
        np.testing.assert_array_equal(touch[0], np.arange(90))
        self.assertEqual(rgb.shape, image.shape)
        with self.assertRaises(RuntimeError):
            align_raw_observation(h, 100.3)

    def test_task_switch_rejected_before_sensor_read(self):
        engine = RhoEngine()
        engine._runtime = Mock()
        engine._robot = Mock()
        engine._task = 0
        result = engine.get_action_chunk(SimpleNamespace(task_instruction='Task943'))
        self.assertFalse(result['success'])
        engine._robot.get_aligned_raw_observation.assert_not_called()

    def test_prediction_preserves_raw_inputs_and_flattens_selected_side(self):
        engine = RhoEngine()
        state = np.arange(54, dtype=np.float32)[None]
        pressure = np.arange(90, dtype=np.float32)[None]
        image = np.full((720, 1280, 3), 127, dtype=np.uint8)
        engine._task = 1
        engine._robot = Mock()
        engine._robot.get_aligned_raw_observation.return_value = (state, pressure, image, 100.)
        engine._runtime = Mock()
        engine._runtime.predict.return_value = np.tile(np.arange(54), (50, 1))
        result = engine.get_action_chunk(SimpleNamespace(task_instruction='Task943'))
        self.assertTrue(result['success'])
        self.assertEqual((result['chunk_size'], result['action_dim']), (25, 27))
        args = engine._runtime.predict.call_args.args
        np.testing.assert_array_equal(args[0], state[0])
        np.testing.assert_array_equal(args[1], pressure[0, :45])
        np.testing.assert_array_equal(args[2], pressure[0, 45:])
        self.assertIs(args[3], image)
        self.assertEqual(args[4], 1)
        np.testing.assert_array_equal(result['action_chunk'].reshape(25, 27)[0],
                                      list(range(7)) + list(range(14, 34)))

    def test_custom_prompt_reaches_the_model_without_replacement(self):
        engine = RhoEngine()
        engine._task = 0
        engine._robot = Mock()
        engine._robot.get_aligned_raw_observation.return_value = (
            np.zeros((1, 54)), np.zeros((1, 90)), np.zeros((720, 1280, 3), np.uint8), 100.)
        engine._runtime = Mock()
        engine._runtime.predict.return_value = np.zeros((50, 54))
        prompt = 'Use the right hand to grasp the blue box.'
        self.assertTrue(engine.get_action_chunk(SimpleNamespace(task_instruction=prompt))['success'])
        self.assertEqual(engine._runtime.predict.call_args.kwargs['prompt'], prompt)


if __name__ == '__main__':
    unittest.main()
