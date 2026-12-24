"""Exercise actual runtime preprocessing on CPU without loading a checkpoint."""
from contextlib import nullcontext
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch
import numpy as np
import torch
from sh5.runtime import Runtime


class PromptRuntimeTests(TestCase):
    def test_custom_prompt_is_model_input_and_alias_uses_saved_prompt(self):
        runtime = Runtime.__new__(Runtime)
        runtime.prompts = ['trained right prompt', 'trained left prompt']
        runtime.stats = {key: np.full(size, fill, np.float32) for key, size, fill in (
            ('state_mean', 54, 0), ('state_std', 54, 1), ('tactile_mean', 90, 0),
            ('tactile_std', 90, 1), ('action_mean', 54, 0), ('action_std', 54, 1))}
        runtime.policy = Mock()
        runtime.policy.sample_actions.return_value = {'actions': torch.zeros((1, 50, 54))}
        inputs = (np.zeros(54), np.zeros(45), np.zeros(45), np.zeros((720, 1280, 3), np.uint8), 0)
        with patch.object(torch.Tensor, 'cuda', lambda self: self), patch.object(torch, 'autocast', return_value=nullcontext()):
            runtime.predict(*inputs, prompt='Pick up the blue object with the right hand.')
            self.assertEqual(runtime.policy.sample_actions.call_args.args[0]['task'], ['Pick up the blue object with the right hand.'])
            runtime.predict(*inputs)
            self.assertEqual(runtime.policy.sample_actions.call_args.args[0]['task'], ['trained right prompt'])
