"""RHO SH5 adapter for the common two-process Zenoh policy runtime."""
import gc
import json
import logging
import os
import re
from pathlib import Path

import numpy as np
import torch
from engine import InferenceEngine

from .constants import ACTION_KEYS, JOINT_NAMES
from .sensor_client import RhoSensorClient

logger = logging.getLogger(__name__)


def validate_contract(path):
    contract = json.loads((path / 'contract.json').read_text())
    for key in ('state_joint_names', 'action_joint_names'):
        if contract.get(key) != list(JOINT_NAMES):
            raise ValueError(f'RHO checkpoint {key} differs from the SH5 sensor/action order')
    if (contract.get('robot_type') != 'ffw_sh5_rev1'
            or contract.get('fps') != 30 or contract.get('horizon') != 50):
        raise ValueError('RHO checkpoint must use ffw_sh5_rev1, 30 Hz and a 50-step horizon')
    camera = contract.get('camera', {})
    if (camera.get('source') != 'observation.images.rgb.cam_left_head'
            or camera.get('rgb') is not True or camera.get('molmo_overlay') is not False):
        raise ValueError('RHO checkpoint camera contract must use raw head RGB without overlays')
    for side, prefix in [('left', 'l'), ('right', 'r')]:
        tactile = contract.get('tactile', {}).get(f'observation.tactile.{side}', {})
        names = [f'finger_{prefix}_sensor{i}/Present Pressure {j}'
                 for i in range(1, 6) for j in range(1, 10)]
        if tactile.get('shape') != [45] or tactile.get('names') != names:
            raise ValueError(f'RHO checkpoint {side} tactile channel order differs from SH5')


TASK_ALIASES = {'task905': 0, 'task000905': 0, 'task_000905': 0,
                '905': 0, '0': 0, 'task943': 1, 'task000943': 1,
                'task_000943': 1, '943': 1, '1': 1}


def task_id(value, default=0):
    """Choose the commanded side without restricting language conditioning."""
    value = str(value or '').strip().lower()
    if value in TASK_ALIASES:
        return TASK_ALIASES[value]
    left = bool(re.search(r'\bleft\b', value))
    right = bool(re.search(r'\bright\b', value))
    return (1 if left else 0) if left != right else default


def task_prompt(value):
    value = str(value or '').strip()
    # Legacy task IDs select the checkpoint's saved prompt. All other text
    # goes to the VLA unchanged rather than being replaced by a canned task.
    return None if value.lower() in TASK_ALIASES else value


def execution_chunk(actions, selected_task, horizon):
    actions = np.asarray(actions, dtype=np.float64)
    if actions.shape != (50, 54) or not np.isfinite(actions).all():
        raise ValueError('RHO must return finite 50x54 absolute joint targets')
    # Only publish the trained task side; preserve the other arm and hand.
    indices = (list(range(7, 14)) + list(range(34, 54)) if selected_task == 0
               else list(range(7)) + list(range(14, 34)))
    return np.ascontiguousarray(actions[:horizon, indices])


class RhoEngine(InferenceEngine):
    def __init__(self):
        self._runtime = None
        self._robot = None
        self._task = None
        self._horizon = int(os.environ.get('RHO_EXECUTION_HORIZON', '25'))
        if not 1 <= self._horizon <= 50:
            raise ValueError('RHO_EXECUTION_HORIZON must be in [1, 50]')

    @property
    def is_ready(self):
        return self._runtime is not None and self._robot is not None

    def load_policy(self, request):
        if self.is_ready:
            return {'success': False, 'message': 'UNLOAD RHO before loading again'}
        try:
            if request.robot_type != 'ffw_sh5_rev1':
                raise ValueError('RHO supports ffw_sh5_rev1 only')
            if (getattr(request, 'acceleration_mode', '') or 'pytorch') != 'pytorch':
                raise ValueError('RHO supports PyTorch inference only')
            self._task = task_id(request.task_instruction)
            path = Path(request.model_path)
            if path.is_dir():
                path = path / 'checkpoint.pt'
            if not path.is_file():
                raise ValueError(f'RHO checkpoint not found: {path}')
            validate_contract(path.parent)
            if not torch.cuda.is_available():
                raise RuntimeError('RHO requires CUDA')
            from sh5.runtime import Runtime
            self._runtime = Runtime(str(path))
            self._robot = RhoSensorClient(request.robot_type)
            names = [name for key in ACTION_KEYS
                     for name in self._robot._action_groups[key]['joint_names']]
            if names != list(JOINT_NAMES):
                raise ValueError('Robot action joint order differs from RHO training')
            self._robot._wait_for(self._robot.get_aligned_raw_observation, 10.0)
            return {'success': True, 'message': f'Loaded RHO {path}',
                    'action_keys': ['arm_right', 'hand_right'] if self._task == 0
                                   else ['arm_left', 'hand_left']}
        except Exception as exc:
            logger.exception('RHO load failed')
            self.cleanup()
            return {'success': False, 'message': str(exc)}

    def get_action_chunk(self, request):
        if not self.is_ready:
            return {'success': False, 'message': 'RHO is not loaded'}
        try:
            if task_id(request.task_instruction, default=self._task) != self._task:
                raise ValueError('UNLOAD and LOAD before changing RHO task side')
            state, tactile, image, _ = self._robot.get_aligned_raw_observation()
            actions = self._runtime.predict(state[0], tactile[0, :45],
                                            tactile[0, 45:], image, self._task,
                                            prompt=task_prompt(request.task_instruction))
            chunk = execution_chunk(actions, self._task, self._horizon)
            return {'success': True, 'action_chunk': chunk.reshape(-1),
                    'chunk_size': len(chunk), 'action_dim': chunk.shape[1]}
        except Exception as exc:
            logger.exception('RHO inference failed')
            return {'success': False, 'message': str(exc)}

    def cleanup(self):
        try:
            if self._robot is not None:
                self._robot.close()
        finally:
            self._robot = self._runtime = self._task = None
            gc.collect()
            if torch.cuda.is_available():
                torch.cuda.empty_cache()


def create_engine():
    return RhoEngine()
