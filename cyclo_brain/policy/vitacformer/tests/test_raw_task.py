import numpy as np
import pytest
from vitacformer_engine.raw_task import RawTaskPolicy
from vitacformer_engine.preprocessing import PreprocessingMixin

def test_task_requires_explicit_unambiguous_selection():
    policy = RawTaskPolicy.__new__(RawTaskPolicy)
    for value, expected in [('Task905',0), ('Task943',1), ('0',0), ('1',1)]:
        policy.set_task(value)
        assert policy.task_id == expected
    for value in ['', 'pick', 'Task905 Task943']:
        with pytest.raises(ValueError): policy.set_task(value)


def test_task905_outputs_only_right_command_channels():
    from types import SimpleNamespace
    from vitacformer_engine.engine import ViTacFormerEngine
    e = ViTacFormerEngine()
    class Policy:
        raw_tactile = True
        task_id = 0
        def set_task(self, value): self.task_id = 0 if value == 'Task905' else 1
    e._policy = Policy()
    e._robot = object()
    e._loaded_task_id = 0
    e._build_observation = lambda: {}
    e._predict_chunk = lambda _: np.tile(np.arange(54), (100, 1))
    reply = e.get_action_chunk(SimpleNamespace(task_instruction='Task905'))
    assert reply['success'] and reply['chunk_size'] == 20 and reply['action_dim'] == 27
    np.testing.assert_array_equal(reply['action_chunk'].reshape(20,27)[0], np.r_[7:14,34:54])
    assert not e.get_action_chunk(SimpleNamespace(task_instruction='Task943'))['success']
