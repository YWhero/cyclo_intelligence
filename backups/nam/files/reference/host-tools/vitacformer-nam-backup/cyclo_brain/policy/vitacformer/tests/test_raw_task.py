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
