"""Dataset inspection must be available before robot selection."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

from interfaces.srv import GetDatasetInfo
from orchestrator.orchestrator_node import OrchestratorNode


def test_dataset_info_registered_without_robot():
    node = Mock()
    OrchestratorNode._init_ros_service(node)
    registrations = [
        call for call in node.create_service.call_args_list
        if call.args[1] == '/dataset/get_info'
    ]
    assert len(registrations) == 1
    assert registrations[0].args == (
        GetDatasetInfo, '/dataset/get_info', node.get_dataset_info_callback,
    )


def test_dataset_info_without_communicator(tmp_path):
    episode = tmp_path / '0'
    episode.mkdir()
    (episode / '0_0.mcap').touch()
    (episode / 'episode_info.json').write_text(json.dumps({
        'fps': 30, 'robot_type': 'test_robot', 'task_instruction': 'Pick up',
    }))
    (episode / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n  duration:\n    nanoseconds: 2000000000\n'
    )
    node = SimpleNamespace(get_logger=lambda: Mock())
    response = OrchestratorNode.get_dataset_info_callback(
        node, GetDatasetInfo.Request(dataset_path=str(tmp_path)),
        GetDatasetInfo.Response(),
    )
    assert response.success
    assert response.dataset_info.episode_count == 1
    assert response.dataset_info.total_duration_s == 2.0
    assert response.dataset_info.fps == 30
    assert response.dataset_info.robot_type == 'test_robot'
    assert response.dataset_info.task_instruction == 'Pick up'


def test_missing_dataset_returns_error(tmp_path):
    node = SimpleNamespace(get_logger=lambda: Mock())
    response = OrchestratorNode.get_dataset_info_callback(
        node, GetDatasetInfo.Request(dataset_path=str(tmp_path / 'missing')),
        GetDatasetInfo.Response(),
    )
    assert not response.success
    assert 'Task folder not found' in response.message
    assert response.dataset_info.episode_count == 0
