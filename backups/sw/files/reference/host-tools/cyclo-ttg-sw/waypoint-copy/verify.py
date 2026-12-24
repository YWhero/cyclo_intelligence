from pathlib import Path
from xml.etree import ElementTree as ET
from types import SimpleNamespace as Obj
from unittest.mock import Mock,patch
from concurrent.futures import Future
import json, struct
from supervisor_api.autonomy_runtime_control import validate_tree
from orchestrator.bt.bt_nodes_loader import TreeLoader
from orchestrator.bt.inference.supervisor import InferenceSupervisor
from orchestrator.bt.bt_core import NodeStatus
from main_runtime.service_handler import ServiceHandler
from main_runtime.session_state import SessionState
from runtime.checkpoint_runtime import checkpoint_runtime
root=Path('/workspace/navigation/missions/map_1201/BGF_Final/locals')
seq=[]
for no in (1,2,3):
    xml=(root/f'waypoint_{no}'/'main.xml').read_text()
    validate_tree(xml)
    arm=ET.fromstring(xml).find('./BehaviorTree[@ID="MainTree"]/Sequence')
    assert [a.get('name') for a in arm][1:4]==['JointControl_2','Inference','JointControl_4']
    seq.append(ET.tostring(arm[2],encoding='unicode'))
assert len(set(seq))==1
print('Three identical 7-node inference groups and valid supervised task structures')
inference=ET.fromstring(seq[0])
model=Path(inference[0].get('policy_path'))
print('Current policy',model,'config:',(model/'config.json').exists(),'shards:',len(list(model.rglob('*.safetensors'))))
candidate=Path('/workspace/model/groot/Task905-943-GR00T-LatentFlow-TTG-Best10k/checkpoint-10000')
weights=set(json.loads((candidate/'model.safetensors.index.json').read_text())['weight_map'].values())
assert all((candidate/w).is_file() for w in weights)
print('Alternate policy metadata',candidate,checkpoint_runtime(candidate),len(weights),'weight shards')
# Isolated in-memory experiment only. No live service calls, motion, or mission edits.
prompts=[json.loads(line)['task'] for line in (model/'checkpoint-10000/training_dataset_metadata/tasks.jsonl').read_text().splitlines()]
for element, prompt in zip([inference[0],inference[1],inference[3]],[prompts[0],*prompts]):element.set('task_instruction',prompt)
for element in inference.findall('ArmStateGate'):
    element.attrib.update(hold_sec='0',start_delay_sec='0',ttg_threshold_frames='3.9999999')
fake_node=Mock()
fake_node.robot_type='ffw_sh5_rev1'
supervisor=fake_node.inference_supervisor=InferenceSupervisor(fake_node)
session=SessionState()
requester=Mock()
requester.load_policy.return_value=Obj(success=True,action_keys=['arm'],message='loaded')
requester.unload_policy.return_value=Obj(success=True,message='unloaded')
control=Mock()
control.initial_pose_sync_hold_required.return_value=False
control.start.return_value=False
control.stop.return_value=True
service=ServiceHandler(session,requester,control,Obj)
def call(req):
    f=Future()
    with patch('main_runtime.service_handler.require_prepared'),patch('main_runtime.service_handler.Path.is_file',return_value=False):
        reply=service.handle(req)
    assert reply.success,reply
    f.set_result(reply)
    return f
fake_node.create_client.return_value.call_async.side_effect=call
tree=TreeLoader(fake_node).load_tree_from_string('<root main_tree_to_execute="Test"><BehaviorTree ID="Test">'+ET.tostring(inference,encoding='unicode')+'</BehaviorTree></root>')
def start_job(op):
    assert op=='START'
    tree.children[0]._backend_job=Obj(snapshot=lambda:(True,'mock'))
tree.children[0]._start_backend_job=start_job
def go(index):
    for _ in range(40):
        status=tree.tick()
        assert status!=NodeStatus.FAILURE
        if tree.current_child_index==index:return status
    raise AssertionError(index)
def emit(i,ttg,prompt):
    import time
    msg=dict(available=True,frames=ttg,instruction=prompt,model_path=str(model),timestamp=time.time())
    tree.children[i]._ttg_callback(Obj(data=json.dumps(msg)))
below=struct.unpack('f',struct.pack('I',0x407fffff))[0]
for stage,index in enumerate((2,4)):
    assert go(index)==NodeStatus.RUNNING
    assert session.task_instruction==prompts[stage] and supervisor.instruction==prompts[stage]
    emit(index,2,prompts[1-stage])
    assert tree.tick()==NodeStatus.RUNNING and tree.current_child_index==index
    emit(index,4,prompts[stage])
    assert tree.tick()==NodeStatus.RUNNING and tree.current_child_index==index
    emit(index,below,prompts[stage])
    assert tree.tick()==NodeStatus.RUNNING and tree.current_child_index==index+1
    print('Mock prediction gate passed at',below,'and rejected 4.0 and wrong prompt for',prompts[stage])
assert go(6)==NodeStatus.SUCCESS
assert not session.running and requester.load_policy.call_count==1 and control.start.call_count==2
print('Verified one LOAD, two prompt changes, two gates and final STOP using fakes.')
