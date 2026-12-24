import importlib.util,json,os,fcntl
from pathlib import Path
from types import SimpleNamespace
import pytest
ROOT=Path(__file__).parent

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def test_profiles_use_exact_recorded_command_layout():
    profiles=json.loads((ROOT/'vitacformer_start_profiles.json').read_text())
    for task,p in profiles.items():
        assert task in ('Task905','Task943')
        assert len(p['groups'])==6
        assert sum(len(g['joint_names']) for g in p['groups'])==57
        assert len({g['action'] for g in p['groups']})==6
        for g in p['groups']:
            assert len(g['target'])==len(g['measured'])==len(g['joint_names'])
            assert all(isinstance(v,float) for v in g['target'])
    # The tasks intentionally have distinct right-hand and head targets.
    def target(task,group):return next(g['target'] for g in profiles[task]['groups'] if g['action'].startswith('/'+group+'_'))
    assert target('Task905','arm_l') == pytest.approx(target('Task943','arm_l'),abs=1e-6)
    assert target('Task905','hand_r')!=target('Task943','hand_r')

def test_guard_blocks_active_preparation_without_requiring_a_saved_task(tmp_path,monkeypatch):
    guard=module('guard',Path('/root/ros2_ws/src/cyclo_intelligence/cyclo_brain/policy/common/runtime/main_runtime/prepare_guard.py'))
    monkeypatch.setenv('POLICY_BACKEND','vitacformer')
    guard.require_prepared('Task905',tmp_path/'missing')
    guard.require_prepared('Task943',tmp_path/'missing')
    with open('/dev/shm/cyclo-vitacformer-prepare.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with pytest.raises(ValueError,match='in progress'):guard.require_prepared('Task905')


def test_unknown_task_never_spawns_worker(monkeypatch):
    m=module('prepare_api',ROOT/'vitacformer_prepare.py')
    monkeypatch.setattr(m.subprocess,'Popen',lambda *a,**kw:pytest.fail('Unexpected worker spawn'))
    with pytest.raises(m.HTTPException) as exc:m.prepare('Task904')
    assert exc.value.status_code==400

def test_camera_already_correct_never_unloads(monkeypatch):
    import sys
    sys.path.insert(0,str(ROOT))
    m=module('prepare_worker',ROOT/'vitacformer_prepare_worker.py');p=m.Prepare.__new__(m.Prepare)
    from rclpy.parameter import Parameter
    desired={'general.grab_resolution':'HD720','general.grab_frame_rate':15,'general.pub_resolution':'NATIVE','general.pub_frame_rate':15.0}
    calls=[]
    def call(typ,name,request,*a):
        calls.append(name)
        if name.endswith('list_parameters'):return SimpleNamespace(result=SimpleNamespace(names=list(desired)))
        if name.endswith('get_parameters'):return SimpleNamespace(values=[Parameter(k,value=v).to_parameter_msg().value for k,v in desired.items()])
        pytest.fail('Camera should not reload when settings match')
    p.call=call;p.stage=lambda _:None
    def wait(predicate,timeout,label):
        p.frames=[(i/15,i/15,(720,1280,3)) for i in range(10)];assert predicate()
    p.wait=wait;p.camera();assert len(calls)==2

def test_cancel_prevents_further_work(tmp_path,monkeypatch):
    import sys
    sys.path.insert(0,str(ROOT));m=module('cancel_worker',ROOT/'vitacformer_prepare_worker.py')
    p=m.Prepare.__new__(m.Prepare);p.stopped=False;p.parent=os.getppid()
    marker=tmp_path/'cancel';marker.touch();monkeypatch.setattr(m,'CANCEL',marker)
    with pytest.raises(RuntimeError,match='cancelled'):p.check()

@pytest.mark.parametrize('missing_server', [False, True])
def test_movement_preflights_all_controllers_and_uses_recorded_targets(monkeypatch,missing_server):
    import sys,time
    sys.path.insert(0,str(ROOT));m=module('movement_worker',ROOT/'vitacformer_prepare_worker.py')
    profile=json.loads((ROOT/'vitacformer_start_profiles.json').read_text())['Task943']
    p=m.Prepare.__new__(m.Prepare);p.node=None;p.goals=[];p.stage=lambda _:None;p.check=lambda:None
    p.states={n:float(v) for g in profile['groups'] for n,v in zip(g['joint_names'],g['measured'])}
    p.state_at=time.monotonic();p.frames=[(time.monotonic(),0,(720,1280,3))]
    checked=[];sent=[]
    def wait(predicate,timeout,label):
        if not predicate():raise RuntimeError(label+' timed out')
    p.wait=wait;p.future=lambda f,*args:f
    class Client:
        def __init__(self,node,typ,name):self.name=name
        def server_is_ready(self):
            checked.append(self.name)
            return not (missing_server and len(checked)==6)
        def send_goal_async(self,goal):
            assert len(checked)==6
            sent.append(goal)
            return SimpleNamespace(accepted=True,get_result_async=lambda:SimpleNamespace(status=4,result=SimpleNamespace(error_code=0,error_string='')))
    monkeypatch.setattr(m,'ActionClient',Client)
    if missing_server:
        with pytest.raises(RuntimeError,match='timed out'):p.move(profile)
        assert sent==[]
    else:
        p.move(profile)
        assert len(sent)==6
        for goal,group in zip(sent,profile['groups']):
            assert list(goal.trajectory.joint_names)==group['joint_names']
            assert list(goal.trajectory.points[-1].positions)==group['target']
            assert goal.trajectory.points[-1].time_from_start.sec==20
            if 'retract' in group:
                assert list(goal.trajectory.points[1].positions)==group['retract']
                assert goal.trajectory.points[1].time_from_start.sec==10


def test_status_and_runtime_share_robot_readiness_across_workspaces(tmp_path,monkeypatch):
    m=module('shared_status_api',ROOT/'vitacformer_prepare.py')
    local=tmp_path/'nam'/'state.json';shared=tmp_path/'robot.json'
    monkeypatch.setattr(m,'STATE',local);monkeypatch.setattr(m,'SHARED_STATE',shared)
    m.write_status(status='ready',task='Task905')
    assert m.status()['task']=='Task905'
    shared.write_text(json.dumps({'status':'ready','task':'Task943'}))
    assert json.loads(local.read_text())['task']=='Task905'
    assert m.status()['task']=='Task943'
