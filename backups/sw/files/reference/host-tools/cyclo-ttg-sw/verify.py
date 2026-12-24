import json, time, glob
from types import SimpleNamespace
import rclpy
from std_msgs.msg import String
from main_runtime.ttg_telemetry import TtgTelemetry
from orchestrator.bt.bt_nodes_loader import TreeLoader
from orchestrator.bt.node_registry import build_registry, catalog_payload
from orchestrator.bt.bt_core import NodeStatus
from supervisor_api.autonomy_runtime_control import validate_tree
model=glob.glob('/mnt/ssd/models/*/checkpoint-12000')[0]
gate_xml='<ArmStateGate condition_mode="ttg" ttg_threshold_frames="15" hold_sec="0.1" feedback_timeout_sec="3" timeout_sec="10" />'
tree='<root main_tree_to_execute="Test"><BehaviorTree ID="Test">{}</BehaviorTree></root>'
validate_tree(tree.format(f'<Sequence><SendCommand target="INFERENCE" command="LOAD" model="groot:n17" policy_path="{model}" /><SendCommand command="RESUME"/>{gate_xml}<SendCommand command="STOP"/></Sequence>'))
rclpy.init()
node=rclpy.create_node('sw_ttg_isolated_test',cli_args=['--ros-args','-r','/groot/ttg:=/sw_ttg_isolated_test/predictions'])
try:
    node.robot_type='ffw_sh5_rev1'
    node.inference_supervisor=SimpleNamespace(backend='groot',running=True,model_path=model,instruction='pick')
    gate=TreeLoader(node).load_tree_from_string(tree.format(gate_xml))
    catalog=next(row for row in catalog_payload(build_registry()) if row['tag']=='ArmStateGate')
    print(next(v for v in catalog['ports'] if v['name']=='ttg_threshold_frames'))
    pub=node.create_publisher(String,'/sw_ttg_isolated_test/predictions',10)
    assert gate.tick()==NodeStatus.RUNNING
    t=TtgTelemetry()
    generation=t.configure(model,30)
    end=time.monotonic()+3
    while pub.get_subscription_count()==0 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    assert pub.get_subscription_count()==1
    def emit(frames,expect):
        if frames is not None:
            t.record(SimpleNamespace(success=True,timing_json=json.dumps({'time_to_goal':[[frames]],'time_to_goal_unit':'frames'})),'pick',generation)
        pub.publish(String(data=json.dumps(t.snapshot())))
        rclpy.spin_once(node,timeout_sec=.4)
        status=gate.tick()
        print(frames,status,gate._last_condition)
        assert status==expect
    emit(40,NodeStatus.RUNNING)
    emit(15,NodeStatus.RUNNING)
    time.sleep(.11)
    emit(None,NodeStatus.RUNNING)
    emit(14,NodeStatus.SUCCESS)
    assert gate._ttg_sub is None
finally:
    node.destroy_node()
    rclpy.shutdown()
