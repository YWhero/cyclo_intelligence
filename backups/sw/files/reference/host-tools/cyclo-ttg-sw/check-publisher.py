import sys, json, time, logging, threading, queue
from types import SimpleNamespace
from unittest.mock import Mock
from main_runtime.ttg_telemetry import TtgTelemetry
from main_runtime.inference_requester import InferenceRequester
from engine_process.protocol import EngineCommandResponse
out=queue.Queue()
class Pub:
    def __init__(self,topic,**kw):
        assert topic=='/groot/ttg'
    def publish(self, data):
        out.put(json.loads(data))
    def close(self):pass
sys.modules['zenoh_ros2_sdk']=SimpleNamespace(ROS2ServiceServer=Mock(),ROS2Publisher=Pub,get_logger=logging.getLogger,get_message_class=Mock())
sys.modules['main_runtime.control_loop']=SimpleNamespace(ControlLoop=Mock())
sys.modules['robot_client.messages']=SimpleNamespace(INFERENCE_COMMAND_REQUEST_DEF='',INFERENCE_COMMAND_RESPONSE_DEF='')
from main_runtime import main
main.ZenohEngineCommandClient=Mock()
main.ServiceHandler=Mock()
main.ServiceHandler.return_value.subtask_state.return_value={'available':False}
app=main.MainRuntime('groot','127.0.0.1',7447,183)
app._wait_for_engine_ready=lambda:None
class Client:
    def call(self,request,timeout_s):
        return EngineCommandResponse(success=True,seq_id=request.seq_id,timing_json=json.dumps({'time_to_goal':[[self.frames]],'time_to_goal_unit':'frames'}))
client=Client()
app._requester=InferenceRequester(client)
app._requester.ttg.configure('/model',30)
worker=threading.Thread(target=app.start,daemon=True)
worker.start()
try:
    assert not out.get(timeout=1)['available']
    for frames in (34,9,29,4,3):
        client.frames=frames
        app._requester.get_action('pick')
        sample=out.get(timeout=.5)
        assert sample['available'] and sample['frames']==frames and sample['model_path']=='/model'
    assert main.ServiceHandler.return_value.subtask_state.call_count==1
    print('Runtime loop forwarded five TTG predictions immediately and independently of subtask heartbeat')
finally:
    app.shutdown()
    app._requester.ttg.updated.set()
    worker.join(2)
    assert not worker.is_alive()
