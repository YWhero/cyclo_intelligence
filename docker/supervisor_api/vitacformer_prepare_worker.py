"""ROS-only preparation worker: stop inference, configure ZED, move named controllers."""
import json,os,signal,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rcl_interfaces.srv import ListParameters,GetParameters
from composition_interfaces.srv import ListNodes,UnloadNode,LoadNode
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState,CompressedImage
from builtin_interfaces.msg import Duration
from interfaces.srv import InferenceCommand
from vitacformer_prepare import write_status,CANCEL

class Prepare:
    def __init__(self,task):
        self.task=task;self.parent=os.getppid();self.goals=[];self.stopped=False
        self.node=rclpy.create_node('vitacformer_task_prepare')
        self.states={};self.state_at=0.;self.frames=[]
        self.node.create_subscription(JointState,'/joint_states',self.on_state,qos_profile_sensor_data)
        self.node.create_subscription(CompressedImage,'/zed/zed_node/left/image_rect_color/compressed',self.on_frame,qos_profile_sensor_data)
        signal.signal(signal.SIGTERM,lambda *_:setattr(self,'stopped',True))
    def check(self):
        if self.stopped or CANCEL.exists() or os.getppid()!=self.parent:raise RuntimeError('Preparation cancelled')
    def spin(self):
        self.check();rclpy.spin_once(self.node,timeout_sec=.02)
    def wait(self,predicate,timeout,label):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:raise RuntimeError(label+' timed out')
            self.spin()
    def future(self,f,timeout,label):
        self.wait(f.done,timeout,label)
        result=f.result()
        if result is None:raise RuntimeError(label+' returned no response')
        return result
    def call(self,typ,name,req,timeout=10):
        c=self.node.create_client(typ,name)
        try:
            self.wait(c.service_is_ready,5,name)
            return self.future(c.call_async(req),timeout,name)
        finally:self.node.destroy_client(c)
    def stage(self,text):write_status(status='preparing',task=self.task,stage=text)
    def on_state(self,m):
        if len(m.name)==len(m.position):self.states=dict(zip(m.name,m.position));self.state_at=time.monotonic()
    def on_frame(self,m):
        import cv2
        im=cv2.imdecode(np.frombuffer(bytes(m.data),np.uint8),cv2.IMREAD_COLOR)
        if im is not None:
            self.frames.append((time.monotonic(),m.header.stamp.sec+m.header.stamp.nanosec*1e-9,im.shape));self.frames=self.frames[-20:]
    def stop_policy(self):
        # No policy service is also a valid idle state; an existing service must acknowledge stop/unload.
        for backend in ('vitacformer', 'lerobot', 'groot'):
            c=self.node.create_client(InferenceCommand,f'/{backend}/inference_command')
            try:
                if not c.wait_for_service(timeout_sec=2):continue
                for command in (4,5):
                    req=InferenceCommand.Request();req.command=command
                    reply=self.future(c.call_async(req),15,'Stop/unload inference')
                    if not reply.success:raise RuntimeError(reply.message)
            finally:self.node.destroy_client(c)
    def camera(self):
        self.stage('Configuring head camera: 1280×720, 15 Hz')
        names=self.call(ListParameters,'/zed/zed_node/list_parameters',ListParameters.Request()).result.names
        values=self.call(GetParameters,'/zed/zed_node/get_parameters',GetParameters.Request(names=names)).values
        params=dict(zip(names,values))
        desired={'general.grab_resolution':'HD720','general.grab_frame_rate':15,'general.pub_resolution':'NATIVE','general.pub_frame_rate':15.0}
        if any(k not in params for k in desired):raise RuntimeError('Unsupported ZED parameter layout')
        if any(params[k]!=Parameter(k,value=v).to_parameter_msg().value for k,v in desired.items()):
            nodes=self.call(ListNodes,'/zed/zed_container/_container/list_nodes',ListNodes.Request())
            pairs=[uid for uid,name in zip(nodes.unique_ids,nodes.full_node_names) if name=='/zed/zed_node']
            if len(pairs)!=1:raise RuntimeError('Cannot identify ZED component uniquely')
            original=[Parameter.from_parameter_msg(__import__('rcl_interfaces.msg',fromlist=['Parameter']).Parameter(name=k,value=v)).to_parameter_msg() for k,v in params.items() if k not in ('use_sim_time',)]
            replacement=[p for p in original if p.name not in desired]+[Parameter(k,value=v).to_parameter_msg() for k,v in desired.items()]
            def load(parameters):
                req=LoadNode.Request();req.package_name='zed_components';req.plugin_name='stereolabs::ZedCamera';req.node_name='zed_node';req.node_namespace='/zed';req.parameters=parameters
                return self.call(LoadNode,'/zed/zed_container/_container/load_node',req,40)
            unloaded=self.call(UnloadNode,'/zed/zed_container/_container/unload_node',UnloadNode.Request(unique_id=pairs[0]),15)
            if not unloaded.success:raise RuntimeError(unloaded.error_message)
            result=load(replacement)
            if not result.success:
                load(original)
                raise RuntimeError('ZED reload failed: '+result.error_message)
        self.frames=[]
        self.wait(lambda:len(self.frames)>=10,15,'Camera frame verification')
        if any(x[2]!=(720,1280,3) for x in self.frames):raise RuntimeError('Camera is not 1280×720')
        hz=(len(self.frames)-1)/(self.frames[-1][1]-self.frames[0][1])
        if not 12<=hz<=18:raise RuntimeError(f'Camera rate {hz:.1f} Hz differs from 15 Hz')
    def move(self,profile):
        self.stage('Moving arms, hands, head and lift to recorded starting pose')
        self.wait(lambda:bool(self.states),5,'Joint states')
        if time.monotonic()-self.state_at>.3:raise RuntimeError('Joint states are stale')
        clients=[]
        # Check every action server before sending any goal.
        for group in profile['groups']:
            c=ActionClient(self.node,FollowJointTrajectory,group['action']);clients.append((c,group))
            self.wait(c.server_is_ready,5,group['action'])
            if any(n not in self.states for n in group['joint_names']):raise RuntimeError('Missing joint feedback')
            if not all(np.isfinite(self.states[n]) for n in group['joint_names']):raise RuntimeError('Nonfinite joint feedback')
        results=[]
        for c,g in clients:
            self.check()
            goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=g['joint_names']
            current=[float(self.states[n]) for n in g['joint_names']]
            steps=[(1,current)]
            if g.get('retract') is not None:steps.append((10,g['retract']))
            steps.append((20,g['target']))
            for sec,positions in steps:
                pt=JointTrajectoryPoint();pt.positions=positions;pt.time_from_start=Duration(sec=sec);goal.trajectory.points.append(pt)
            handle=self.future(c.send_goal_async(goal),5,g['action'])
            if not handle.accepted:raise RuntimeError('Controller rejected '+g['action'])
            self.goals.append(handle);results.append(handle.get_result_async())
        for f in results:
            result=self.future(f,35,'Starting pose movement')
            if result.status!=4 or result.result.error_code!=0:raise RuntimeError('Starting pose did not complete: '+result.result.error_string)
        self.stage('Checking starting posture and camera')
        self.wait(lambda:time.monotonic()-self.state_at<.2,3,'Fresh joint feedback')
        for g in profile['groups']:
            expected=g.get('measured',g['target']);tol=g['tolerance']
            if any(n not in self.states or not np.isfinite(self.states[n]) or abs(self.states[n]-v)>tol for n,v in zip(g['joint_names'],expected)):
                raise RuntimeError('Measured posture does not match '+g['action'])
        if not self.frames or time.monotonic()-self.frames[-1][0]>.3 or self.frames[-1][2]!=(720,1280,3):raise RuntimeError('Camera lost during movement')
    def cancel_goals(self):
        for g in self.goals:
            try:
                f=g.cancel_goal_async();end=time.monotonic()+2
                while not f.done() and time.monotonic()<end:rclpy.spin_once(self.node,timeout_sec=.02)
            except Exception:pass

def main():
    task=sys.argv[1]
    if task not in ('Task905','Task943'):raise ValueError('Unknown task')
    profile=json.loads(Path(__file__).with_name('vitacformer_start_profiles.json').read_text())[task]
    rclpy.init();p=Prepare(task)
    try:
        p.stage('Stopping and unloading policy');p.stop_policy();p.camera();p.move(profile)
        write_status(status='ready',task=task,stage='Camera and starting posture ready')
    except Exception as exc:
        p.cancel_goals();write_status(status='failed',task=task,stage=str(exc));raise
    finally:p.node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
