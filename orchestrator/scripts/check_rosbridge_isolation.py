#!/usr/bin/env python3
"""Manual regression: reproduce dropped replies and verify control isolation.

Run in a sourced Cyclo ROS environment with websockets installed. Uses only
/diagnostic/* in ROS domain 237 and a temporary rosbridge on port 7092. No robot
commands or BT execution. The small 8-message test queue accelerates saturation.
"""
import asyncio, json, os, random, signal, string, subprocess, threading, time
import rclpy, websockets
from std_msgs.msg import String
from interfaces.srv import LoadAndRunTree
from rclpy.executors import SingleThreadedExecutor

async def run(node, received, stop_flood):
    url='ws://127.0.0.1:7092'
    for _ in range(50):
        try:
            shared=await websockets.connect(url,max_size=2000000,max_queue=1,compression=None,close_timeout=1)
            break
        except OSError: await asyncio.sleep(.2)
    else: raise RuntimeError('test rosbridge not ready')
    control=await websockets.connect(url,max_size=2000000,close_timeout=1)
    try:
        for ws in (shared,control):
            await ws.send(json.dumps({'op':'subscribe','topic':'/diagnostic/state','type':'std_msgs/msg/String'}))
        await shared.send(json.dumps({'op':'subscribe','topic':'/diagnostic/flood','type':'std_msgs/msg/String','queue_length':1}))
        await asyncio.sleep(4)
        async def call(ws,id):
            await ws.send(json.dumps({'op':'call_service','service':'/diagnostic/load','type':'interfaces/srv/LoadAndRunTree','args':{'tree_xml':id},'id':id,'timeout':2}))
        # Non-reading shared socket has filled the TCP buffers and server queue.
        await call(shared,'shared')
        for _ in range(20):
            if 'shared' in received: break
            await asyncio.sleep(.1)
        assert 'shared' in received, received
        start=time.monotonic()
        await call(control,'dedicated')
        states=[]; reply=None
        while reply is None or 'dedicated:completed' not in states:
            raw=await asyncio.wait_for(control.recv(),3)
            msg=json.loads(raw)
            if msg.get('id')=='dedicated': reply=msg
            if msg.get('topic')=='/diagnostic/state': states.append(msg['msg']['data'])
        print('DEDICATED: reply + completion received in %.3fs; invocations=%s' % (time.monotonic()-start,received),flush=True)
        assert reply['values']['success']
        assert 'dedicated:running' in states
        stop_flood.set()
        found=False; count=0; end=time.monotonic()+5
        while time.monotonic()<end:
            try: raw=await asyncio.wait_for(shared.recv(),.5)
            except asyncio.TimeoutError: continue
            count+=1
            if json.loads(raw).get('id')=='shared': found=True; break
        print('SHARED: service executed=%s, reply received=%s, queued messages drained=%s' % ('shared' in received,found,count),flush=True)
        assert not found, 'Shared queue did not drop response; increase flood to reproduce'
        assert received.count('shared')==1 and received.count('dedicated')==1
    finally:
        await shared.close(); await control.close()

os.environ['ROS_DOMAIN_ID'] = '237'
rclpy.init()
node=rclpy.create_node('communication_regression')
pub=node.create_publisher(String,'/diagnostic/flood',1)
status=node.create_publisher(String,'/diagnostic/state',10)
received=[]
def callback(req,res):
    received.append(req.tree_xml)
    status.publish(String(data=req.tree_xml+':running'))
    status.publish(String(data=req.tree_xml+':completed'))
    res.success=True; res.message='diagnostic only; no robot commands'; return res
srv=node.create_service(LoadAndRunTree,'/diagnostic/load',callback)
executor=SingleThreadedExecutor();executor.add_node(node)
thread=threading.Thread(target=executor.spin);thread.start()
stop_flood=threading.Event()
payload=''.join(random.Random(42).choices(string.ascii_letters+string.digits,k=65536))
def flood():
    while not stop_flood.wait(.02): pub.publish(String(data=payload))
flood_thread=threading.Thread(target=flood);flood_thread.start()
log=open('/tmp/rosbridge-stress.log','w')
bridge=subprocess.Popen(['/opt/ros/jazzy/lib/rosbridge_server/rosbridge_websocket','--ros-args','-p','port:=7092','-p','write_queue_size:=8','-p','use_compression:=true','-p','call_services_in_new_thread:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try: asyncio.run(run(node,received,stop_flood))
finally:
    stop_flood.set();flood_thread.join(2)
    executor.shutdown(timeout_sec=2);thread.join(2);node.destroy_node();rclpy.shutdown()
    os.killpg(bridge.pid,signal.SIGTERM)
    try: bridge.wait(5)
    except subprocess.TimeoutExpired: os.killpg(bridge.pid,signal.SIGKILL);bridge.wait()
    log.close()
