"""Isolated integration of PR #46 with the actual head LED manager and fake IO."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

assert os.environ.get('ROS_DOMAIN_ID') == '198', 'Run in isolated domain 198'
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from std_srvs.srv import SetBool
from rcl_interfaces.srv import SetParameters
from robotis_interfaces.msg import ControlModeStatus
from dynamixel_interfaces.msg import DynamixelState
from dynamixel_interfaces.srv import SetDataToDxl

root = Path('/workspace/head-led-dev')
models = Path('/root/ros2_ws/install/cyclo_motion_controller_models/share/cyclo_motion_controller_models')
config = (root / 'src/ai_worker/ffw_bringup/config/ffw_sh5_rev1_follower/ffw_sh5_teleoperation.yaml').read_text()
config = config.replace('$(find-pkg-share cyclo_motion_controller_models)', str(models))
(root / 'smoke/teleop.yaml').write_text(config)
robot = ET.parse(models / 'models/ai_worker/ffw_sh5_follower.urdf').getroot()
names = [j.attrib['name'] for j in robot.findall('joint') if j.attrib['type'] in ('revolute', 'prismatic', 'continuous')]
rclpy.init()
node = rclpy.create_node('head_led_smoke_io')
feedback = node.create_publisher(JointState, '/joint_states', 10)
dxl = node.create_publisher(DynamixelState, '/ffw_follower/dxl_state', 10)
leader = node.create_publisher(Empty, '/leader/heartbeat', 10)
leader_on = True
statuses = []
led = {}
led_history = []
qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def on_status(m):
    statuses.append({'source': m.control_source, 'arms': m.active_arms, 'state': m.state, 'message': m.message})
sub = node.create_subscription(ControlModeStatus, '/control/status', on_status, qos)
def on_led(req, res):
    led[req.item_name] = req.item_data
    led_history.append(dict(led))
    return res
service = node.create_service(SetDataToDxl, '/ffw_sensor/set_dxl_data', on_led)
def tick():
    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name = names
    msg.position = [-1.57 if n in ('arm_l_joint4', 'arm_r_joint4') else 0.0 for n in names]
    msg.velocity = [0.0] * len(names)
    feedback.publish(msg)
    dxl.publish(DynamixelState())
    if leader_on:
        leader.publish(Empty())
timer = node.create_timer(.02, tick)
clients = []
processes = []
logs = []
def start(command, filename):
    log = (root / 'smoke' / filename).open('w')
    logs.append(log)
    processes.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT))
def wait(predicate, label, seconds=20):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.01)
        if predicate():
            return
        assert all(p.poll() is None for p in processes), f'Process exited during {label}'
    raise AssertionError(f'Timeout: {label}; latest status={statuses[-1:]}; LED={led}')
def call(typ, name, req):
    c = node.create_client(typ, name)
    clients.append(c)
    wait(c.service_is_ready, name)
    f = c.call_async(req)
    wait(f.done, name + ' response')
    return f.result()
def color(rgb, mode):
    return all(led.get(f'Neopixel_Head_{side}_{component}') == value
               for side in ('Left','Right')
               for component,value in zip(('Red','Green','Blue','Mode'), (*rgb, mode)))
def source(value):
    return statuses and statuses[-1]['source'] == value
result = {}
try:
    start([str(root / 'smoke/build/led_manager')], 'manager.log')
    start([str(root / 'install/cyclo_teleoperation/lib/cyclo_teleoperation/cyclo_teleoperation_node'),
           '--ros-args', '--params-file', str(root / 'smoke/teleop.yaml')], 'cyclo.log')
    wait(lambda: source('model_action') and color((0,255,255), 3), 'model ready before first command')
    assert statuses[-1]['arms'] == 'none'
    result['model_ready_before_first_command'] = True
    assert call(SetBool, '/set_source', SetBool.Request(data=True)).success
    wait(lambda: source('teleop') and color((255,255,255), 3), 'teleop with arms stopped')
    result['teleop_none_breathes_white'] = True
    mark = len(statuses)
    leader_on = False
    wait(lambda: source('model_action') and color((0,255,255), 3), 'leader disconnect handoff')
    transition = statuses[mark:]
    assert any(s['source'] == 'switching' and s['arms'] == 'none' for s in transition)
    result['leader_disconnect_sequence'] = [s['source'] for s in transition]
    leader_on = True
    resumed_at = time.monotonic()
    wait(lambda: time.monotonic() - resumed_at > .2, 'fresh leader heartbeat')
    assert call(SetBool, '/set_source', SetBool.Request(data=True)).success
    wait(lambda: source('teleop'), 'second teleop')
    req = SetParameters.Request(parameters=[Parameter('follower_urdf_path', value='/missing-test-robot.urdf').to_parameter_msg()])
    reply = call(SetParameters, '/cyclo_teleoperation/set_parameters', req)
    assert all(r.successful for r in reply.results), reply
    mark = len(statuses)
    leader_on = False
    wait(lambda: source('none') and statuses[-1]['state'] == ControlModeStatus.STATE_ERROR
         and color((255,0,0), 2), 'failed handoff overrides none color')
    assert statuses[-1]['arms'] == 'none'
    assert statuses[-1]['message']
    result['failed_handoff'] = statuses[-1]
    result['passed'] = True
finally:
    result['statuses'] = statuses
    (root / 'smoke/result.json').write_text(json.dumps(result, indent=2))
    for p in processes:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in processes:
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    for log in logs:
        log.close()
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(result, indent=2))
