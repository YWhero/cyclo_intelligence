"""Stop local command runtimes, park SH5, then deactivate hardware and launches.

Takeover terminates the same-domain A2 leader, Cyclo control runtime and hand
preset producer. The follower controllers remain available for parking actions.
Unmanaged direct command publishers still prevent parking. If takeover or parking
fails, producers are not restarted and no further torque-off steps are attempted.
"""
import argparse
import fcntl
import math
import os
import signal
import time
from pathlib import Path

import yaml
from ffw_bringup.bringdown_navigation import stop_navigation


class MergeScopes(yaml.SafeLoader):
    """ROS parameter files may repeat the /** scope; preserve all nodes."""


def _mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        value = loader.construct_object(value_node, deep=True)
        if key == '/**' and key in result:
            result[key].update(value)
        elif key in result:
            raise ValueError(f'Duplicate key: {key}')
        else:
            result[key] = value
    return result


MergeScopes.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def plan(path):
    nodes = yaml.load(Path(path).read_text(), Loader=MergeScopes)['/**']
    # Bringup runs these in parallel. Reverse each trajectory, preserving
    # paired arms in the same stage. Steering/drive is stopped, never reversed.
    parts = ('arm_l', 'arm_r', 'head', 'lift', 'hand_l', 'hand_r')
    configs = [nodes[p + '_joint_trajectory_executor']['ros__parameters'] for p in parts]
    stages = []
    for index in range(max(len(c['step_names']) for c in configs)):
        stage = []
        for part, c in zip(parts, configs):
            steps = list(reversed(c['step_names']))
            if index < len(steps):
                positions = c[steps[index]]
                if len(positions) != len(c['joint_names']) or not all(math.isfinite(v) for v in positions):
                    raise ValueError(f'Invalid trajectory: {part}')
                stage.append((part, c['joint_names'], positions, float(c['duration'])))
        stages.append(stage)
    stages.append([(p, configs[i]['joint_names'], [0.0] * 7, 5.0)
                   for i, p in enumerate(parts[:2])])
    return stages


LAUNCH_FILES = {'ffw_sh5_follower_ai.launch.py', 'ffw_a2_leader_ai.launch.py',
                'camera_zed.launch.py'}


def target_launch(argv):
    # Match token boundaries, not shell command strings or grep output.
    for index, token in enumerate(argv):
        if (Path(token).name == 'ros2' and
                argv[index + 1:index + 3] == ['launch', 'ffw_bringup'] and
                len(argv) > index + 3 and argv[index + 3] in LAUNCH_FILES):
            return argv[index + 3]
    return None


def process_snapshot():
    processes = {}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            # comm can contain spaces/parentheses; starttime is field 22.
            stat = (path / 'stat').read_text().rsplit(')', 1)[1].split()
            argv = (path / 'cmdline').read_bytes().decode().rstrip('\0').split('\0')
            if stat[0] != 'Z':
                processes[int(path.name)] = (int(stat[1]), stat[19], argv)
        except (OSError, ValueError, UnicodeError):
            continue
    return processes


def same_domain(pid, domain):
    try:
        entries = (Path('/proc') / str(pid) / 'environ').read_bytes().split(b'\0')
        environment = dict(entry.split(b'=', 1) for entry in entries if b'=' in entry)
        return int(environment.get(b'ROS_DOMAIN_ID', b'0')) == domain
    except (OSError, ValueError):
        return False


def command_producer(argv):
    """Only stop known local command runtimes, never the follower controller manager."""
    if target_launch(argv) == 'ffw_a2_leader_ai.launch.py':
        return True
    # USB task pedals also retain direct arm/hand command publishers.
    if (argv and Path(argv[0]).name.startswith('python') and
            argv[1:3] == ['-m', 'ffw_bringup.usb_task_pedals']):
        return True
    executables = (
        '/lib/cyclo_teleoperation/cyclo_teleoperation_node',
        '/lib/ffw_preset_controller/hand_preset_controller',
    )
    # Only executable/interpreter-script positions, not arbitrary ROS arguments.
    candidates = argv[:2] if argv and Path(argv[0]).name.startswith('python') else argv[:1]
    return any(token.endswith(suffix) for token in candidates for suffix in executables)


def capture_launches(domain):
    processes = process_snapshot()
    roots = {pid: info[1] for pid, info in processes.items()
             if target_launch(info[2]) and same_domain(pid, domain)}
    return roots


def capture_command_producers(domain):
    return {pid: info[1] for pid, info in process_snapshot().items()
            if command_producer(info[2]) and same_domain(pid, domain)}


def stop_launches(roots, timeout=25):
    """ROS launch handles SIGINT by shutting down its own children gracefully."""
    processes = process_snapshot()
    live_roots = {pid for pid, start in roots.items()
                  if pid in processes and processes[pid][1] == start}
    owned = set(live_roots)
    while True:
        descendants = {pid for pid, info in processes.items() if info[0] in owned}
        expanded = owned | descendants
        if expanded == owned:
            break
        owned = expanded
    identities = {pid: processes[pid][1] for pid in owned}
    for pid in live_roots:
        # Revalidate identity immediately before signalling to avoid stale PIDs.
        current = process_snapshot().get(pid)
        if current and current[1] == roots[pid]:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + timeout
    while identities:
        current = process_snapshot()
        identities = {pid: start for pid, start in identities.items()
                      if pid in current and current[pid][1] == start}
        if not identities:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Process shutdown timed out; processes remain: {list(identities)}')
        time.sleep(.2)


def acquire_parking_control(domain, spin_once, check_commands, log, timeout=8):
    stop_navigation(domain, process_snapshot, same_domain, stop_launches, log)
    producers = capture_command_producers(domain)
    log(f'Taking parking control; stopping command producers: {list(producers)}')
    stop_launches(producers)
    # Discovery may retain endpoints briefly after process shutdown.
    deadline = time.monotonic() + timeout
    while True:
        spin_once()
        try:
            check_commands()
            break
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise
    if capture_command_producers(domain):
        raise RuntimeError('A command runtime restarted during bringdown takeover')
    log('Parking control acquired; leader/external runtime outputs stopped.')


def parking_feedback_valid(stage, latest):
    # Hands still receive parking actions, but their final position error must
    # not prevent shutdown. Keep arm/head/lift checks independent of hand poses.
    return all(
        math.isfinite(latest.get(j, float('nan'))) and
        abs(latest[j] - target) <= (.02 if part == 'lift' else .1)
        for part, names, positions, _ in stage if part not in ('hand_l', 'hand_r')
        for j, target in zip(names, positions)
    )


def execute(stages):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
    from controller_manager_msgs.srv import SwitchController, SetHardwareComponentState
    from lifecycle_msgs.msg import State
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    from std_msgs.msg import Bool

    rclpy.init()
    n = rclpy.create_node('ffw_sh5_bringdown')
    goals = []
    latest = {}
    last_seen = [0.0]
    exclusive_control = [False]
    model_paused = [False]
    model_restarted = [False]
    paused_model_publishers = set()
    interrupt_active = [False]
    interrupt = n.create_publisher(Bool, '/control/bringdown_active', 1)
    interrupt_timer = n.create_timer(.2, lambda: interrupt.publish(Bool(data=interrupt_active[0])))
    n.create_subscription(Bool, '/control/bringdown_ready',
                          lambda msg: model_paused.__setitem__(0, bool(msg.data)), 1)
    n.create_subscription(Bool, '/control/model_active',
                          lambda msg: model_restarted.__setitem__(0, bool(msg.data)), 1)

    def receive(msg):
        latest.update(zip(msg.name, msg.position))
        last_seen[0] = time.monotonic()

    n.create_subscription(JointState, '/joint_states', receive, qos_profile_sensor_data)

    def wait(future, seconds=10):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=.1)
            if exclusive_control[0]:
                no_other_commands()
        if not future.done():
            raise RuntimeError('Operation timed out; outcome unknown. No further shutdown steps sent.')
        return future.result()

    def call(kind, name, request=None):
        c = n.create_client(kind, '/controller_manager/' + name)
        try:
            if not c.wait_for_service(timeout_sec=5):
                raise RuntimeError(f'Service unavailable: {name}')
            return wait(c.call_async(request or kind.Request()))
        finally:
            n.destroy_client(c)

    def no_other_commands():
        if exclusive_control[0] and model_restarted[0]:
            raise RuntimeError('Inference resumed during bringdown; parking cancelled')
        # Discover actual remapped inputs, rather than assuming controller topic names.
        for topic, types in n.get_topic_names_and_types():
            if 'trajectory_msgs/msg/JointTrajectory' not in types and 'cmd_vel' not in topic:
                continue
            publishers = n.get_publishers_info_by_topic(topic)
            # Acknowledged PAUSE retains SDK publisher endpoints, but its control
            # loop no longer writes. New/unmanaged publishers remain an error.
            publishers = [p for p in publishers if bytes(p.endpoint_gid) not in paused_model_publishers]
            subscribers = n.get_subscriptions_info_by_topic(topic)
            if publishers and any(s.node_namespace == '/' and
                                  s.node_name.endswith('_controller') for s in subscribers):
                names = ', '.join(sorted({p.node_namespace.rstrip('/') + '/' + p.node_name
                                          for p in publishers}))
                raise RuntimeError(f'Stop command publisher(s) before bringdown: {topic} [{names}]')

    def deactivate(names):
        if names:
            req = SwitchController.Request(deactivate_controllers=names, strictness=2,
                                           timeout=Duration(sec=5))
            if not call(SwitchController, 'switch_controller', req).ok:
                raise RuntimeError('Controller deactivation failed')

    try:
        # Discovery grace period also obtains real feedback before movement.
        until = time.monotonic() + 3
        while time.monotonic() < until:
            rclpy.spin_once(n, timeout_sec=.1)
        domain = n.context.get_domain_id()
        launches = capture_launches(domain)
        controllers = call(ListControllers, 'list_controllers').controller
        active = [c.name for c in controllers if c.state == 'active']
        required = {p + '_controller' for stage in stages for p, *_ in stage}
        if not required.issubset(active):
            raise RuntimeError(f'Required controllers inactive: {required - set(active)}')
        hardware = call(ListHardwareComponents, 'list_hardware_components').component
        expected = {'ffw_sh5_follower', 'ffw_sh5_base', 'ffw_sh5_sensor'}
        if {h.name for h in hardware} != expected:
            raise RuntimeError('This command supports the SH5 follower hardware only')
        if any(h.state.id != State.PRIMARY_STATE_ACTIVE for h in hardware):
            raise RuntimeError('Hardware is not fully active')
        joints = {j for stage in stages for _, names, _, _ in stage for j in names}
        if (not joints.issubset(latest) or time.monotonic() - last_seen[0] > 1
                or any(not math.isfinite(latest[j]) for j in joints if j in latest)):
            raise RuntimeError('Missing/stale joint feedback')
        clients = {}
        for part in required:
            c = ActionClient(n, FollowJointTrajectory, '/' + part + '/follow_joint_trajectory')
            if not c.wait_for_server(timeout_sec=5):
                raise RuntimeError(f'Action unavailable: {part}')
            clients[part] = c
        # Toggle off all UI teleop panels and pause the managed model before parking.
        interrupt_active[0] = True
        interrupt.publish(Bool(data=True))
        deadline = time.monotonic() + 15
        needs_ack = n.count_subscribers('/control/bringdown_active') > 0
        while needs_ack and (not model_paused[0] or model_restarted[0]):
            rclpy.spin_once(n, timeout_sec=.1)
            if time.monotonic() >= deadline:
                raise RuntimeError('Inference did not acknowledge bringdown PAUSE; torque retained')
        if model_paused[0]:
            for topic, types in n.get_topic_names_and_types():
                if 'trajectory_msgs/msg/JointTrajectory' in types or 'cmd_vel' in topic:
                    for endpoint in n.get_publishers_info_by_topic(topic):
                        if endpoint.node_name.startswith('zenoh_publisher_'):
                            paused_model_publishers.add(bytes(endpoint.endpoint_gid))
        # Stop output producers, not the follower launch/controller manager.
        # In particular, model_action is not an output-off state: external commands
        # can still be relayed by Cyclo. Terminating its runtime closes that path.
        acquire_parking_control(domain, lambda: rclpy.spin_once(n, timeout_sec=.1),
                                no_other_commands, n.get_logger().info)
        exclusive_control[0] = True
        # No reverse wheel motion. Stop the base before parking the upper body.
        deactivate([c for c in active if c in ('swerve_drive_controller',
                                             'swerve_steering_initial_position_controller')])
        for index, stage in enumerate(stages):
            no_other_commands()
            n.get_logger().info(f'Parking stage {index + 1}/{len(stages)}')
            goals.clear()
            for part, names, positions, duration in stage:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = names
                goal.trajectory.points = [JointTrajectoryPoint(
                    positions=[float(x) for x in positions], velocities=[0.0] * len(names),
                    time_from_start=Duration(sec=int(duration)))]
                handle = wait(clients[part + '_controller'].send_goal_async(goal))
                if not handle.accepted:
                    raise RuntimeError(f'Goal rejected: {part}')
                goals.append(handle)
            for handle in goals:
                result = wait(handle.get_result_async(), max(x[3] for x in stage) + 10)
                if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
                    raise RuntimeError('Parking failed; controllers and torque retained')
            until = time.monotonic() + 1
            while time.monotonic() < until:
                rclpy.spin_once(n, timeout_sec=.1)
                no_other_commands()
            if time.monotonic() - last_seen[0] > 1 or not parking_feedback_valid(stage, latest):
                raise RuntimeError('Parking feedback outside tolerance; torque retained')
        # Controllers first, then per-component lifecycle. Do not use the shared
        # SetBool torque service: base and follower advertise the same name.
        active = [c.name for c in call(ListControllers, 'list_controllers').controller
                  if c.state == 'active']
        deactivate(active)
        for name in ('ffw_sh5_base', 'ffw_sh5_sensor', 'ffw_sh5_follower'):
            response = call(SetHardwareComponentState, 'set_hardware_component_state',
                            SetHardwareComponentState.Request(
                                name=name, target_state=State(id=State.PRIMARY_STATE_INACTIVE)))
            if not response.ok or response.state.id != State.PRIMARY_STATE_INACTIVE:
                raise RuntimeError(f'Hardware deactivation failed: {name}; shutdown is partial')
        n.get_logger().info('Parked; controllers inactive; hardware torque-off hooks completed.')
        stop_launches(launches)
        n.get_logger().info('Follower/A2 leader launches and their captured children stopped.')
    except BaseException as exc:
        n.get_logger().error(f'Bringdown stopped: {exc}')
        # Permit cancellation even if a competing publisher caused the failure.
        exclusive_control[0] = False
        for handle in goals:
            try:
                wait(handle.cancel_goal_async(), 2)
            except Exception:
                pass
        raise
    finally:
        interrupt_active[0] = False
        interrupt.publish(Bool(data=False))
        # Give the orchestrator a chance to receive release before destroying the writer.
        for _ in range(3):
            rclpy.spin_once(n, timeout_sec=.05)
        n.destroy_timer(interrupt_timer)
        n.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Move robot and disable hardware')
    args = parser.parse_args()
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('ffw_bringup')) / 'config/ffw_sh5_rev1_follower/ffw_sh5_follower_initial_positions.yaml'
    stages = plan(path)
    if not args.execute:
        for i, stage in enumerate(stages):
            print(f'Stage {i + 1}: {stage}')
        print('Execution first stops local leader/Cyclo/hand command runtimes, then parks, '
              'deactivates controllers/hardware and stops the captured launches. Use --execute to run.')
        return
    # Prevent concurrent bringdown commands in this container.
    with open('/tmp/ffw_sh5_bringdown.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        execute(stages)
