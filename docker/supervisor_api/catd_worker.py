"""One read-only SH5 observer for every inference backend in the SW workspace."""
from collections import deque
from pathlib import Path
from threading import RLock, Thread
import json
import logging
import os
import socketserver
import time

import numpy as np

import catd_inputs as inputs
from catd_inputs import BUNDLE_SHA
from catd_stream import ENABLED, SOCKET

MODES = ('g2_l2_urdf', 'catd_l2', 'nogate', 'lptn')
ANCHORS = ('zero_anchored', 'cold_recenter')
BUNDLE = Path(os.environ.get('CYCLO_CATD_BUNDLE', '/workspace/model/catd/task1059_catd_frontend_v2.pt'))
log = logging.getLogger('catd')


class Observer:
    def __init__(self, bundle):
        self.bundle = bundle
        self.filter = None
        self.lock = RLock()
        self.enabled = False
        self.mode, self.anchor = MODES[0], ANCHORS[0]
        self.reset_on_policy_start = False
        self.samples = {}
        self.errors = {}
        self.last_tick = self.last_wall = None
        self.history = deque(maxlen=256)
        self.trace = {}
        self.bad_messages = 0

    def load(self):
        if self.filter is not None:
            return
        from catd_filter import OnlineCATDv2Filter
        self.filter = OnlineCATDv2Filter(self.bundle)
        cold = self.filter.b_cold
        # Robust upper fence removes the two isolated high taxels in v2.
        q1, q3 = np.percentile(cold, [25, 75])
        self.cold = np.where(cold > q3 + 1.5 * (q3 - q1), np.median(cold), cold)

    def receive(self, key, arrival, decode):
        try:
            if key in self.samples and arrival < self.samples[key][0]:
                raise ValueError('monotonic arrival clock regressed')
            value = decode()
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            if self.errors.get(key) != str(exc):
                log.warning('CATD rejected %s: %s', key, exc)
            self.errors[key] = str(exc)
            self.bad_messages += 1
            value = None
        else:
            self.errors.pop(key, None)
        self.samples[key] = (arrival, value)

    def reset(self):
        f = self.filter
        if f is None:
            return
        f.b = f.T_m = f.T_tip = f.I_pred = None
        f.v.fill(0)
        f.gf.fill(0)
        f.buf.clear()
        self.history.clear()
        self.trace = {}

    def configure(self, enabled, mode, anchor, reset_on_policy_start):
        if mode not in MODES or anchor not in ANCHORS:
            raise ValueError('invalid CATD mode or anchor')
        if enabled:
            self.load()
        if self.mode != mode:
            self.reset()
        if (self.enabled, self.anchor) != (enabled, anchor):
            self.history.clear()
            self.trace = {}
            if self.filter is not None:
                self.filter.buf.clear()
        self.enabled, self.mode, self.anchor = enabled, mode, anchor
        if self.filter is not None:
            self.filter.mode = mode
        self.reset_on_policy_start = reset_on_policy_start
        if not enabled:
            ENABLED.unlink(missing_ok=True)

    def tick(self, now, wall):
        f = self.filter
        regressed = self.last_tick is not None and (now < self.last_tick or wall < self.last_wall)
        self.last_tick, self.last_wall = now, wall
        if regressed:
            self.samples.clear()
            self.history.clear()
            self.errors['clock'] = 'tick clock regressed'
            log.warning('CATD tick clock regressed')
        else:
            self.errors.pop('clock', None)
        def sample(key, limit):
            stamp, value = self.samples.get(key, (None, None))
            age = (now - stamp) if stamp is not None else None
            return (value if age is not None and 0 <= age <= limit else None,
                    age * 1000 if age is not None else None)
        state, sa = sample('state', .030)
        p, pa = sample('pressure', .030)
        cmd, ca = sample('reference', .150)
        source = 'controller_reference' if cmd is not None else None
        if cmd is None:
            points, ca = sample('command', .150)
            cmd = next((v for due, v in reversed(points or ()) if due <= now), None)
            source = 'issued_trajectory' if cmd is not None else None
        for key in ('reference', 'command'):
            if key in self.errors and key in self.samples and now - self.samples[key][0] <= .150:
                cmd, source = None, None
        temp = state[3] if state is not None else None
        current = state[2] if state is not None else None
        locked = state is None or cmd is None or (self.mode == 'lptn' and temp is None)
        positive = policy = None
        if not self.enabled:
            positive = None
            policy = p
        elif locked or p is None:
            f.I_pred = None
            f.gf.fill(0)
            f.buf.clear()
        if self.enabled and p is not None:
            if not locked:
                positive = f.step(state[0], state[1], cmd, current, temp, p)
            elif f.b is not None:
                positive = np.maximum(p - f.b, 0).astype(np.float32)
            if positive is not None:
                policy = positive if self.anchor == ANCHORS[0] else np.clip(positive + self.cold, 0, 255)
                observed = self.samples['pressure'][0]
                self.history.append((now, wall, policy, observed, wall - (now - observed)))
        elif self.enabled and self.history:
            _, _, policy, observed, observed_wall = self.history[-1]
            # The observer is ticking, but no pressure arrived. Hold the last
            # output and propagate its original age to policy freshness checks.
            self.history.append((now, wall, policy, observed, observed_wall))
            positive = self.trace.get('positive_counts')
        def array(value):
            return value.tolist() if isinstance(value, np.ndarray) else value
        predicted = f.I_pred if self.enabled else None
        last_pressure = self.samples.get('pressure', (None, None))[1]
        self.trace = dict(catd_enabled=self.enabled, catd_mode=self.mode, catd_anchor=self.anchor,
                          bundle_sha256=BUNDLE_SHA, p_raw=array(last_pressure), positive_counts=array(positive),
                          policy_tactile=array(policy), I_obs=array(current), I_pred=array(predicted),
                          residual=array(current - predicted if predicted is not None else None),
                          gf=array(f.gf) if self.enabled else None, b=array(f.b) if self.enabled else None,
                          v=array(f.v) if self.enabled else None, temp=array(temp),
                          tick_ts_monotonic=now, state_age_ms=sa, cmd_age_ms=ca, cmd_source=source, pressure_age_ms=pa,
                          locked_by_stale=locked or p is None, stale_pressure=p is None,
                          errors=dict(self.errors), rejected_frames=self.bad_messages,
                          filter_latency_ms=(time.monotonic() - now) * 1000)
        return self.trace

    def status(self):
        f = self.filter
        return dict(enabled=self.enabled, mode=self.mode, anchor=self.anchor,
                    reset_on_policy_start=self.reset_on_policy_start,
                    cold_anchor_nonzero=int(np.count_nonzero(self.cold)) if f is not None else None,
                    gf=f.gf.tolist() if f is not None else [],
                    mean_b=float(f.b.mean()) if f is not None and f.b is not None else None,
                    ready=bool(self.history), stale=self.trace.get('locked_by_stale', True),
                    latency_ms=self.trace.get('filter_latency_ms'), errors=dict(self.errors))

    def read(self, targets, clock):
        if not self.enabled:
            return {'off': True}
        if not self.history or not 0 <= time.monotonic() - self.history[-1][0] <= .035:
            raise ValueError('CATD is waiting for fresh right-hand pressure and an initialized baseline')
        index = {'monotonic': 0, 'wall': 1}[clock]
        times = np.array([s[index] for s in self.history])
        if targets is None:
            targets = times[-1:]
        targets = np.asarray(targets, dtype=np.float64)
        if targets.ndim != 1 or not 1 <= len(targets) <= 64 or not np.isfinite(targets).all():
            raise ValueError('invalid CATD sample times')
        indices = times.searchsorted(targets, side='right') - 1
        if (np.any(np.diff(times) <= 0) or np.any(indices < 0)
                or np.any(targets - times[indices] > .035)):
            raise ValueError('CATD causal history is warming up or has a gap')
        return dict(frames=[self.history[i][2].tolist() for i in indices], stamps=[self.history[i][index + 3] for i in indices],
                    stale_pressure=self.trace.get('stale_pressure', True))

    def handle(self, request):
        op = request['op']
        warm = False
        with self.lock:
            if op == 'read':
                return self.read(request.get('targets'), request.get('clock', 'monotonic'))
            if op == 'configure':
                self.configure(**request['config'])
                warm = self.enabled and not ENABLED.exists()
            elif op == 'reset' or (op == 'start' and self.enabled and self.reset_on_policy_start):
                self.reset()
                warm = self.enabled
            elif op not in ('status', 'start'):
                raise ValueError('invalid CATD request')
        if warm:
            # A running history policy must see one coordinate system across
            # its whole 18-step window as soon as the switch is acknowledged.
            deadline = time.monotonic() + 1.2
            while time.monotonic() < deadline:
                with self.lock:
                    if self.history and self.history[-1][0] - self.history[0][0] >= .70:
                        break
                time.sleep(.01)
        with self.lock:
            if op == 'configure' and self.enabled:
                # Missing input after warm-up leaves ON reads fail-closed.
                ENABLED.touch()
            return self.status()


def run():
    import rclpy
    from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from robotis_interfaces.msg import HandPressures
    from trajectory_msgs.msg import JointTrajectory
    from std_msgs.msg import String

    observer = Observer(BUNDLE)
    rclpy.init()
    node = rclpy.create_node('cyclo_catd_observer')
    pub = node.create_publisher(String, '/inference/catd/trace', 10)

    sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    def subscribe(key, cls, topic, decode):
        def callback(msg):
            now = time.monotonic()
            observer.receive(key, now, lambda: decode(msg, now))
        node.create_subscription(cls, topic, callback, sensor_qos)

    subscribe('state', DynamicJointState, '/dynamic_joint_states', lambda m, _: inputs.state(m))
    subscribe('pressure', HandPressures, '/right_hand/finger_pressures', lambda m, _: inputs.pressure(m))
    subscribe('reference', JointTrajectoryControllerState, '/hand_r_controller/controller_state',
              lambda m, _: inputs.positions(m.joint_names, m.reference.positions))
    subscribe('command', JointTrajectory, '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory',
              lambda m, now: inputs.trajectory(m, node.get_clock().now().nanoseconds / 1e9, now))

    parent = int(os.environ.get('CYCLO_CATD_PARENT_PID', os.getppid()))

    def tick():
        if os.getppid() != parent:
            rclpy.try_shutdown()
            return
        with observer.lock:
            if not observer.enabled and not pub.get_subscription_count():
                return
            trace = observer.tick(time.monotonic(), time.time())
        if pub.get_subscription_count():
            pub.publish(String(data=json.dumps(trace, allow_nan=False, separators=(',', ':'))))
    node.create_timer(.01, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(1)
            try:
                result = observer.handle(json.loads(self.rfile.readline(16384)))
            except (ValueError, RuntimeError, KeyError, TypeError, OSError) as exc:
                result = {'error': str(exc)}
            self.wfile.write(json.dumps(result, allow_nan=False).encode() + b'\n')

    SOCKET.unlink(missing_ok=True)
    with socketserver.UnixStreamServer(str(SOCKET), Handler) as server:
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            rclpy.spin(node)
        except Exception:
            if rclpy.ok():
                raise
        finally:
            server.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    run()
