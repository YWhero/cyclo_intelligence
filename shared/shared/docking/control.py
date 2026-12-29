"""Bounded planar velocity and final confirmation from distinct, fresh observations."""

import math

import numpy as np

from .geometry import check


def check_clear(points, radius, velocity):
    check(0.25 <= radius <= 1.5, 'Configure the measured swept footprint')
    check(len(points) >= 15 and np.isfinite(points).all(), 'No valid scan')
    check(np.min(np.linalg.norm(points, axis=1)) > radius + 0.065, 'Obstacle in docking clearance')
    if np.linalg.norm(velocity[:2]) > 0:
        angles = np.arctan2(points[:, 1], points[:, 0]) - math.atan2(velocity[1], velocity[0])
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        for a in np.linspace(-0.65, 0.65, 7):
            check(np.any(abs(angles - a) < 0.18), 'Missing scan coverage in travel direction')


class Controller:
    def __init__(self, settings):
        check(
            settings['speed'] == 0.10 and settings['yaw_rate'] == 0.10,
            'SG2 requires 0.10 m/s and 0.10 rad/s. Edit / Copy, validate and save a new target',
        )
        self.s = settings
        self.best_error = math.inf
        self.stalled = 0
        self.reset()

    def reset(self):
        self.count = 0
        self.since = None
        self.previous = None
        self.axis = None
        self.duration = 0.0

    def update(self, pose, stamp, stopped, approach):
        check(np.isfinite(pose).all(), 'Invalid pose')
        s = self.s
        distance = np.linalg.norm(pose[:2])
        check(distance <= 0.50 and abs(pose[2]) <= 0.45, 'Outside docking envelope')
        check(not approach or distance > 0.065, 'Final confirmation requires the goal view')
        old = self.previous
        self.previous = (stamp, pose)
        zero = np.zeros(3)
        if old is None or stamp - old[0] > 0.5:
            self.count, self.since = 0, None
            return zero, False
        dt = stamp - old[0]
        check(
            dt > 0
            and np.linalg.norm(pose[:2] - old[1][:2]) < 0.018 + 0.08 * dt
            and abs(pose[2] - old[1][2]) < 0.035 + 0.15 * dt,
            'Discontinuous pose estimate',
        )
        xy_ok = distance <= s['xy_mm'] * 0.001
        yaw_ok = abs(pose[2]) <= math.radians(s['yaw_deg'])
        if not (stopped and xy_ok and yaw_ok):
            self.count, self.since = 0, None
        if xy_ok and yaw_ok:
            if stopped:
                self.count += 1
                if self.since is None:
                    self.since = stamp
                return zero, self.count >= 5 and stamp - self.since >= s['settle_s']
            return zero, False
        if not stopped:
            return zero, False

        # Compare translation plus yaw travel at a 30 cm lever arm, in metres.
        # Stop if five successive steps fail to improve by at least 0.5 mm.
        error = distance + abs(pose[2]) * 0.3
        if error < self.best_error - 0.0005:
            self.best_error, self.stalled = error, 0
        else:
            self.stalled += 1
        check(self.stalled < 5, 'No docking progress. Check steering and base response')

        # A normalized diagonal command would put BOTH components below the
        # SG2 deadband. Finish one axis before changing the wheel alignment.
        prior_axis, prior_duration = self.axis, self.duration
        if xy_ok:
            self.axis = 2
        elif self.axis not in (0, 1) or abs(pose[self.axis]) <= s['xy_mm'] * 0.001 / math.sqrt(2):
            self.axis = int(np.argmax(np.abs(pose[:2])))
        rate = s['yaw_rate'] if self.axis == 2 else s['speed']
        remaining = pose[self.axis]
        cmd = np.zeros(3)
        cmd[self.axis] = math.copysign(rate, remaining)
        # Stop short of the measured correction. Never extend a live command.
        self.duration = min(0.16, 0.65 * abs(remaining) / rate)
        # SG2 can spend ~140 ms reversing the wheels. A zero command resets
        # that sequence. After an ineffective short step, allow a full window
        # on the same axis, never two extended retries in succession.
        if (
            self.stalled and prior_axis == self.axis and 0 < prior_duration < 0.16
            and remaining * old[1][self.axis] > 0
            and abs(remaining) >= abs(old[1][self.axis]) - 0.0005
        ):
            self.duration = 0.16
        return cmd, False
