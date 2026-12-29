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
        self.s = settings
        self.previous = None
        self.reset()

    def reset(self):
        self.count = 0
        self.since = None
        self.previous = None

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
        cmd = zero.copy()
        if not xy_ok:
            speed = min(s['speed'], 0.025 if approach else 0.05, max(0.012, distance * 0.8))
            cmd[:2] = pose[:2] * (speed / distance)
        if not yaw_ok:
            cmd[2] = np.clip(pose[2], -s['yaw_rate'], s['yaw_rate'])
        return cmd, False
