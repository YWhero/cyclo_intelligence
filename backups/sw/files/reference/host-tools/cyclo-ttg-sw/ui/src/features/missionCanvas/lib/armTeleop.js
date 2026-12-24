import { JointTeleopClient } from "./jointTeleop";
import saved from "./armPresets.json";

export const ARM_PRESETS = saved.presets;
const SIDES = [["left", "l"], ["right", "r"]];

export class ArmTeleopClient {
  constructor(ros, now) {
    this.ros = ros;
    this.clients = SIDES.map(([side, suffix]) => {
      const joints = Array.from({ length: 7 }, (_, index) => `arm_${suffix}_joint${index + 1}`);
      return new JointTeleopClient(ros, {
        id: `arm_${suffix}`, label: `${side} arm`,
        topic: `/leader/joint_trajectory_command_broadcaster_${side}/joint_trajectory`,
        controller: `arm_${suffix}_controller`, joints, limits: saved.limits[side],
        directions: {}, axisLabels: joints, goalTolerance: .05,
        positions: (message) => {
          const result = joints.map((joint) => {
            const index = message.name?.indexOf(joint) ?? -1;
            return index >= 0 && message.name.lastIndexOf(joint) === index ? message.position?.[index] : NaN;
          });
          return result.every(Number.isFinite) ? result : null;
        },
        trajectory: (positions) => ({ joint_names: joints, points: [{
          positions: [...positions], velocities: Array(7).fill(0),
          time_from_start: { sec: 0, nanosec: 300000000 },
        }] }),
      }, now);
    });
  }

  snapshot() {
    return {
      reason: this.clients.map((client) => client.blocker()).find(Boolean) || "",
      active: this.clients.every((client) => client.active),
      direction: this.clients.map((client) => client.direction).find(Boolean) || null,
    };
  }

  activate() {
    if (this.snapshot().reason) return false;
    const success = this.clients.every((client) => client.activate());
    if (!success) this.deactivate();
    return success;
  }

  movePose(key) {
    const preset = ARM_PRESETS.find((pose) => pose.key === key);
    if (!preset || !this.snapshot().active || this.snapshot().reason || this.snapshot().direction) return false;
    const targets = [preset.left, preset.right];
    const seconds = Math.max(preset.duration, ...this.clients.flatMap((client, side) =>
      targets[side].map((value, index) => Math.abs(value - client.positions[index]) / .4)));
    for (let i = 0; i < this.clients.length; i += 1) {
      if (!this.clients[i].moveTo(targets[i], seconds, key)) {
        this.deactivate();
        return false;
      }
    }
    return true;
  }

  deactivate() { this.clients.forEach((client) => client.deactivate()); }
  tick() {
    this.clients.forEach((client) => client.tick());
    // A failed or preempted side must not leave the other side moving alone.
    if (this.clients.some((client) => !client.active) && this.clients.some((client) => client.active)) this.deactivate();
  }
  dispose() { this.clients.forEach((client) => client.dispose()); }
}
