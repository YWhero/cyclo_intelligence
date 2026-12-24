// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0.
import { JointTeleopClient } from "./jointTeleop";

// SG2 follower launch remaps head_controller/joint_trajectory to this topic.
export const HEAD_TOPIC = "/leader/joystick_controller_left/joint_trajectory";
export const HEAD_COMMAND_TOPIC = HEAD_TOPIC;
export const HEAD_JOINTS = ["head_joint1", "head_joint2"];
// UI operating bounds. Pitch upper bound includes the measured SH5 maintenance posture.
export const HEAD_LIMITS = [[-0.2317, 0.87], [-0.35, 0.35]];
export const HEAD_DIRECTIONS = {
  up: [0, -1], down: [0, 1], left: [1, 1], right: [1, -1],
};
const STEP_RAD = 0.015;
const LIMIT_MARGIN_RAD = 0.01;
// Shared Max Down pitch target for Mapping and Run controls.
const MAX_DOWN_PITCH_RAD = 0.68;

export function headPositions(message) {
  if (!Array.isArray(message?.name) || !Array.isArray(message?.position)) return null;
  const values = HEAD_JOINTS.map((joint) => {
    const index = message.name.indexOf(joint);
    return index >= 0 && message.name.lastIndexOf(joint) === index ? message.position[index] : NaN;
  });
  return values.every(Number.isFinite) ? values : null;
}

export function headTrajectory(positions, direction) {
  const target = [...positions];
  if (direction) {
    const [axis, sign] = HEAD_DIRECTIONS[direction];
    const [min, max] = HEAD_LIMITS[axis];
    // Never reverse direction when starting inside the margin at a limit.
    target[axis] = sign > 0
      ? Math.max(target[axis], Math.min(max - LIMIT_MARGIN_RAD, target[axis] + STEP_RAD))
      : Math.min(target[axis], Math.max(min + LIMIT_MARGIN_RAD, target[axis] - STEP_RAD));
  }
  return {
    joint_names: HEAD_JOINTS,
    points: [{ positions: target, velocities: [0, 0], time_from_start: { sec: 0, nanosec: 300000000 } }],
  };
}

export class HeadTeleopClient extends JointTeleopClient {
  constructor(ros, now) {
    super(ros, {
      id: "head", label: "Head", topic: HEAD_COMMAND_TOPIC,
      commandTopic: HEAD_TOPIC, ignoredCommandFrames: ["leader_joystick_controller"],
      controller: "head_controller",
      joints: HEAD_JOINTS, goalTolerance: .01,
      limits: HEAD_LIMITS, directions: HEAD_DIRECTIONS, axisLabels: ["Pitch", "Yaw"],
      positions: headPositions, trajectory: headTrajectory,
    }, now);
  }

  moveMax(direction) {
    if (!this.positions || !["up", "down"].includes(direction)) return false;
    const target = [...this.positions];
    target[0] = direction === "up"
      ? Math.min(target[0], HEAD_LIMITS[0][0] + LIMIT_MARGIN_RAD)
      : Math.min(MAX_DOWN_PITCH_RAD, HEAD_LIMITS[0][1] - LIMIT_MARGIN_RAD);
    return this.moveTo(target, Math.max(.3, Math.abs(target[0] - this.positions[0]) / .2), `max-${direction}`);
  }
}
