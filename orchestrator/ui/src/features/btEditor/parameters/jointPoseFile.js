export const JOINT_POSE_SCHEMA = 'cyclo_joint_control_pose_v1';

const HEAD = ['head_joint1', 'head_joint2'];
const LEFT = Array.from({ length: 7 }, (_, index) => `arm_l_joint${index + 1}`);
const RIGHT = Array.from({ length: 7 }, (_, index) => `arm_r_joint${index + 1}`);
const LEFT_HAND = Array.from({ length: 20 }, (_, index) => `finger_l_joint${index + 1}`);
const RIGHT_HAND = Array.from({ length: 20 }, (_, index) => `finger_r_joint${index + 1}`);
const GROUP_JOINTS = { head: HEAD, lift: ['lift_joint'], arms: [...LEFT, ...RIGHT], hands: [...LEFT_HAND, ...RIGHT_HAND] };
const PARAM_KEYS = new Set([
  'enable_head', 'head_positions', 'enable_lift', 'lift_position',
  'enable_arms', 'left_joint_names', 'left_positions', 'right_joint_names', 'right_positions',
  'enable_hands', 'left_hand_positions', 'right_hand_positions',
]);

const format = (value) => Number(value.toFixed(6)).toString();

export function captureJointControlGroup(group, jointState) {
  const names = GROUP_JOINTS[group];
  if (!names) throw new Error(`Unknown joint group: ${group}`);
  const feedback = new Map();
  (jointState?.name || []).forEach((name, index) => {
    const value = jointState?.position?.[index];
    if (Number.isFinite(value)) feedback.set(name, value);
  });
  const missing = names.filter((name) => !feedback.has(name));
  if (missing.length) throw new Error(`Missing joint feedback: ${missing.join(', ')}`);
  if (group === 'head') return {
    enable_head: 'true', head_positions: names.map((name) => format(feedback.get(name))).join(', '),
  };
  if (group === 'lift') return { enable_lift: 'true', lift_position: format(feedback.get('lift_joint')) };
  if (group === 'hands') return {
    enable_hands: 'true',
    left_hand_positions: LEFT_HAND.map((name) => format(feedback.get(name))).join(', '),
    right_hand_positions: RIGHT_HAND.map((name) => format(feedback.get(name))).join(', '),
  };
  return {
    enable_arms: 'true',
    left_joint_names: LEFT.join(', '),
    left_positions: LEFT.map((name) => format(feedback.get(name))).join(', '),
    right_joint_names: RIGHT.join(', '),
    right_positions: RIGHT.map((name) => format(feedback.get(name))).join(', '),
  };
}

export function captureJointControlPose(jointState) {
  return Object.assign({}, ...Object.keys(GROUP_JOINTS).map((group) => (
    captureJointControlGroup(group, jointState)
  )));
}

export function makeJointPoseFile(params, robotType, capturedAt = new Date().toISOString()) {
  if (!params || !Object.keys(params).length) throw new Error('Capture a pose first');
  const enabled = {
    enable_head: 'head_positions' in params ? 'true' : 'false',
    enable_lift: 'lift_position' in params ? 'true' : 'false',
    enable_arms: 'left_positions' in params && 'right_positions' in params ? 'true' : 'false',
    enable_hands: 'left_hand_positions' in params && 'right_hand_positions' in params ? 'true' : 'false',
  };
  return {
    schema_version: JOINT_POSE_SCHEMA,
    robot_type: robotType,
    captured_at: capturedAt,
    params: { ...enabled, ...Object.fromEntries(Object.entries(params).filter(([key]) => PARAM_KEYS.has(key))) },
  };
}

export function parseJointPoseFile(contents, robotType) {
  let file;
  try { file = JSON.parse(contents); } catch { throw new Error('Invalid JSON pose file'); }
  if (file?.schema_version !== JOINT_POSE_SCHEMA || !file.params || typeof file.params !== 'object'
      || Array.isArray(file.params)) throw new Error('Not a JointControl pose file');
  if (file.robot_type !== robotType) throw new Error(`Pose is for ${file.robot_type || 'unknown robot'}, not ${robotType}`);
  const params = file.params;
  if (!Object.keys(params).length || Object.keys(params).some((key) => !PARAM_KEYS.has(key))) {
    throw new Error('Pose has no supported JointControl fields');
  }
  const validatePositions = (value, count) => {
    if (typeof value !== 'string') return false;
    const parts = value.split(',').map((part) => part.trim());
    return parts.length === count && parts.every((part) => part !== '' && Number.isFinite(Number(part)));
  };
  if (params.enable_head === 'true' && !validatePositions(params.head_positions, 2)) {
    throw new Error('Head pose needs two finite positions');
  }
  if (params.enable_lift === 'true' && !validatePositions(params.lift_position, 1)) {
    throw new Error('Lift pose needs one finite position');
  }
  if (params.enable_arms === 'true') {
    for (const side of ['left', 'right']) {
      const names = params[`${side}_joint_names`];
      const positions = params[`${side}_positions`];
      const expected = side === 'left' ? LEFT : RIGHT;
      if (typeof names !== 'string' || names.split(',').map((name) => name.trim()).join(',') !== expected.join(',')
          || !validatePositions(positions, expected.length)) {
        throw new Error(`${side} arm pose needs seven matching joint names and positions`);
      }
    }
  }
  if (params.enable_hands === 'true' && (
    !validatePositions(params.left_hand_positions, 20)
    || !validatePositions(params.right_hand_positions, 20)
  )) {
    throw new Error('Both hand poses need 20 finite positions');
  }
  if (!['head_positions', 'lift_position', 'left_positions', 'right_positions',
    'left_hand_positions', 'right_hand_positions'].some((key) => key in params)) {
    throw new Error('Pose has no captured positions');
  }
  return {
    enable_head: 'false', enable_lift: 'false', enable_arms: 'false', enable_hands: 'false',
    ...params,
  };
}
