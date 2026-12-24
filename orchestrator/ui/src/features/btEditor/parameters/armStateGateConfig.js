// Constructor defaults for the optional observer mode. Existing nodes continue
// to use joint_pose/both unless the user explicitly selects another mode.
export const ARM_GATE_DISTANCE_MODES = ['hand_mount_distance', 'thumb_motor_distance'];

export const ARM_GATE_MODES = ['joint_pose', 'height_and_hand', 'height_only', ...ARM_GATE_DISTANCE_MODES, 'ttg'];

export const ARM_STATE_GATE_PORTS = [
  { name: 'ttg_threshold_sec', type: 'number', default: '1' },
  { name: 'condition_mode', type: 'string', default: 'joint_pose' },
  { name: 'arm_side', type: 'string', default: 'both' },
  { name: 'height_reference_frame', type: 'string', default: 'base_link' },
  { name: 'left_hand_frame', type: 'string', default: 'end_effector_l_link' },
  { name: 'right_hand_frame', type: 'string', default: 'end_effector_r_link' },
  { name: 'height_min_m', type: 'number', default: '0' },
  { name: 'require_work_visit', type: 'bool', default: 'true' },
  { name: 'work_height_max_m', type: 'number', default: '0' },
  ...['left', 'right'].flatMap((side) => [
    { name: `${side}_hand_joints`, type: 'string', default: '' },
    { name: `${side}_hand_min_positions`, type: 'string', default: '' },
    { name: `${side}_hand_max_positions`, type: 'string', default: '' },
  ]),
  { name: 'hold_sec', type: 'number', default: '0' },
  { name: 'feedback_timeout_sec', type: 'number', default: '1' },
  { name: 'left_hand_target_positions', type: 'string', default: '' },
  { name: 'right_hand_target_positions', type: 'string', default: '' },
  { name: 'hand_threshold', type: 'number', default: '0.25' },
  { name: 'start_delay_sec', type: 'number', default: '0' },
  { name: 'distance_target_m', type: 'number', default: '0.3' },
  { name: 'distance_tolerance_m', type: 'number', default: '0.03' },
  { name: 'distance_rule', type: 'string', default: 'within_tolerance' },
  { name: 'left_thumb_frame', type: 'string', default: 'finger_l_link4' },
  { name: 'right_thumb_frame', type: 'string', default: 'finger_r_link4' },
];

export const ARM_STATE_GATE_DEFAULTS = Object.fromEntries(
  ARM_STATE_GATE_PORTS.map(({ name, default: value }) => [name, value]),
);

export function armStateGateParams(params = {}, robotType = '') {
  const result = { joint_threshold: '0.01', timeout_sec: '0', ...ARM_STATE_GATE_DEFAULTS, ...params };
  if (params.ttg_threshold_frames != null && params.ttg_threshold_sec == null) {
    // A standalone legacy gate carries no rate. Don't guess its seconds limit.
    result.ttg_threshold_sec = '';
  }
  if (String(robotType).toLowerCase().includes('sh5')) {
    for (const [side, short] of [['left', 'l'], ['right', 'r']]) {
      const key = `${side}_hand_frame`;
      if (!result[key] || result[key] === `end_effector_${short}_link`) result[key] = `hx5_d20_${side}_base`;
    }
  }
  return result;
}

export function defaultGraspJoints(robotType, side) {
  const short = side === 'right' ? 'r' : 'l';
  if (String(robotType).toLowerCase().includes('sh5')) {
    return [6, 10, 14, 18].map((index) => `finger_${short}_joint${index}`).join(', ');
  }
  return '';
}

const parts = (value) => String(value || '').split(',').map((part) => part.trim()).filter(Boolean);

export function captureHandRange(namesValue, jointState, margin) {
  const names = parts(namesValue);
  if (!names.length) throw new Error('Select the hand joints to observe first.');
  if (!Number.isFinite(margin) || margin < 0) throw new Error('Capture margin must be nonnegative.');
  const feedback = new Map((jointState?.name || []).map((name, index) => [name, jointState.position?.[index]]));
  const values = names.map((name) => {
    const value = feedback.get(name);
    if (!Number.isFinite(value)) throw new Error(`Missing hand feedback: ${name}`);
    return value;
  });
  const format = (value) => Number(value.toFixed(6)).toString();
  return {
    min: values.map((value) => format(value - margin)).join(', '),
    max: values.map((value) => format(value + margin)).join(', '),
  };
}

export function captureJointTargets(namesValue, jointState) {
  return captureHandRange(namesValue, jointState, 0).min;
}

export function ttgGateProblem(p) {
  if (p.condition_mode !== 'ttg') return '';
  const seconds = p.ttg_threshold_sec;
  if (String(seconds).trim() === '' || !Number.isFinite(Number(seconds)) || Number(seconds) < 0) {
    return 'Set a nonnegative TTG threshold in seconds.';
  }
  if (!Number.isFinite(Number(p.feedback_timeout_sec)) || Number(p.feedback_timeout_sec) <= 0) {
    return 'Maximum prediction age must be positive.';
  }
  return '';
}

export function distanceGateProblem(params) {
  const p = { ...ARM_STATE_GATE_DEFAULTS, ...params };
  if (!ARM_GATE_DISTANCE_MODES.includes(p.condition_mode)) return '';
  if (!['within_tolerance', 'at_most', 'at_least'].includes(p.distance_rule)) return 'Select a valid distance rule.';
  for (const key of ['distance_target_m', 'distance_tolerance_m']) {
    if (String(p[key]).trim() === '' || !Number.isFinite(Number(p[key])) || Number(p[key]) < 0) return `${key} must be a nonnegative number in metres.`;
  }
  const suffix = p.condition_mode === 'hand_mount_distance' ? 'hand_frame' : 'thumb_frame';
  if (!String(p[`left_${suffix}`] || '').trim() || !String(p[`right_${suffix}`] || '').trim()
      || p[`left_${suffix}`] === p[`right_${suffix}`]) return 'Set two different distance frames.';
  return '';
}

export function heightGateProblem(params) {
  const p = { ...ARM_STATE_GATE_DEFAULTS, ...params };
  if (!['height_and_hand', 'height_only'].includes(p.condition_mode)) return '';
  if (!Number.isFinite(Number(p.height_min_m))) return 'Enter a finite finish height.';
  if (p.condition_mode === 'height_only') return '';
  if ((p.require_work_visit === true || p.require_work_visit === 'true')
      && !(Number(p.work_height_max_m) < Number(p.height_min_m))) {
    return 'Work height must be lower than finish height.';
  }
  for (const side of p.arm_side === 'both' ? ['left', 'right'] : [p.arm_side]) {
    const names = parts(p[`${side}_hand_joints`]);
    const targets = parts(p[`${side}_hand_target_positions`]);
    if (targets.length) {
      if (!names.length || names.length !== targets.length || new Set(names).size !== names.length
          || targets.some((value) => !Number.isFinite(Number(value)))
          || !Number.isFinite(Number(p.hand_threshold)) || Number(p.hand_threshold) < 0) return `Set matching ${side} hand joints and target positions.`;
      continue;
    }
    const lows = parts(p[`${side}_hand_min_positions`]);
    const highs = parts(p[`${side}_hand_max_positions`]);
    if (!names.length || names.length !== lows.length || names.length !== highs.length
        || new Set(names).size !== names.length
        || lows.some((lo, i) => !Number.isFinite(Number(lo)) || !Number.isFinite(Number(highs[i])) || Number(lo) > Number(highs[i]))) {
      return `Set matching ${side} hand joints and min/max ranges, or capture them while grasping.`;
    }
  }
  return '';
}

export const ARM_GATE_REFERENCE_SCHEMA = 'cyclo_arm_state_gate_reference_v1';
const REFERENCE_FIELDS = new Set([...Object.keys(ARM_STATE_GATE_DEFAULTS), 'timeout_sec', 'joint_threshold',
  'left_target_joints', 'left_target_positions', 'right_target_joints', 'right_target_positions']);

export function makeArmGateReference(params, robotType, capturedAt = new Date().toISOString()) {
  const p = armStateGateParams(params, robotType);
  const problem = ttgGateProblem(p) || heightGateProblem(p) || distanceGateProblem(p);
  if (!ARM_GATE_MODES.includes(p.condition_mode)) throw new Error('Invalid gate condition.');
  if (!['left', 'right', 'both'].includes(p.arm_side)) throw new Error('Invalid arm selection.');
  if (![true, false, 'true', 'false'].includes(p.require_work_visit)) throw new Error('Invalid require_work_visit.');
  for (const key of ['height_min_m', 'work_height_max_m']) {
    if (String(p[key]).trim() === '' || !Number.isFinite(Number(p[key]))) throw new Error(`Invalid ${key}.`);
  }
  if (problem) throw new Error(problem);
  for (const key of ['hold_sec', 'feedback_timeout_sec', 'timeout_sec', 'hand_threshold', 'start_delay_sec']) {
    const value = p[key] ?? '0';
    if (String(value).trim() === '' || !Number.isFinite(Number(value)) || Number(value) < 0
        || (key === 'feedback_timeout_sec' && Number(value) === 0)) throw new Error(`Invalid ${key}.`);
  }
  if (Number(p.timeout_sec) > 0 && Number(p.start_delay_sec) >= Number(p.timeout_sec)) throw new Error('Timeout must exceed the start delay.');
  const sides = p.arm_side === 'both' ? ['left', 'right'] : [p.arm_side];
  if (['height_and_hand', 'height_only'].includes(p.condition_mode) && (!String(p.height_reference_frame || '').trim() || sides.some((side) => (
    !String(p[`${side}_hand_frame`] || '').trim() || p[`${side}_hand_frame`] === p.height_reference_frame
  )))) throw new Error('Set distinct reference and hand frames.');
  if (p.condition_mode === 'joint_pose') {
    for (const side of sides) {
      let count = 0;
      for (const [namesKey, valuesKey] of [[`${side}_target_joints`, `${side}_target_positions`],
        [`${side}_hand_joints`, `${side}_hand_target_positions`]]) {
        const names = parts(p[namesKey]), values = parts(p[valuesKey]);
        if (values.length && (values.length !== names.length || values.some((v) => !Number.isFinite(Number(v))))) throw new Error(`Invalid ${side} joint targets.`);
        count += values.length;
      }
      if (!count) throw new Error(`Capture at least one ${side} arm or hand target.`);
    }
  }
  return {
    schema_version: ARM_GATE_REFERENCE_SCHEMA, robot_type: robotType, captured_at: capturedAt,
    params: Object.fromEntries(Object.entries(p).filter(([key]) => REFERENCE_FIELDS.has(key))),
  };
}

export function parseArmGateReference(contents, robotType) {
  let file;
  try { file = JSON.parse(contents); } catch { throw new Error('Invalid reference JSON.'); }
  if (file?.schema_version !== ARM_GATE_REFERENCE_SCHEMA || !file.params || Array.isArray(file.params)
      || typeof file.params !== 'object') throw new Error('Not an ArmStateGate completion reference.');
  if (file.robot_type && robotType && file.robot_type !== robotType) throw new Error(`Reference is for ${file.robot_type}, not ${robotType}.`);
  if ('ttg_threshold_frames' in file.params) {
    if (file.params.condition_mode === 'ttg' && !('ttg_threshold_sec' in file.params)) {
      throw new Error('Legacy TTG reference. Enter the frame threshold divided by the original inference Hz in seconds.');
    }
    delete file.params.ttg_threshold_frames;
  }
  if (Object.entries(file.params).some(([key, value]) => !REFERENCE_FIELDS.has(key)
      || !['string', 'number', 'boolean'].includes(typeof value))) throw new Error('Unsupported reference parameters.');
  return makeArmGateReference(file.params, robotType || file.robot_type).params;
}
