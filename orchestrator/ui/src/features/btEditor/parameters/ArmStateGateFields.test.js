import React, { useState } from 'react';
import { fireEvent, render, screen, within, waitFor } from '@testing-library/react';
import ArmStateGateFields from './ArmStateGateFields';
import { ARM_STATE_GATE_DEFAULTS, armStateGateParams, captureHandRange, heightGateProblem,
  makeArmGateReference, parseArmGateReference } from './armStateGateConfig';
import { useRosServiceCaller } from '../../../hooks/useRosServiceCaller';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';
import { serializeFromGraph } from '../../../utils/btXmlSerializer';
import { parseBTXml } from '../../../utils/btTreeParser';
const capturedReference = {"schema_version": "cyclo_arm_state_gate_reference_v1", "robot_type": "ffw_sh5_rev1", "captured_at": "2026-11-03T06:04:38.207721+00:00", "description": "Right-hand completion reference captured while the operator held the inferred final pose. Observation only; no motion commands.", "params": {"condition_mode": "height_and_hand", "arm_side": "right", "height_reference_frame": "base_link", "right_hand_frame": "hx5_d20_right_base", "height_min_m": "1.347", "require_work_visit": "true", "work_height_max_m": "1.247", "right_hand_joints": "finger_r_joint6, finger_r_joint10, finger_r_joint14, finger_r_joint18", "right_hand_min_positions": "0.363592, 0.507787, 0.527728, 0.463301", "right_hand_max_positions": "0.863592, 1.007787, 1.027728, 0.963301", "hold_sec": "0.5", "feedback_timeout_sec": "1", "timeout_sec": "60", "right_hand_target_positions": "0.613592, 0.757787, 0.777728, 0.713301", "hand_threshold": "0.25", "start_delay_sec": "0"}, "observation": {"hand_height_m": 1.3474720614307847, "selected_hand_positions_rad": {"finger_r_joint6": 0.6135923151540497, "finger_r_joint10": 0.7577865092153, "finger_r_joint14": 0.7777282594578132, "finger_r_joint18": 0.7133010663666162}, "manual_measurement": "approximately 1.00 m from base top surface to hand center; not the TF reference", "height_rule": "finish >= 1.347 m; observe a work visit <= 1.247 m first (10 cm separation, adjust for the task)", "grasp_rule": "All four non-thumb flexion joints within captured value +/- 0.25 rad. This labels the observed hand shape, not physical object contact."}};

jest.mock('../../../hooks/useRosServiceCaller', () => ({ useRosServiceCaller: jest.fn() }));

jest.mock('../../../hooks/useNavigationRosTopic', () => ({ useNavigationRosTopic: jest.fn() }));

const callService = jest.fn();
beforeEach(() => {
  useNavigationRosTopic.mockReturnValue({ topicData: null });
  callService.mockReset();
  useRosServiceCaller.mockReturnValue({ callService });
});

function Editor({ initial = {}, onChange = () => {} }) {
  const [params, setParams] = useState(initial);
  return <ArmStateGateFields params={params} robotType="ffw_sh5_rev1" onChange={(key, value) => {
    setParams((previous) => ({ ...previous, [key]: value })); onChange(key, value);
  }} />;
}

const control = (_container, field) => {
  const group = screen.queryByTestId(`gate-${field}`);
  if (!group) return null;
  const queries = within(group);
  return queries.queryByRole('spinbutton') || queries.queryByRole('combobox')
    || queries.queryByRole('textbox') || queries.queryByRole('checkbox');
};

test('legacy nodes retain pose mode and both arms with read-only capture available', () => {
  const { container } = render(<Editor initial={{ left_target_positions: '.2', right_target_positions: '.3' }} />);
  expect(control(container, 'condition_mode').value).toBe('joint_pose');
  expect(control(container, 'arm_side').value).toBe('both');
  expect(control(container, 'left_target_positions').value).toBe('.2');
  expect(control(container, 'height_min_m')).toBeNull();
  expect(useNavigationRosTopic).toHaveBeenLastCalledWith('/joint_states', expect.any(Object));
});

test('height mode shows only the selected hand and flags missing thresholds', () => {
  const { container } = render(<Editor />);
  fireEvent.change(control(container, 'condition_mode'), { target: { value: 'height_and_hand' } });
  expect(control(container, 'hold_sec').value).toBe('0.5');
  fireEvent.change(control(container, 'arm_side'), { target: { value: 'right' } });
  expect(control(container, 'left_hand_joints')).toBeNull();
  expect(control(container, 'right_hand_joints')).not.toBeNull();
  expect(control(container, 'right_target_positions')).toBeNull();
  expect(screen.getByText('Work height must be lower than finish height.')).not.toBeNull();
  fireEvent.click(screen.getByRole('checkbox', { name: 'require_work_visit' }));
  expect(control(container, 'work_height_max_m')).toBeNull();
});

test('captures selected hand joints as target values without publishing', () => {
  useNavigationRosTopic.mockReturnValue({ topicData: { data: { name: ['finger_r_joint6', 'finger_r_joint7'], position: [1, .7] } } });
  const changes = jest.fn();
  render(<Editor initial={{ condition_mode: 'height_and_hand', arm_side: 'right', height_min_m: '1',
    right_hand_joints: 'finger_r_joint6, finger_r_joint7' }} onChange={changes} />);
  changes.mockClear();
  fireEvent.click(screen.getByText('Capture right hand'));
  expect(changes.mock.calls).toEqual([
    ['right_hand_joints', 'finger_r_joint6, finger_r_joint7'], ['right_hand_target_positions', '1, 0.7'],
  ]);
  expect(screen.queryByRole('status')).toBeNull();
});

test('missing/stale feedback cannot silently populate ranges', () => {
  const changes = jest.fn();
  render(<Editor initial={{ condition_mode: 'height_and_hand', arm_side: 'right' }} onChange={changes} />);
  changes.mockClear();
  fireEvent.click(screen.getByText('Capture right hand'));
  expect(screen.getByRole('alert').textContent).toContain('fresh /joint_states');
  expect(changes).not.toHaveBeenCalled();
});

test('range validation rejects missing, non-finite and reversed ranges', () => {
  const valid = { condition_mode: 'height_and_hand', arm_side: 'right', height_min_m: '1',
    right_hand_joints: 'a, b', right_hand_min_positions: '.5, .4', right_hand_max_positions: '1, 1.2' };
  expect(heightGateProblem(valid)).toBe('');
  expect(heightGateProblem({ ...valid, right_hand_min_positions: 'nan, .4' })).toContain('right hand');
  expect(heightGateProblem({ ...valid, right_hand_min_positions: '2, .4' })).toContain('right hand');
  expect(() => captureHandRange('a', { name: [], position: [] }, .2)).toThrow('Missing hand feedback');
});

test('completion conditions survive XML export and import with legacy targets intact', () => {
  const params = { ...ARM_STATE_GATE_DEFAULTS, condition_mode: 'height_and_hand', arm_side: 'right',
    height_min_m: '1.1', work_height_max_m: '.8', hold_sec: '.5', timeout_sec: '60',
    right_hand_joints: 'finger_r_joint6, finger_r_joint7', right_hand_min_positions: '.5, .3',
    right_hand_max_positions: '1.8, 1.5', left_target_joints: 'arm_l_joint1', left_target_positions: '.2' };
  const nodes = [{ id: 'gate', position: { x: 0, y: 0 }, data: { nodeType: 'ArmStateGate', label: 'FinishPick', params } }];
  const xml = serializeFromGraph(nodes, [], new Map([['gate', { tag: 'ArmStateGate', name: 'FinishPick', params }]]));
  const parsed = parseBTXml(xml);
  const gate = [...parsed.nodeDataMap.values()].find(({ tag }) => tag === 'ArmStateGate');
  expect(gate.params).toEqual(params);
});

test('SH5 migrates missing/old frames while custom and SG2 frames are preserved', () => {
  expect(armStateGateParams({}, 'ffw_sh5_rev1').right_hand_frame).toBe('hx5_d20_right_base');
  expect(armStateGateParams({ right_hand_frame: 'my_palm' }, 'ffw_sh5_rev1').right_hand_frame).toBe('my_palm');
  expect(armStateGateParams({}, 'ffw_sg2_rev1').right_hand_frame).toBe('end_effector_r_link');
  const changes = jest.fn();
  render(<Editor initial={{ condition_mode: 'height_and_hand', arm_side: 'right',
    right_hand_frame: 'end_effector_r_link' }} onChange={changes} />);
  expect(changes).toHaveBeenCalledWith('right_hand_frame', 'hx5_d20_right_base');
});

test('empty SH5 selection captures four flexion joints without requiring the thumb or left hand', () => {
  useNavigationRosTopic.mockReturnValue({ topicData: { data: {
    name: [6, 10, 14, 18].map((i) => `finger_r_joint${i}`), position: [.6, .75, .78, .71],
  } } });
  const changes = jest.fn();
  render(<Editor initial={{ condition_mode: 'height_and_hand', arm_side: 'right' }} onChange={changes} />);
  changes.mockClear();
  fireEvent.click(screen.getByText('Capture right hand'));
  expect(changes).toHaveBeenCalledWith('right_hand_joints',
    'finger_r_joint6, finger_r_joint10, finger_r_joint14, finger_r_joint18');
  expect(changes).toHaveBeenCalledWith('right_hand_target_positions', '0.6, 0.75, 0.78, 0.71');
});

const calibrated = () => ({ condition_mode: 'height_and_hand', arm_side: 'right', height_min_m: '1.347',
  work_height_max_m: '1.247', hold_sec: '0.5', timeout_sec: '60',
  right_hand_joints: 'finger_r_joint6, finger_r_joint10',
  right_hand_target_positions: '.613592, .757787', hand_threshold: '.25' });

test('completion reference round trip preserves height and grasp ranges and rejects wrong files', () => {
  const file = makeArmGateReference(calibrated(), 'ffw_sh5_rev1', '2026-11-03T00:00:00Z');
  expect(parseArmGateReference(JSON.stringify(file), 'ffw_sh5_rev1')).toMatchObject({
    height_min_m: '1.347', right_hand_frame: 'hx5_d20_right_base', right_hand_target_positions: '.613592, .757787',
  });
  expect(() => parseArmGateReference(JSON.stringify(file), 'ffw_sg2_rev1')).toThrow('Reference is for');
  expect(() => parseArmGateReference('{}', 'ffw_sh5_rev1')).toThrow('Not an ArmStateGate');
  expect(() => parseArmGateReference(JSON.stringify({ ...file, params: { ...file.params, hold_sec: 'nan' } }), 'ffw_sh5_rev1')).toThrow('Invalid hold_sec');
});

test('loading a reference applies only gate settings to the current block', async () => {
  const file = makeArmGateReference(calibrated(), 'ffw_sh5_rev1');
  const { container } = render(<Editor initial={{ condition_mode: 'height_and_hand', arm_side: 'right' }} />);
  fireEvent.change(screen.getByLabelText('Completion reference file'), { target: {
    files: [{ text: async () => JSON.stringify(file) }],
  } });
  await waitFor(() => expect(control(container, 'height_min_m').value).toBe('1.347'));
  expect(control(container, 'right_hand_target_positions').value).toBe('.613592, .757787');
  expect(screen.queryByRole('alert')).toBeNull();
});

test('the supplied captured reference loads the measured height and four grasp ranges', () => {
  const params = parseArmGateReference(JSON.stringify(capturedReference), 'ffw_sh5_rev1');
  expect(params).toMatchObject({ height_min_m: '1.347', work_height_max_m: '1.247', arm_side: 'right',
    right_hand_frame: 'hx5_d20_right_base', right_hand_target_positions: '0.613592, 0.757787, 0.777728, 0.713301' });
});

test('arm capture preserves hand targets and exposes start delay as a numeric setting', () => {
  useNavigationRosTopic.mockReturnValue({ topicData: { data: {
    name: Array.from({ length: 7 }, (_, i) => `arm_r_joint${i + 1}`), position: [.1, .2, .3, -.4, .5, .6, .7],
  } } });
  const { container } = render(<Editor initial={{ arm_side: 'right', right_hand_joints: 'finger_r_joint6',
    right_hand_target_positions: '.6' }} />);
  fireEvent.click(screen.getByText('Capture right arm'));
  expect(control(container, 'right_target_positions').value).toBe('0.1, 0.2, 0.3, -0.4, 0.5, 0.6, 0.7');
  expect(control(container, 'right_hand_target_positions').value).toBe('.6');
  fireEvent.change(control(container, 'start_delay_sec'), { target: { value: '3' } });
  expect(control(container, 'start_delay_sec').value).toBe('3');
  expect(screen.queryByLabelText('Capture margin')).toBeNull();
  fireEvent.click(screen.getByText('Clear right hand'));
  expect(control(container, 'right_hand_target_positions').value).toBe('');
});


test.each(['hand_mount_distance', 'thumb_motor_distance'])('distance condition %s hides inactive joint/work conditions and saves its settings', (mode) => {
  const { container } = render(<Editor initial={{ condition_mode: mode, distance_target_m: '.4' }} />);
  expect(control(container, 'distance_target_m').value).toBe('.4');
  expect(control(container, 'distance_tolerance_m').value).toBe('0.03');
  expect(control(container, 'arm_side')).toBeNull();
  expect(control(container, 'require_work_visit')).toBeNull();
  expect(control(container, 'right_hand_target_positions')).toBeNull();
  fireEvent.change(control(container, 'distance_rule'), { target: { value: 'at_most' } });
  expect(control(container, 'distance_tolerance_m')).toBeNull();
  const params = { condition_mode: mode, distance_target_m: '.4', distance_rule: 'at_most', start_delay_sec: '2' };
  expect(parseArmGateReference(JSON.stringify(makeArmGateReference(params, 'ffw_sh5_rev1')), 'ffw_sh5_rev1')).toMatchObject(params);
});

test('capture distance reads TF only and applies the measured target', async () => {
  callService.mockResolvedValue({ success: true, message: JSON.stringify({ readings: {
    thumb_motor_distance: { left_frame: 'finger_l_link4', right_frame: 'finger_r_link4', distance_m: .287654 },
  } }) });
  const { container } = render(<Editor initial={{ condition_mode: 'thumb_motor_distance' }} />);
  fireEvent.click(screen.getByText('Capture current distance'));
  await waitFor(() => expect(control(container, 'distance_target_m').value).toBe('0.2877'));
  expect(callService).toHaveBeenCalledTimes(1);
  expect(callService).toHaveBeenCalledWith('/bt/arm_state_gate_distances', 'std_srvs/srv/Trigger', {}, 3000);
});

test('missing TF and custom-frame mismatch cannot silently capture a default distance', async () => {
  const { container } = render(<Editor initial={{ condition_mode: 'thumb_motor_distance', left_thumb_frame: 'custom_thumb' }} />);
  callService.mockResolvedValueOnce({ success: true, message: JSON.stringify({ readings: {
    thumb_motor_distance: { error: 'TF missing' },
  } }) });
  fireEvent.click(screen.getByText('Capture current distance'));
  await waitFor(() => expect(screen.getByRole('status').textContent).toBe('TF missing'));
  callService.mockResolvedValueOnce({ success: true, message: JSON.stringify({ readings: {
    thumb_motor_distance: { left_frame: 'finger_l_link4', right_frame: 'finger_r_link4', distance_m: .2 },
  } }) });
  fireEvent.click(screen.getByText('Capture current distance'));
  await waitFor(() => expect(screen.getByRole('status').textContent).toContain('custom frames'));
  expect(control(container, 'distance_target_m').value).toBe('0.3');
});

test('invalid distance references are rejected without affecting the old gate modes', () => {
  for (const params of [{ distance_target_m: '-.1' }, { distance_tolerance_m: 'nan' },
    { distance_rule: 'invalid' }, { right_thumb_frame: 'finger_l_link4' }]) {
    expect(() => makeArmGateReference({ condition_mode: 'thumb_motor_distance', ...params }, 'ffw_sh5_rev1')).toThrow();
  }
});

test('distance settings and independent thumb frames survive mission XML round trip', () => {
  const params = { condition_mode: 'thumb_motor_distance', left_thumb_frame: 'custom_l', right_thumb_frame: 'custom_r',
    distance_target_m: '.3', distance_tolerance_m: '.02', distance_rule: 'within_tolerance', start_delay_sec: '3' };
  const nodes = [{ id: 'gate', position: { x: 0, y: 0 }, data: { nodeType: 'ArmStateGate', label: 'DistanceGate', params } }];
  const xml = serializeFromGraph(nodes, [], new Map([['gate', { tag: 'ArmStateGate', name: 'DistanceGate', params }]]));
  const gate = [...parseBTXml(xml).nodeDataMap.values()].find(({ tag }) => tag === 'ArmStateGate');
  expect(gate.params).toEqual(params);
});

test('height-only mode shows height and selected frames while ignoring joint and work settings', () => {
  const { container } = render(<Editor initial={{ condition_mode: 'height_only', arm_side: 'right',
    height_min_m: '1.347', require_work_visit: 'true', work_height_max_m: '2' }} />);
  expect(control(container, 'height_min_m').value).toBe('1.347');
  expect(control(container, 'right_hand_frame').value).toBe('hx5_d20_right_base');
  expect(control(container, 'left_hand_frame')).toBeNull();
  for (const field of ['require_work_visit', 'work_height_max_m', 'hand_threshold',
    'right_hand_target_positions', 'right_target_positions', 'distance_target_m']) {
    expect(control(container, field)).toBeNull();
  }
  expect(screen.queryByRole('status')).toBeNull();
  expect(useNavigationRosTopic).toHaveBeenLastCalledWith(null, expect.any(Object));
});

test('height-only reference and mission XML preserve the condition and height without requiring a hand capture', () => {
  const params = { condition_mode: 'height_only', arm_side: 'right', height_min_m: '1.347',
    start_delay_sec: '3', hold_sec: '.5', timeout_sec: '60' };
  expect(heightGateProblem(params)).toBe('');
  expect(parseArmGateReference(JSON.stringify(makeArmGateReference(params, 'ffw_sh5_rev1')), 'ffw_sh5_rev1')).toMatchObject(params);
  const nodes = [{ id: 'gate', position: { x: 0, y: 0 }, data: { nodeType: 'ArmStateGate', label: 'HeightGate', params } }];
  const xml = serializeFromGraph(nodes, [], new Map([['gate', { tag: 'ArmStateGate', name: 'HeightGate', params }]]));
  const gate = [...parseBTXml(xml).nodeDataMap.values()].find(({ tag }) => tag === 'ArmStateGate');
  expect(gate.params).toEqual(params);
});

test('TTG subscribes to GR00T and shows predictions without any joint targets', () => {
  const sample = { available: true, frames: 12.75, seconds: 0.85, timestamp: Date.now() / 1000 };
  useNavigationRosTopic.mockReturnValue({ topicData: { data: { data: JSON.stringify(sample) } } });
  const { container } = render(<Editor />);
  fireEvent.change(control(container, 'condition_mode'), { target: { value: 'ttg' } });
  expect(useNavigationRosTopic).toHaveBeenLastCalledWith('/groot/ttg', expect.any(Object));
  expect(screen.getByText('Current TTG: 0.850 s')).toBeInTheDocument();
  expect(control(container, 'ttg_threshold_sec')).toHaveValue(1);
  expect(control(container, 'hold_sec')).toHaveValue(0.5);
  expect(control(container, 'feedback_timeout_sec')).toHaveValue(3);
  for (const key of ['arm_side', 'left_hand_joints', 'joint_threshold', 'distance_rule', 'height_min_m']) {
    expect(control(container, key)).toBeNull();
  }
  fireEvent.change(control(container, 'ttg_threshold_sec'), { target: { value: '-1' } });
  expect(screen.getByText(/nonnegative TTG threshold/)).toBeInTheDocument();
});

test('TTG display ignores unavailable, malformed and stale predictions', () => {
  const { rerender } = render(<Editor initial={{ condition_mode: 'ttg' }} />);
  for (const data of ['invalid', '{"available":false}', '{"available":true,"frames":1,"seconds":0.1,"timestamp":1}']) {
    useNavigationRosTopic.mockReturnValue({ topicData: { data: { data } } });
    rerender(<Editor initial={{ condition_mode: 'ttg' }} />);
    expect(screen.queryByText(/Current TTG/)).toBeNull();
  }
  expect(screen.getByText(/prediction is stale/)).toBeInTheDocument();
});

test('TTG threshold and timers round-trip through references and mission XML', () => {
  const params = { condition_mode: 'ttg', ttg_threshold_sec: '0.5', start_delay_sec: '2',
    hold_sec: '.5', feedback_timeout_sec: '3', timeout_sec: '60' };
  const file = makeArmGateReference(params, 'ffw_sh5_rev1');
  expect(parseArmGateReference(JSON.stringify(file), 'ffw_sh5_rev1')).toMatchObject(params);
  for (const value of ['', '-1', 'NaN', 'Infinity']) {
    expect(() => makeArmGateReference({ ...params, ttg_threshold_sec: value })).toThrow(/TTG/);
  }
  const nodes = [{ id: 'gate', position: { x: 0, y: 0 }, data: { nodeType: 'ArmStateGate', label: 'Finish', params } }];
  const xml = serializeFromGraph(nodes, [], new Map([['gate', { tag: 'ArmStateGate', name: 'Finish', params }]]));
  const gate = [...parseBTXml(xml).nodeDataMap.values()].find(({ tag }) => tag === 'ArmStateGate');
  expect(gate.params).toEqual(params);
});

test('legacy TTG values stay in frames until the user enters seconds', () => {
  const params = { condition_mode: 'ttg', ttg_threshold_frames: '7' };
  const { container } = render(<Editor initial={params} />);
  expect(control(container, 'ttg_threshold_sec')).toHaveValue(null);
  expect(screen.getByText(/Legacy limit of 7 frames/)).toBeInTheDocument();
  const nodes = [{ id: 'gate', position: { x: 0, y: 0 }, data: { nodeType: 'ArmStateGate', params } }];
  const serialize = (values) => serializeFromGraph(nodes, [], new Map([
    ['gate', { tag: 'ArmStateGate', name: 'Finish', params: values }],
  ]));
  expect(serialize(params)).toContain('ttg_threshold_frames="7"');
  const edited = serialize({ ...params, ttg_threshold_sec: '0.35' });
  expect(edited).toContain('ttg_threshold_sec="0.35"');
  expect(edited).not.toContain('ttg_threshold_frames');
});

test('TTG never displays frames as seconds when conversion is unavailable', () => {
  const sample = { available: true, frames: 0.5, timestamp: Date.now() / 1000 };
  useNavigationRosTopic.mockReturnValue({ topicData: { data: { data: JSON.stringify(sample) } } });
  render(<Editor initial={{ condition_mode: 'ttg' }} />);
  expect(screen.queryByText(/Current TTG/)).toBeNull();
});
