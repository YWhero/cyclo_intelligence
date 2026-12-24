import {
  captureJointControlGroup, captureJointControlPose, makeJointPoseFile, parseJointPoseFile,
} from './jointPoseFile';

const names = [
  'head_joint1', 'head_joint2', 'lift_joint',
  ...Array.from({ length: 7 }, (_, index) => `arm_l_joint${index + 1}`),
  ...Array.from({ length: 7 }, (_, index) => `arm_r_joint${index + 1}`),
  ...Array.from({ length: 20 }, (_, index) => `finger_l_joint${index + 1}`),
  ...Array.from({ length: 20 }, (_, index) => `finger_r_joint${index + 1}`),
];
const message = { name: names, position: names.map((_, index) => index / 10) };

test('captured pose uses executable JointControl names, positions and enable flags', () => {
  const pose = captureJointControlPose(message);
  expect(pose.head_positions).toBe('0, 0.1');
  expect(pose.lift_position).toBe('0.2');
  expect(pose.left_joint_names.split(', ')).toHaveLength(7);
  expect(pose.left_positions).toBe('0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9');
  expect(pose.right_positions).toBe('1, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6');
  expect(pose.left_hand_positions.split(', ')).toHaveLength(20);
  expect(pose.left_hand_positions.split(', ')[0]).toBe('1.7');
  expect(pose.right_hand_positions.split(', ')).toHaveLength(20);
  expect(pose.right_hand_positions.split(', ')[0]).toBe('3.7');
  expect(parseJointPoseFile(JSON.stringify(makeJointPoseFile(pose, 'ffw_sh5_rev1')), 'ffw_sh5_rev1'))
    .toEqual({ ...pose, enable_head: 'true', enable_lift: 'true', enable_arms: 'true', enable_hands: 'true' });
});

test('arm capture requires both complete arms and never inserts zero targets', () => {
  const incomplete = { name: message.name.filter((name) => name !== 'arm_r_joint7'),
    position: message.position.filter((_, index) => message.name[index] !== 'arm_r_joint7') };
  expect(() => captureJointControlGroup('arms', incomplete)).toThrow('arm_r_joint7');
  expect(() => captureJointControlPose(incomplete)).toThrow('arm_r_joint7');
});

test('hand capture applies both complete 20-joint hands and rejects missing feedback', () => {
  const pose = captureJointControlGroup('hands', message);
  expect(pose.enable_hands).toBe('true');
  expect(pose.left_hand_positions.split(', ')).toHaveLength(20);
  expect(pose.right_hand_positions.split(', ')).toHaveLength(20);
  const incomplete = { name: message.name.slice(0, -1), position: message.position.slice(0, -1) };
  expect(() => captureJointControlGroup('hands', incomplete)).toThrow('finger_r_joint20');
  const saved = makeJointPoseFile(pose, 'ffw_sh5_rev1');
  saved.params.right_hand_positions = '0, 1';
  expect(() => parseJointPoseFile(JSON.stringify(saved), 'ffw_sh5_rev1')).toThrow('20 finite positions');
});

test('saved pose rejects robot mismatch and malformed arm positions', () => {
  const pose = captureJointControlGroup('arms', message);
  const saved = makeJointPoseFile(pose, 'ffw_sh5_rev1');
  expect(saved.params).toMatchObject({ enable_head: 'false', enable_lift: 'false', enable_arms: 'true' });
  expect(() => parseJointPoseFile(JSON.stringify(saved), 'ffw_sg2_rev1')).toThrow(/not ffw_sg2_rev1/);
  saved.params.right_positions = '0, 1';
  expect(() => parseJointPoseFile(JSON.stringify(saved), 'ffw_sh5_rev1')).toThrow(/seven matching/);
});
