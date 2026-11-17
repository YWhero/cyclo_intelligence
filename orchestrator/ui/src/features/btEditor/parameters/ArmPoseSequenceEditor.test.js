import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import ArmPoseSequenceEditor, {
  armPoseFromFile, decodeArmPoseSequence, encodeArmPoseSequence,
} from './ArmPoseSequenceEditor';

const armNames = (side) => Array.from({ length: 7 }, (_, i) => `arm_${side}_joint${i + 1}`).join(', ');
const poseFile = (value) => JSON.stringify({
  schema_version: 'cyclo_joint_control_pose_v1', robot_type: 'ffw_sh5_rev1',
  params: {
    enable_arms: 'true', left_joint_names: armNames('l'), right_joint_names: armNames('r'),
    left_positions: Array(7).fill(value).join(', '),
    right_positions: Array(7).fill(value + 1).join(', '),
  },
});

test('converts saved JointControl arm poses to ordered arm-only points', () => {
  const first = armPoseFromFile(poseFile(.1), 'first.json');
  const second = armPoseFromFile(poseFile(.2), 'second.json');
  expect(first.positions).toHaveLength(14);
  expect(decodeArmPoseSequence(encodeArmPoseSequence([first, second]))).toEqual([first, second]);
  expect(() => armPoseFromFile(poseFile(.1).replace('arm_l_joint1', 'gripper_l_joint1'), 'bad.json'))
    .toThrow('matching joint names');
});

test('adds files and reorders the path before attaching it to the block', async () => {
  const onApplyParams = jest.fn();
  render(<ArmPoseSequenceEditor poseSequence="" onApplyParams={onApplyParams} />);
  const first = new File([poseFile(.1)], 'first.json', { type: 'application/json' });
  const second = new File([poseFile(.2)], 'second.json', { type: 'application/json' });
  first.text = () => Promise.resolve(poseFile(.1));
  second.text = () => Promise.resolve(poseFile(.2));
  fireEvent.change(screen.getByLabelText('JointControl arm pose files'), { target: { files: [first, second] } });
  await waitFor(() => expect(onApplyParams).toHaveBeenCalledWith('pose_sequence', expect.any(String)));
  expect(onApplyParams).toHaveBeenCalledWith('recording', '');
  fireEvent.click(screen.getByLabelText('Move pose 2 up'));
  const last = onApplyParams.mock.calls.filter(([key]) => key === 'pose_sequence').at(-1)[1];
  expect(decodeArmPoseSequence(last).map(({ label }) => label)).toEqual(['second.json', 'first.json']);
});
