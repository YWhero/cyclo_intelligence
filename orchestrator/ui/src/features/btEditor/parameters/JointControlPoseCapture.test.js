import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import JointControlPoseCapture from './JointControlPoseCapture';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';

jest.mock('../../../hooks/useNavigationRosTopic', () => ({ useNavigationRosTopic: jest.fn() }));

const names = ['head_joint1', 'head_joint2', 'lift_joint',
  ...Array.from({ length: 7 }, (_, i) => `arm_l_joint${i + 1}`),
  ...Array.from({ length: 7 }, (_, i) => `arm_r_joint${i + 1}`),
  ...Array.from({ length: 20 }, (_, i) => `finger_l_joint${i + 1}`),
  ...Array.from({ length: 20 }, (_, i) => `finger_r_joint${i + 1}`)];

beforeEach(() => {
  useNavigationRosTopic.mockReturnValue({ topicData: { data: {
    name: names, position: names.map((_, index) => index / 10),
  } } });
});

test('captures current head and both arms into block parameters', () => {
  const apply = jest.fn();
  render(<JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="JointControl_1" onApplyParams={apply} />);
  fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  fireEvent.click(screen.getByRole('button', { name: 'Capture Head' }));
  expect(apply).toHaveBeenCalledWith('head_positions', '0, 0.1');
  expect(apply).not.toHaveBeenCalledWith('enable_arms', 'false');
  fireEvent.click(screen.getByRole('button', { name: 'Capture Both arms' }));
  expect(apply).toHaveBeenCalledWith('enable_arms', 'true');
  expect(apply).toHaveBeenCalledWith('enable_head', 'true');
  expect(apply).toHaveBeenCalledWith('left_positions', '0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9');
  expect(apply).toHaveBeenCalledWith('right_positions', '1, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6');
  if (screen.queryByRole('button', { name: 'Enable live capture' })) fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  fireEvent.click(screen.getByRole('button', { name: 'Capture Both hands' }));
  expect(apply).toHaveBeenCalledWith('enable_hands', 'true');
  expect(apply.mock.calls.find(([key]) => key === 'left_hand_positions')[1].split(', ')).toHaveLength(20);
  expect(apply.mock.calls.find(([key]) => key === 'right_hand_positions')[1].split(', ')).toHaveLength(20);
});

test('captures hand feedback from the separate arm_hand topic', () => {
  const primaryNames = names.slice(0, 17);
  useNavigationRosTopic.mockImplementation((topic) => ({ topicData: { data: topic === '/joint_states'
    ? { name: primaryNames, position: primaryNames.map((_, index) => index / 10) }
    : { name: names.slice(17), position: names.slice(17).map((_, index) => index / 10) } } }));
  const apply = jest.fn();
  render(<JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="JointControl_1" onApplyParams={apply} />);
  if (screen.queryByRole('button', { name: 'Enable live capture' })) fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  fireEvent.click(screen.getByRole('button', { name: 'Capture Both hands' }));
  expect(apply).toHaveBeenCalledWith('enable_hands', 'true');
  expect(apply.mock.calls.find(([key]) => key === 'right_hand_positions')[1].split(', ')).toHaveLength(20);
});

test('loads saved pose file into JointControl', async () => {
  const apply = jest.fn();
  render(<JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="JointControl_1" onApplyParams={apply} />);
  const file = new File(['{}'], 'saved.json', { type: 'application/json' });
  file.text = () => Promise.resolve(JSON.stringify({
    schema_version: 'cyclo_joint_control_pose_v1', robot_type: 'ffw_sh5_rev1',
    params: { enable_head: 'true', head_positions: '0.2, -0.1' },
  }));
  fireEvent.change(screen.getByLabelText('JointControl pose file'), { target: { files: [file] } });
  await waitFor(() => expect(apply).toHaveBeenCalledWith('head_positions', '0.2, -0.1'));
  expect(screen.getByRole('status')).toHaveTextContent('Loaded saved.json');
});

test('saves the captured pose as a downloadable JointControl JSON file', () => {
  const create = jest.fn(() => 'blob:pose');
  const revoke = jest.fn();
  const previousCreate = URL.createObjectURL;
  const previousRevoke = URL.revokeObjectURL;
  const click = jest.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  URL.createObjectURL = create;
  URL.revokeObjectURL = revoke;
  try {
    render(<JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="JointControl_1" onApplyParams={jest.fn()} />);
    fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  fireEvent.click(screen.getByRole('button', { name: 'Capture Lift' }));
    fireEvent.click(screen.getByRole('button', { name: 'Save pose file' }));
    expect(create).toHaveBeenCalledWith(expect.any(Blob));
    expect(click).toHaveBeenCalledTimes(1);
    expect(screen.getByRole('status')).toHaveTextContent('Pose file saved');
  } finally {
    URL.createObjectURL = previousCreate;
    URL.revokeObjectURL = previousRevoke;
    click.mockRestore();
  }
});

test('waits for feedback and captures all groups from the main topic alone', () => {
  const apply = jest.fn();
  let feedback = null;
  useNavigationRosTopic.mockImplementation((topic) => ({
    topicData: topic === '/joint_states' ? feedback : null,
  }));
  const panel = () => <JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="Pose" onApplyParams={apply} />;
  const view = render(panel());
  const all = screen.getByRole('button', { name: 'Capture All' });
  fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  expect(all).toBeDisabled();
  expect(screen.getByRole('status')).toHaveTextContent('Waiting for fresh /joint_states');
  feedback = { data: { name: names, position: names.map((_, i) => i / 10) } };
  view.rerender(panel());
  expect(screen.getByRole('status')).toHaveTextContent('Live joint feedback received');
  fireEvent.click(all);
  expect(Object.fromEntries(apply.mock.calls)).toMatchObject({
    enable_head: 'true', enable_lift: 'true', enable_arms: 'true', enable_hands: 'true',
    head_positions: '0, 0.1', lift_position: '0.2', right_positions: '1, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6',
  });
  feedback = null;
  view.rerender(panel());
  expect(all).toBeDisabled();
});

test('an incomplete hand message cannot shift the main joint positions', () => {
  const apply = jest.fn();
  useNavigationRosTopic.mockImplementation((topic) => ({ topicData: { data: topic === '/joint_states'
    ? { name: ['head_joint1', 'head_joint2'], position: [0.2, -0.1] }
    : { name: ['finger_l_joint1'], position: [] } } }));
  render(<JointControlPoseCapture robotType="ffw_sh5_rev1" nodeLabel="Pose" onApplyParams={apply} />);
  fireEvent.click(screen.getByRole('button', { name: 'Enable live capture' }));
  fireEvent.click(screen.getByRole('button', { name: 'Capture Head' }));
  expect(apply).toHaveBeenCalledWith('head_positions', '0.2, -0.1');
});
