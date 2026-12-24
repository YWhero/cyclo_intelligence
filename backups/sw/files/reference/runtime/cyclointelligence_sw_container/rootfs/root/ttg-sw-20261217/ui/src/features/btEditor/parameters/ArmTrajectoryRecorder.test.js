import { act, fireEvent, render, screen, waitFor } from '@testing-library/react';
import ArmTrajectoryRecorder, {
  encodeArmRecording, makeArmRecordingFile, parseArmRecordingFile,
} from './ArmTrajectoryRecorder';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';

jest.mock('../../../hooks/useNavigationRosTopic', () => ({ useNavigationRosTopic: jest.fn() }));

const joints = [
  ...['l', 'r'].flatMap(side => Array.from({ length: 7 }, (_, i) => `arm_${side}_joint${i + 1}`)),
  ...['l', 'r'].flatMap(side => Array.from({ length: 20 }, (_, i) => `finger_${side}_joint${i + 1}`)),
];

test('records both arms and all hand joints into the replay block', () => {
  jest.useFakeTimers();
  const subscriptions = {};
  useNavigationRosTopic.mockImplementation((topic, options) => {
    subscriptions[topic] = options.onMessage;
    return { topicData: null };
  });
  const onApplyParams = jest.fn();
  render(<ArmTrajectoryRecorder recording="" onApplyParams={onApplyParams} />);
  expect(subscriptions['/joint_states']).toBeUndefined();
  fireEvent.click(screen.getByText('Record trajectory'));
  act(() => subscriptions['/joint_states']({ name: joints, position: joints.map((_, i) => i / 100) }));
  act(() => { jest.advanceTimersByTime(200); });
  fireEvent.click(screen.getByText('Stop and attach'));
  expect(onApplyParams).toHaveBeenCalledWith('recording', expect.any(String));
  const document = JSON.parse(atob(onApplyParams.mock.calls[0][1]));
  expect(document.samples.length).toBeGreaterThanOrEqual(2);
  expect(document.samples[0]).toHaveLength(55);
  expect(document.samples[0][1]).toBe(0);
  expect(document.samples[0][54]).toBe(.53);
  jest.useRealTimers();
});

test('refuses an incomplete hand snapshot', () => {
  jest.useFakeTimers();
  const subscriptions = {};
  useNavigationRosTopic.mockImplementation((topic, options) => {
    subscriptions[topic] = options.onMessage;
    return { topicData: null };
  });
  const onApplyParams = jest.fn();
  render(<ArmTrajectoryRecorder recording="" onApplyParams={onApplyParams} />);
  expect(subscriptions['/joint_states']).toBeUndefined();
  fireEvent.click(screen.getByText('Record trajectory'));
  act(() => subscriptions['/joint_states']({ name: joints.slice(0, -1), position: joints.map(() => 0).slice(0, -1) }));
  act(() => { jest.advanceTimersByTime(2100); });
  expect(screen.getByRole('status')).toHaveTextContent('Fresh arm and hand feedback unavailable');
  expect(onApplyParams).not.toHaveBeenCalled();
  jest.useRealTimers();
});

test('exports named arm and hand samples and loads them into another replay block', async () => {
  const samples = [[0, ...joints.map((_, i) => i / 100)], [.2, ...joints.map((_, i) => i / 100 + .1)]];
  const recording = encodeArmRecording(samples);
  const portable = makeArmRecordingFile(recording);
  expect(portable.joint_names).toEqual(joints);
  expect(portable.samples).toEqual(samples);
  expect(parseArmRecordingFile(JSON.stringify(portable))).toBe(recording);

  const apply = jest.fn();
  render(<ArmTrajectoryRecorder recording="" nodeLabel="Replay_2" onApplyParams={apply} />);
  const file = new File(['{}'], 'shared_trajectory.json', { type: 'application/json' });
  file.text = () => Promise.resolve(JSON.stringify(portable));
  fireEvent.change(screen.getByLabelText('Arm trajectory file'), { target: { files: [file] } });
  await waitFor(() => expect(apply).toHaveBeenCalledWith('recording', recording));
});

test('rejects files with missing or reordered hand joints', () => {
  const samples = [[0, ...joints.map(() => 0)], [.2, ...joints.map(() => 0)]];
  const portable = makeArmRecordingFile(encodeArmRecording(samples));
  portable.joint_names[14] = 'finger_r_joint1';
  expect(() => parseArmRecordingFile(JSON.stringify(portable))).toThrow('SH5 arm and hand joints');
});

test('downloads an attached recording as a trajectory JSON file', () => {
  const recording = encodeArmRecording([[0, ...joints.map(() => 0)], [.2, ...joints.map(() => 0)]]);
  const previousCreate = URL.createObjectURL;
  const previousRevoke = URL.revokeObjectURL;
  const click = jest.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  URL.createObjectURL = jest.fn(() => 'blob:trajectory');
  URL.revokeObjectURL = jest.fn();
  try {
    render(<ArmTrajectoryRecorder recording={recording} nodeLabel="Replay_1" onApplyParams={jest.fn()} />);
    fireEvent.click(screen.getByRole('button', { name: 'Save trajectory file' }));
    expect(URL.createObjectURL).toHaveBeenCalledWith(expect.any(Blob));
    expect(click).toHaveBeenCalledTimes(1);
    expect(screen.getByRole('status')).toHaveTextContent('Trajectory file saved');
  } finally {
    URL.createObjectURL = previousCreate;
    URL.revokeObjectURL = previousRevoke;
    click.mockRestore();
  }
});
