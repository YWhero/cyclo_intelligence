import { act, render, screen } from '@testing-library/react';
import ROSLIB from 'roslib';
import GrootTtgDisplay from './GrootTtgDisplay';
import rosConnectionManager from '../utils/rosConnectionManager';

jest.mock('react-redux', () => ({ useSelector: fn => fn({ ros: { rosbridgeUrl: 'ws://test' } }) }));
jest.mock('roslib', () => ({ __esModule: true, default: { Topic: jest.fn() } }));
jest.mock('../utils/rosConnectionManager', () => ({ __esModule: true, default: { getConnection: jest.fn() } }));
let callback, unsubscribe;
beforeEach(() => {
  jest.useFakeTimers();
  unsubscribe = jest.fn();
  rosConnectionManager.getConnection.mockResolvedValue({});
  ROSLIB.Topic.mockImplementation(() => ({ subscribe: fn => { callback = fn; }, unsubscribe }));
});
afterEach(() => jest.useRealTimers());
const emit = overrides => callback({ data: JSON.stringify({ available: true, model_path: '/model', instruction: 'pick', frames: 90, seconds: 3, timestamp: Date.now() / 1000, ...overrides }) });

test('shows inferred frames and seconds, then marks an old prediction stale', async () => {
  const { unmount } = render(<GrootTtgDisplay modelPath="/model" instruction="pick" running />);
  await act(async () => {});
  act(() => emit({}));
  expect(screen.getByRole('status')).toHaveTextContent('3.00 s · 90.0 frames');
  act(() => jest.advanceTimersByTime(6000));
  expect(screen.getByRole('status')).toHaveTextContent('stale');
  unmount(); expect(unsubscribe).toHaveBeenCalled();
});

test('rejects other checkpoints/instructions and clears the value when inference stops', async () => {
  const { rerender } = render(<GrootTtgDisplay modelPath="/model" instruction="pick" running />);
  await act(async () => {});
  act(() => emit({ model_path: '/other' }));
  act(() => emit({ instruction: 'other' }));
  expect(screen.getByRole('status')).toHaveTextContent('Waiting');
  act(() => emit({}));
  rerender(<GrootTtgDisplay modelPath="/model" instruction="pick" running={false} />);
  expect(screen.getByRole('status')).toHaveTextContent('Inference stopped');
  expect(unsubscribe).toHaveBeenCalled();
});
