// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0

import { act, fireEvent, render, screen } from '@testing-library/react';
import { configureStore } from '@reduxjs/toolkit';
import { Provider } from 'react-redux';
import rosConnectionManager from '../utils/rosConnectionManager';
import ControlModeButton from './ControlModeButton';

jest.mock('../utils/rosConnectionManager', () => ({ getCurrentConnection: jest.fn() }));

const trigger = () => screen.getByRole('button', { name: /^Control mode:/ });
const action = () => screen.queryByRole('button', { name: /^Switch to/ });
const status = (control_source, state = 4, active_arms = 'both') =>
  ({ control_source, state, active_arms });

async function setup(source = 'teleop', info = {}) {
  const listeners = new Map();
  const ros = {
    isConnected: true, idCounter: 0, callOnConnection: jest.fn(),
    on: (topic, callback) => listeners.set(topic, callback),
    off: (topic) => listeners.delete(topic),
  };
  const emit = (topic, message) => act(() => { listeners.get(topic)(message); });
  rosConnectionManager.getCurrentConnection.mockReturnValue(ros);
  const callService = jest.fn().mockResolvedValue({ success: true });
  const getRobotInfo = jest.fn().mockResolvedValue(info);
  const initial = { tasks: { heartbeatStatus: 'connected' }, ros: { rosbridgeUrl: 'ws://test' } };
  const store = configureStore({ reducer: (state = initial) => state });
  const { unmount } = render(<Provider store={store}>
    <ControlModeButton getRobotInfo={getRobotInfo} callService={callService} />
  </Provider>);
  const pulse = (data) => emit('/source', { data });
  const report = (message) => emit('/control/status', message);
  pulse(source);
  await act(async () => {});
  report(status(source));
  return { emit, pulse, report, ros, listeners, unmount, callService };
}

beforeEach(() => jest.useFakeTimers());
afterEach(() => jest.useRealTimers());

test('subscribes to retained mode events, respects the robot profile and cleans up', async () => {
  const { ros, emit, report, unmount, listeners } = await setup('teleop', { joystick_mode_topic: '/custom' });
  for (const topic of ['/control/status', '/custom']) {
    expect(ros.callOnConnection).toHaveBeenCalledWith(expect.objectContaining({
      topic, op: 'subscribe', qos: { durability: 'transient_local', reliability: 'reliable', depth: 1 },
    }));
  }
  emit('/custom', { data: 'arm_control' });
  expect(trigger()).toHaveAttribute('title', 'Teleop · Head · White');
  emit('/custom', { data: 'swerve' });
  report(status('teleop', 4, 'left'));
  expect(trigger()).toHaveAttribute('title', 'Teleop · Base · Yellow');
  const [left, right] = trigger().querySelectorAll('i');
  expect(left).not.toHaveAttribute('data-effect');
  expect(right).toHaveAttribute('data-effect', 'pulse');
  unmount();
  expect(listeners.size).toBe(0);
  expect(ros.callOnConnection.mock.calls.filter(([msg]) => msg.op === 'unsubscribe')).toHaveLength(3);
});

test.each([
  ['teleop', 'model_action', 'External', false],
  ['model_action', 'teleop', 'Teleop', true],
])('switching from %s requires explicit action and controller confirmation', async (from, to, label, data) => {
  const { pulse, report, callService } = await setup(from);
  fireEvent.click(trigger());
  expect(callService).not.toHaveBeenCalled();
  expect(action()).toHaveTextContent('Switch to ' + label);
  await act(async () => { fireEvent.click(action()); });
  expect(callService).toHaveBeenCalledWith('/set_source', 'std_srvs/srv/SetBool', { data }, 10000, true);
  expect(action()).toBeNull();
  pulse(to);
  expect(screen.getByRole('status')).toHaveTextContent('Waiting');
  report(status(to, 3));
  expect(action()).toBeNull();
  report(status(to));
  expect(trigger()).toHaveAttribute('aria-expanded', 'false');
  expect(trigger()).toHaveTextContent(label);
  expect(callService).toHaveBeenCalledTimes(1);
});

test('disables switching when status is missing, transitional, incompatible or in error', async () => {
  const { report, pulse } = await setup('starting');
  fireEvent.click(trigger());
  expect(trigger()).toHaveAttribute('title', 'Starting · Blue');
  expect(action()).toBeNull();
  pulse('switching');
  expect(trigger()).toHaveAttribute('title', 'Switching · Purple');
  pulse('model_action');
  report({ state: 4 });
  expect(action()).toBeNull();
  report(status('model_action', 5));
  expect(trigger()).toHaveAttribute('title', 'Control error · Red');
  expect(action()).toBeNull();
  report(status('model_action'));
  expect(trigger()).toHaveAttribute('title', 'External · Cyan');
  expect(action()).toBeEnabled();
});

test('discards old status and late service failures across outages', async () => {
  const { pulse, report, callService, emit } = await setup();
  let reject;
  callService.mockImplementation(() => new Promise((_, fail) => { reject = fail; }));
  fireEvent.click(trigger());
  fireEvent.click(action());
  act(() => { jest.advanceTimersByTime(501); });
  expect(trigger()).toHaveTextContent('Mode unavailable');
  expect(action()).toBeNull();
  pulse('teleop');
  await act(async () => { reject(new Error('old failure')); });
  expect(screen.queryByRole('alert')).toBeNull();
  expect(action()).toBeNull();
  report(status('teleop'));
  expect(action()).toBeEnabled();
  emit('close');
  expect(action()).toBeNull();
});

test('reports rejection and dismisses the panel without additional requests', async () => {
  const { callService } = await setup();
  callService.mockResolvedValue({ success: false, message: 'Controller busy' });
  fireEvent.click(trigger());
  await act(async () => { fireEvent.click(action()); });
  expect(screen.getByRole('alert')).toHaveTextContent('Controller busy');
  fireEvent.keyDown(action(), { key: 'Escape' });
  expect(trigger()).toHaveFocus();
  expect(action()).toBeNull();
  fireEvent.click(trigger());
  fireEvent.pointerDown(document.body);
  expect(action()).toBeNull();
  expect(callService).toHaveBeenCalledTimes(1);
});

test('an acknowledged request times out if the source never changes', async () => {
  const { pulse } = await setup();
  fireEvent.click(trigger());
  await act(async () => { fireEvent.click(action()); });
  for (let i = 0; i < 75; i++) {
    act(() => { jest.advanceTimersByTime(400); });
    pulse('teleop');
  }
  expect(screen.getByRole('alert')).toHaveTextContent('Switch not confirmed');
});

test('does not send button keyboard events to the live inference shortcuts', async () => {
  const { callService } = await setup();
  const shortcut = jest.fn();
  window.addEventListener('keyup', shortcut);
  try {
    fireEvent.keyUp(trigger(), { key: ' ', code: 'Space' });
    fireEvent.click(trigger());
    fireEvent.keyDown(action(), { key: 'Escape' });
    fireEvent.keyUp(trigger(), { key: 'Escape' });
    expect(callService).not.toHaveBeenCalled();
    expect(shortcut).not.toHaveBeenCalled();
  } finally {
    window.removeEventListener('keyup', shortcut);
  }
});
