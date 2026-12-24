import { act, renderHook, waitFor } from '@testing-library/react';
import useCycleHome from './useCycleHome';

const response = (value, ok = true) => ({ ok, json: async () => value });
afterEach(() => jest.restoreAllMocks());

test('polling alone never moves the robot; explicit home posts the selected robot', async () => {
  global.fetch = jest.fn().mockResolvedValue(response({ status: 'idle', supported_robots: ['ffw_sh5_rev1'] }));
  const { result, unmount } = renderHook(useCycleHome);
  await waitFor(() => expect(result.current.status.status).toBe('idle'));
  expect(fetch.mock.calls.every(([, options]) => !options)).toBe(true);
  fetch.mockResolvedValueOnce(response({ status: 'running', stage: 'Stopping inference' }));
  await act(async () => { await result.current.start('ffw_sh5_rev1'); });
  expect(fetch).toHaveBeenLastCalledWith('/api/inference/cycle-home', expect.objectContaining({ method: 'POST', body: '{"robot_type":"ffw_sh5_rev1"}' }));
  expect(result.current.busy).toBe(true);
  await act(async () => { await result.current.cancel(); });
  expect(fetch).toHaveBeenLastCalledWith('/api/inference/cycle-home/cancel', { method: 'POST' });
  unmount();
});

test('a rejected home request surfaces the server error and releases the pending lock', async () => {
  global.fetch = jest.fn().mockResolvedValue(response({ status: 'idle', supported_robots: ['ffw_sh5_rev1'] }));
  const { result, unmount } = renderHook(useCycleHome);
  await waitFor(() => expect(result.current.status.status).toBe('idle'));
  fetch.mockResolvedValueOnce(response({ detail: 'Robot preparation is already running' }, false));
  await act(async () => { await result.current.start('ffw_sh5_rev1'); });
  expect(result.current.error).toBe('Robot preparation is already running');
  expect(result.current.busy).toBe(false);
  unmount();
});
