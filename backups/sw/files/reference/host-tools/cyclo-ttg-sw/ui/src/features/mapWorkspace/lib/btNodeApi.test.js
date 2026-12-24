import { getBtNodeReadiness } from './btNodeApi';

const originalFetch = global.fetch;
const originalTimeout = AbortSignal.timeout;

afterEach(() => {
  global.fetch = originalFetch;
  if (originalTimeout) AbortSignal.timeout = originalTimeout;
  else delete AbortSignal.timeout;
  jest.restoreAllMocks();
});

test('keeps ordinary readiness polls discovery-only', async () => {
  global.fetch = jest.fn().mockResolvedValue({ ok: true, text: async () => '{"ready":false}' });
  await expect(getBtNodeReadiness()).resolves.toEqual({ ready: false });
  expect(fetch).toHaveBeenCalledWith('/api/bt/readiness', undefined);
});

test('requests bounded server-side confirmation for activation', async () => {
  const signal = new AbortController().signal;
  const timeout = jest.fn().mockReturnValue(signal);
  AbortSignal.timeout = timeout;
  global.fetch = jest.fn().mockResolvedValue({ ok: true, text: async () => '{"ready":true}' });
  await expect(getBtNodeReadiness({ confirm: true })).resolves.toEqual({ ready: true });
  expect(fetch).toHaveBeenCalledWith('/api/bt/readiness?confirm=true', { signal });
  expect(timeout).toHaveBeenCalledWith(3000);
});

test('preserves the reason returned by a failed readiness endpoint', async () => {
  global.fetch = jest.fn().mockResolvedValue({
    ok: false, status: 503, text: async () => '{"ready":false,"reason":"ROS context is unavailable"}',
  });
  await expect(getBtNodeReadiness()).rejects.toThrow('ROS context is unavailable');
});
