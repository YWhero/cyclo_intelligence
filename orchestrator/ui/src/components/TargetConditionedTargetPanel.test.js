import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import TargetConditionedTargetPanel from './TargetConditionedTargetPanel';

const originalFetch = global.fetch;
const originalPointerEvent = window.PointerEvent;
beforeEach(() => {
  window.PointerEvent = MouseEvent;
  global.fetch = jest.fn(async (url, options) => ({ ok: true, json: async () => {
    if (url.endsWith('/status')) return { available: true, state: 'idle', camera_ready: true };
    if (url.endsWith('/frame')) return { frame_id: 'head-frame-123', image_base64: '/9j/2Q==', width: 1280, height: 720 };
    return { state: options ? 'selecting' : 'idle' };
  } }));
});
afterEach(() => { global.fetch = originalFetch; window.PointerEvent = originalPointerEvent; });

test('submits the clicked preview frame and image-space product rectangle', async () => {
  render(<TargetConditionedTargetPanel />);
  const open = screen.getByRole('button', { name: '제품 선택 · 확인' });
  await waitFor(() => expect(open).toBeEnabled());
  fireEvent.click(open);
  const image = await screen.findByAltText('왼쪽 헤드 카메라와 선택 제품 마스크');
  const canvas = image.parentElement;
  canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 640, height: 360 });
  fireEvent.pointerDown(canvas, { button: 0, clientX: 50, clientY: 40, pointerId: 1 });
  fireEvent.pointerMove(canvas, { clientX: 120, clientY: 100, pointerId: 1 });
  fireEvent.pointerUp(canvas, { clientX: 120, clientY: 100, pointerId: 1 });
  await waitFor(() => expect(global.fetch).toHaveBeenCalledWith('/api/tc-act/select', expect.anything()));
  const call = global.fetch.mock.calls.find(([url]) => url.endsWith('/select'));
  expect(JSON.parse(call[1].body)).toEqual({ frame_id: 'head-frame-123', box: [100, 80, 240, 200] });
});

test('keeps the preview available and blocks target replacement while inference runs', async () => {
  render(<TargetConditionedTargetPanel running />);
  const open = screen.getByRole('button', { name: '제품 선택 · 확인' });
  await waitFor(() => expect(open).toBeEnabled());
  fireEvent.click(open);
  expect(screen.getByText('추론을 일시 정지한 뒤 제품을 변경하세요.')).toBeInTheDocument();
  const image = await screen.findByAltText('왼쪽 헤드 카메라와 선택 제품 마스크');
  fireEvent.pointerDown(image.parentElement, { button: 0, clientX: 50, clientY: 40 });
  fireEvent.pointerUp(image.parentElement, { clientX: 50, clientY: 40 });
  expect(global.fetch.mock.calls.some(([url]) => url.endsWith('/select'))).toBe(false);
});
