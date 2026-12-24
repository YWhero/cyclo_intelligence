import React from 'react';
import { act, fireEvent, render, screen } from '@testing-library/react';
import GrootAttentionPreview from './GrootAttentionPreview';

test.each([[0, true], [15000, false]])('first frame age %i ms', async (age, visible) => {
  const original = global.fetch;
  const date = new Date('2026-01-01T00:00:00Z');
  global.fetch = jest.fn().mockResolvedValue({
    ok: true, headers: { get: () => date.toUTCString() },
    json: async () => ({ frame_id: String((date.getTime() - age) * 1e6), layer: 12, views: [
      { camera: 'wrist', jpeg: 'abc' }, { camera: 'cam_left_head', jpeg: 'def' },
    ] }),
  });
  try {
    let view;
    await act(async () => { view = render(<GrootAttentionPreview running />); });
    expect(Boolean(screen.queryByRole('img'))).toBe(visible);
    if (visible) {
      expect(screen.getByRole('img')).toHaveAccessibleName(/cam_left_head/);
      expect(screen.getByRole('button')).toHaveTextContent('Layer 12');
      fireEvent.change(screen.getByRole('combobox'), { target: { value: 'wrist' } });
      expect(screen.getByRole('img')).toHaveAttribute('src', 'data:image/jpeg;base64,abc');
    }
    view.rerender(<GrootAttentionPreview running={false} />);
    expect(screen.queryByRole('img')).toBeNull();
  } finally { global.fetch = original; }
});
