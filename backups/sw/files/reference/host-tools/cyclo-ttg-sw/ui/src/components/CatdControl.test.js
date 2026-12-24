import React from 'react';
import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import CatdControl from './CatdControl';

test('sends the switch and reset to the inference API and displays the returned state', async () => {
  let status = { enabled: false, mode: 'g2_l2_urdf', anchor: 'zero_anchored', reset_on_policy_start: false,
    ready: false, gf: [], errors: {} };
  const prior = global.fetch;
  global.fetch = jest.fn(async (path, options) => {
    if (options?.method === 'PUT') status = { ...status, ...JSON.parse(options.body) };
    return { ok: true, json: async () => status };
  });
  try {
    const view = render(<CatdControl active />);
    const toggle = screen.getByRole('switch', { name: 'CATD' });
    await waitFor(() => expect(toggle).toHaveTextContent('OFF'));
    fireEvent.click(toggle);
    await waitFor(() => expect(toggle).toHaveAttribute('aria-checked', 'true'));
    expect(screen.getByRole('status')).toHaveTextContent('Waiting for sensors');
    fireEvent.click(screen.getByText('CATD settings'));
    fireEvent.click(screen.getByRole('button', { name: 'Reset CATD baseline' }));
    await waitFor(() => expect(global.fetch).toHaveBeenCalledWith('/api/inference/catd/reset', { method: 'POST' }));
    await waitFor(() => expect(toggle).toBeEnabled());
    fireEvent.click(toggle);
    await waitFor(() => expect(toggle).toHaveTextContent('OFF'));
    view.unmount();
  } finally {
    global.fetch = prior;
  }
});
