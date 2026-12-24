import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import ViTacFormerTaskSetup from './ViTacFormerTaskSetup';
afterEach(() => jest.restoreAllMocks());
test('selection persists independently of preparation and only prepare moves the robot', async () => {
  global.fetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({ status: 'unprepared' }) });
  const change = jest.fn();
  const { rerender } = render(<ViTacFormerTaskSetup selectedTask="Task905" disabled={false} robotMode onChange={change} />);
  await waitFor(() => expect(fetch).toHaveBeenCalledTimes(1));
  expect(screen.getByLabelText('Task / start pose')).toHaveValue('Task905');
  fireEvent.change(screen.getByLabelText('Task / start pose'), { target: { value: 'Task943' } });
  expect(change).toHaveBeenCalledWith('Task943');
  expect(fetch).toHaveBeenCalledTimes(1);
  rerender(<ViTacFormerTaskSetup selectedTask="Task943" disabled={false} robotMode onChange={change} />);
  expect(screen.getByLabelText('Task / start pose')).toHaveValue('Task943');
  fireEvent.click(screen.getByRole('button', { name: 'Prepare robot' }));
  await waitFor(() => expect(fetch).toHaveBeenCalledWith('/api/vitacformer/tasks/Task943/prepare', { method: 'POST' }));
});
test('running inference disables selection and preparation', async () => {
  global.fetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({ status: 'unprepared' }) });
  render(<ViTacFormerTaskSetup selectedTask="Task905" disabled robotMode onChange={jest.fn()} />);
  await waitFor(() => expect(fetch).toHaveBeenCalledTimes(1));
  expect(screen.getByLabelText('Task / start pose')).toBeDisabled();
  expect(screen.getByRole('button', { name: 'Prepare robot' })).toBeDisabled();
});
test('simulation permits selection while blocking physical preparation', async () => {
  global.fetch = jest.fn().mockResolvedValue({ ok: true, json: async () => ({ status: 'ready', task: 'Task905' }) });
  const change = jest.fn();
  render(<ViTacFormerTaskSetup selectedTask="Task943" disabled={false} onChange={change} />);
  await waitFor(() => expect(fetch).toHaveBeenCalledTimes(1));
  expect(screen.getByLabelText('Task / start pose')).toBeEnabled();
  expect(screen.getByLabelText('Task / start pose')).toHaveValue('Task943');
  fireEvent.change(screen.getByLabelText('Task / start pose'), { target: { value: 'Task905' } });
  expect(change).toHaveBeenCalledWith('Task905');
  expect(fetch).toHaveBeenCalledTimes(1);
  expect(screen.getByRole('button', { name: 'Prepare robot' })).toBeDisabled();
  expect(screen.getByText('Select Real Robot Deploy to prepare the physical robot.')).toBeInTheDocument();
});
