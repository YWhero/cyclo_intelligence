import { act, fireEvent, render, screen } from '@testing-library/react';
import HeadDepthPreview from './HeadDepthPreview';

jest.mock('react-redux', () => ({ useSelector: (fn) => fn({ ros: { rosHost: '192.168.6.2' } }) }));

afterEach(() => jest.useRealTimers());

test('uses the colorized preview stream and closes it when Record is inactive', () => {
  const { rerender } = render(<HeadDepthPreview />);
  const image = screen.getByRole('img', { name: 'Head camera depth' });
  expect(image.src).toContain('192.168.6.2:7085/stream?type=ros_compressed&topic=/preview/head_depth/image');
  expect(screen.getByText(/Near \(red\)/)).toBeInTheDocument();
  rerender(<HeadDepthPreview isActive={false} />);
  expect(screen.queryByRole('img')).not.toBeInTheDocument();
});

test('retries failed streams and cancels the retry after unmount', () => {
  jest.useFakeTimers();
  const { unmount } = render(<HeadDepthPreview />);
  fireEvent.error(screen.getByRole('img'));
  expect(screen.getByText('Reconnecting depth preview…')).toBeInTheDocument();
  act(() => jest.advanceTimersByTime(2000));
  expect(screen.getByRole('img').src).toContain('t=1');
  fireEvent.error(screen.getByRole('img'));
  unmount();
  expect(jest.getTimerCount()).toBe(0);
});
