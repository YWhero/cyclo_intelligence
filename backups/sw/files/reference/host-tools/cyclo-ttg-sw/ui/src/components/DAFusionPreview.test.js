import React from 'react';
import { render, screen } from '@testing-library/react';
import { useSelector } from 'react-redux';
import DAFusionPreview from './DAFusionPreview';
jest.mock('react-redux', () => ({ useSelector: jest.fn() }));
beforeEach(() => useSelector.mockImplementation(fn => fn({ ros: { rosHost: '192.168.6.2' } })));
test('Record preview requests the DA-Fusion overlay stream', () => {
  render(<DAFusionPreview />);
  expect(screen.getByRole('img', { name: 'DA-Fusion instance masks' }).src)
    .toContain('/stream?type=ros_compressed&topic=/preview/dafusion/image');
});
test('inactive Record tab opens no segmentation stream', () => {
  render(<DAFusionPreview isActive={false} />);
  expect(screen.queryByRole('img')).not.toBeInTheDocument();
});
