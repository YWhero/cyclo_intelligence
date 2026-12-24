import { isTargetConditionedACT, targetReady } from './targetConditioned';

const valid = { available: true, camera_ready: true, target_id: 'product-1',
  state: 'tracking', published_frames: 10, mask_age_ms: 80 };

test('recognizes the downloaded model directory and checkpoint path', () => {
  const root = '/workspace/model/lerobot/Dongkkka/Task000905-RightHand-TargetConditioned-ACT-50k';
  expect(isTargetConditionedACT(root)).toBe(true);
  expect(isTargetConditionedACT(`${root}/checkpoints/step-050000.pt`)).toBe(true);
  expect(isTargetConditionedACT('/workspace/model/lerobot/other-act')).toBe(false);
});

test('requires a current visible tracked product before inference starts', () => {
  expect(targetReady(valid)).toBe(true);
  for (const changed of [
    { mask_age_ms: 151 }, { mask_age_ms: null }, { mask_age_ms: -1 },
    { state: 'occluded' }, { state: 'lost' }, { available: false },
    { camera_ready: false }, { published_frames: 0 }, { target_id: null },
  ]) expect(targetReady({ ...valid, ...changed })).toBe(false);
});
