export function isTargetConditionedACT(path) {
  return String(path || '').split('/').includes('Task000905-RightHand-TargetConditioned-ACT-50k');
}

export function targetReady(status) {
  const age = Number(status?.mask_age_ms);
  return Boolean(status?.available && status?.camera_ready && status?.target_id
    && status?.state === 'tracking' && status?.published_frames > 0
    && status?.mask_age_ms != null && Number.isFinite(age) && age >= 0 && age <= 150);
}
