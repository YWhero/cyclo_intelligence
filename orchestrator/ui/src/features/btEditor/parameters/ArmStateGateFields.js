import React, { useEffect, useRef, useState } from 'react';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';
import { useRosServiceCaller } from '../../../hooks/useRosServiceCaller';
import BtParameterInput from './BtParameterInput';
import { ARM_GATE_DISTANCE_MODES, armStateGateParams, captureJointTargets, defaultGraspJoints, heightGateProblem, distanceGateProblem,
  makeArmGateReference, parseArmGateReference, ttgGateProblem } from './armStateGateConfig';

const bool = (value) => value === true || value === 'true';

function TtgReading({ message, maxAge }) {
  let sample;
  try { sample = JSON.parse(message || 'null'); } catch { /* Ignore malformed telemetry. */ }
  const stamp = sample?.timestamp;
  const expires = (stamp + Number(maxAge)) * 1000;
  const [, refresh] = useState(0);
  useEffect(() => {
    const remaining = expires - Date.now();
    if (!(remaining > 0 && remaining < 2147483647)) return undefined;
    const timer = setTimeout(() => refresh((v) => v + 1), remaining + 1);
    return () => clearTimeout(timer);
  }, [expires]);
  let text = 'Waiting for a GR00T TTG prediction…';
  if (sample?.available === true && Number.isFinite(sample.seconds) && sample.seconds >= 0
      && Number.isFinite(stamp)) {
    const now = Date.now();
    text = stamp * 1000 <= now && now <= expires
      ? `Current TTG: ${sample.seconds.toFixed(3)} s`
      : 'TTG prediction is stale';
  }
  return <p role="status" className="text-sm font-medium text-[var(--mc-text)]">{text}</p>;
}

function DistanceCapture({ params: p, onChange }) {
  const { callService } = useRosServiceCaller();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('');
  const mounted = useRef(true);
  useEffect(() => { mounted.current = true; return () => { mounted.current = false; }; }, []);
  const capture = async () => {
    setBusy(true);
    try {
      const result = await callService('/bt/arm_state_gate_distances', 'std_srvs/srv/Trigger', {}, 3000);
      if (!mounted.current) return;
      if (!result.success) throw new Error(result.message || 'Distance capture unavailable.');
      const reading = JSON.parse(result.message).readings?.[p.condition_mode];
      if (!reading || reading.error) throw new Error(reading?.error || 'Waiting for fresh distance TF.');
      const suffix = p.condition_mode === 'hand_mount_distance' ? 'hand_frame' : 'thumb_frame';
      if (reading.left_frame !== p[`left_${suffix}`] || reading.right_frame !== p[`right_${suffix}`]) {
        throw new Error('Capture uses the default robot frames. For custom frames, enter the target distance manually.');
      }
      if (!Number.isFinite(reading.distance_m) || reading.distance_m < 0) throw new Error('Invalid distance feedback.');
      onChange('distance_target_m', reading.distance_m.toFixed(4));
      setMessage(`Captured ${reading.distance_m.toFixed(4)} m. No motion command was sent.`);
    } catch (error) { if (mounted.current) setMessage(error.message); }
    finally { if (mounted.current) setBusy(false); }
  };
  return <div className="space-y-1">
    <button type="button" disabled={busy} onClick={capture}
      className="px-2 py-1 rounded border border-[var(--mc-border-strong)] text-xs disabled:opacity-40">
      {busy ? 'Reading distance…' : 'Capture current distance'}
    </button>
    {message && <p role="status" className="text-xs text-[var(--mc-text-subtle)]">{message}</p>}
  </div>;
}

export default function ArmStateGateFields({ params, onChange, robotType, commitTargetJointSelection }) {
  const p = armStateGateParams(params, robotType);
  const ttgMode = p.condition_mode === 'ttg';
  const heightOnly = p.condition_mode === 'height_only';
  const heightMode = heightOnly || p.condition_mode === 'height_and_hand';
  const distanceMode = ARM_GATE_DISTANCE_MODES.includes(p.condition_mode);
  const sides = p.arm_side === 'both' ? ['left', 'right'] : [p.arm_side];
  const [captureError, setCaptureError] = useState('');
  const fileInput = useRef(null);
  const leftFrame = p.left_hand_frame;
  const rightFrame = p.right_hand_frame;
  const storedLeftFrame = params.left_hand_frame;
  const storedRightFrame = params.right_hand_frame;
  useEffect(() => {
    if (!heightMode && p.condition_mode !== 'hand_mount_distance') return;
    for (const [key, current, stored] of [
      ['left_hand_frame', leftFrame, storedLeftFrame], ['right_hand_frame', rightFrame, storedRightFrame],
    ]) {
      if (current !== stored) onChange(key, current);
    }
  }, [heightMode, p.condition_mode, leftFrame, rightFrame, storedLeftFrame, storedRightFrame, onChange]);
  const { topicData } = useNavigationRosTopic(ttgMode ? '/groot/ttg' : distanceMode || heightOnly ? null : '/joint_states', {
    staleMs: ttgMode ? 0 : 1000, throttleMs: 100,
  });
  const change = (key, value) => {
    onChange(key, value);
    if (key === 'condition_mode' && value === 'ttg' && Number(p.feedback_timeout_sec) === 1) {
      onChange('feedback_timeout_sec', '3');
    }
    if (key === 'condition_mode' && value !== 'joint_pose' && Number(p.hold_sec) === 0) {
      onChange('hold_sec', '0.5');
    }
  };
  const field = (key, label, hint = '') => (
    <div key={key} data-testid={`gate-${key}`}>
      <label className="block text-xs font-medium mb-1 text-[var(--mc-text-muted)]">{label || key}</label>
      <BtParameterInput paramName={key} value={p[key] ?? ''} nodeType="ArmStateGate"
        localParams={p} robotType={robotType} handleChange={change}
        commitTargetJointSelection={commitTargetJointSelection} />
      {hint && <p className="mt-1 text-xs text-[var(--mc-text-subtle)]">{hint}</p>}
    </div>
  );
  const capture = (side, group) => {
    try {
      if (!topicData?.data || topicData.stale) throw new Error('Waiting for fresh /joint_states.');
      const namesKey = group === 'arm' ? `${side}_target_joints` : `${side}_hand_joints`;
      const valuesKey = group === 'arm' ? `${side}_target_positions` : `${side}_hand_target_positions`;
      const names = p[namesKey] || (group === 'arm'
        ? Array.from({ length: 7 }, (_, i) => `arm_${side === 'right' ? 'r' : 'l'}_joint${i + 1}`).join(', ')
        : defaultGraspJoints(robotType, side));
      const positions = captureJointTargets(names, topicData.data);
      onChange(namesKey, names);
      onChange(valuesKey, positions);
      setCaptureError('');
    } catch (error) { setCaptureError(error.message); }
  };
  const clear = (side, group) => {
    if (group === 'arm') {
      onChange(`${side}_target_joints`, ''); onChange(`${side}_target_positions`, '');
    } else {
      for (const suffix of ['hand_joints', 'hand_target_positions', 'hand_min_positions', 'hand_max_positions']) onChange(`${side}_${suffix}`, '');
    }
  };
  const targetFields = (side, group) => (
    <details key={`${side}-${group}`} open className="rounded-lg border border-[var(--mc-border)] p-2 space-y-2">
      <summary className="text-xs font-medium cursor-pointer">{side} {group} target</summary>
      <div className="flex gap-2 text-xs text-[var(--mc-text)]">
        <button type="button" onClick={() => capture(side, group)}
          className="px-2 py-1 rounded border border-[var(--mc-border-strong)]">Capture {side} {group}</button>
        <button type="button" onClick={() => clear(side, group)}
          className="px-2 py-1 rounded border border-[var(--mc-border-strong)]">Clear {side} {group}</button>
      </div>
      {group === 'hand' && <p className="text-xs text-[var(--mc-text-subtle)]">Capture selected joints. Empty SH5 selection uses flexion joints 6, 10, 14, 18.</p>}
      {field(group === 'arm' ? `${side}_target_joints` : `${side}_hand_joints`, 'Joint names')}
      {field(group === 'arm' ? `${side}_target_positions` : `${side}_hand_target_positions`, 'Target positions (rad)', 'Capture the current pose or enter target values. All selected joints must be within tolerance.')}
      {group === 'hand' && !p[`${side}_hand_target_positions`] && p[`${side}_hand_min_positions`] && (
        <p className="text-xs text-[var(--mc-text-subtle)]">Legacy min/max ranges are active. Capture a hand target to use target ± tolerance.</p>
      )}
    </details>
  );
  const loadReference = async (event) => {
    const file = event.target.files?.[0];
    event.target.value = '';
    if (!file) return;
    try {
      const next = parseArmGateReference(await file.text(), robotType);
      Object.entries(next).forEach(([key, value]) => onChange(key, value));
      setCaptureError('');
    } catch (error) { setCaptureError(error.message); }
  };
  const saveReference = () => {
    try {
      const file = makeArmGateReference(p, robotType);
      const url = URL.createObjectURL(new Blob([JSON.stringify(file, null, 2)], { type: 'application/json' }));
      const link = document.createElement('a');
      link.href = url; link.download = 'arm-state-gate-reference.json'; link.click();
      URL.revokeObjectURL(url);
      setCaptureError('');
    } catch (error) { setCaptureError(error.message); }
  };
  const problem = ttgGateProblem(p) || heightGateProblem(p) || distanceGateProblem(p);
  return (
    <div className="space-y-3" data-testid="arm-state-gate-fields">
      {field('condition_mode', 'Condition')}
      {!ttgMode && !distanceMode && field('arm_side', 'Observe arms')}
      <div className="flex gap-2 text-xs text-[var(--mc-text)]">
          <button type="button" onClick={() => fileInput.current?.click()}
            className="px-2 py-1 rounded border border-[var(--mc-border-strong)]">Load completion reference</button>
          <button type="button" onClick={saveReference}
            className="px-2 py-1 rounded border border-[var(--mc-border-strong)]">Save reference</button>
          <input ref={fileInput} type="file" accept=".json,application/json" aria-label="Completion reference file"
            className="hidden" onChange={loadReference} />
      </div>
      {field('start_delay_sec', 'Start checking after (s)', 'Time from entering this block before completion is checked. The hold timer starts after this delay.')}
      {ttgMode ? <>
        <TtgReading message={topicData?.data?.data} maxAge={p.feedback_timeout_sec} />
        {params.ttg_threshold_frames != null && params.ttg_threshold_sec == null && (
          <p role="alert">Legacy limit of {params.ttg_threshold_frames} frames is active. Divide by the original inference Hz to enter seconds.</p>
        )}
        {field('ttg_threshold_sec', 'GR00T TTG ≤ (s)', 'Finish when predicted time to goal stays at or below this many seconds. Add SendCommand STOP next to stop inference.')}
        {field('feedback_timeout_sec', 'Maximum prediction age (s)', 'Missing or stale /groot/ttg predictions reset the hold. A positive hold requires multiple predictions.')}
      </> : distanceMode ? <>
        <p className="text-xs text-[var(--mc-text-subtle)]">{p.condition_mode === 'hand_mount_distance'
          ? '3D straight-line distance between the left and right hand mounting-frame origins.'
          : '3D straight-line distance between the last thumb motor axes (joint4 origins), not the skin fingertips.'}</p>
        {field('distance_rule', 'Distance rule', 'within_tolerance: target ± tolerance; at_most: distance ≤ target; at_least: distance ≥ target.')}
        {field('distance_target_m', 'Target distance (m)')}
        {p.distance_rule === 'within_tolerance' && field('distance_tolerance_m', 'Distance tolerance ± (m)', 'Example: 0.30 ± 0.03 m accepts 0.27–0.33 m.')}
        <DistanceCapture key={`${p.condition_mode}-${p.left_hand_frame}-${p.right_hand_frame}-${p.left_thumb_frame}-${p.right_thumb_frame}`} params={p} onChange={onChange} />
        <details className="space-y-2">
          <summary className="text-xs cursor-pointer text-[var(--mc-text-muted)]">Distance frames & feedback</summary>
          {['left', 'right'].map((side) => field(p.condition_mode === 'hand_mount_distance' ? `${side}_hand_frame` : `${side}_thumb_frame`, `${side} frame`))}
          {field('feedback_timeout_sec', 'Maximum TF age (s)')}
        </details>
        <p className="text-xs text-[var(--mc-text-subtle)]">Both hands are observed. Height, work-area visits and arm/hand joint targets are inactive in this condition.</p>
      </> : heightMode ? <>
        <p className="text-xs text-[var(--mc-text-subtle)]">
          {heightOnly
            ? 'Observe only: selected hand height ≥ finish height → hold → next block. Joint targets and work-area visits are inactive.'
            : 'Observe only: raised hand + hand target tolerance → hold → next block. Add SendCommand STOP after this gate.'}
        </p>
        {field('height_min_m', 'Finish height ≥ (m)', 'Hand-frame height relative to the reference frame. Set from your task; no robot motion is issued.')}
        {!heightOnly && field('require_work_visit', 'Require work-area visit first')}
        {!heightOnly && bool(p.require_work_visit) && field('work_height_max_m', 'Work-area height ≤ (m)', 'A separate visit below this height is required before completion can pass.')}
        <details className="space-y-2">
          <summary className="text-xs cursor-pointer text-[var(--mc-text-muted)]">Frames & feedback</summary>
          {field('height_reference_frame', 'Reference frame')}
          {sides.map((side) => field(`${side}_hand_frame`, `${side} hand frame`))}
          {field('feedback_timeout_sec', 'Maximum feedback age (s)', 'Missing or stale TF / hand feedback resets the completion hold.')}
        </details>
      </> : <>
        {sides.map((side) => targetFields(side, 'arm'))}
        {field('joint_threshold', 'Arm tolerance ± (rad)')}
        <details className="space-y-2">
          <summary className="text-xs cursor-pointer text-[var(--mc-text-muted)]">Gripper close → open event</summary>
          {sides.map((side) => <React.Fragment key={side}>
            {field(`detect_${side}_gripper`)}
            {bool(p[`detect_${side}_gripper`]) && field(`${side}_gripper_joint`)}
          </React.Fragment>)}
          {field('gripper_closed_value')}{field('gripper_open_value')}{field('gripper_threshold')}
        </details>
      </>}
      {!ttgMode && !distanceMode && !heightOnly && <>
      {sides.map((side) => targetFields(side, 'hand'))}
      {field('hand_threshold', 'Hand tolerance ± (rad)', 'Example: target 0.60 ± 0.25 accepts 0.35–0.85 rad. This changes detection only, not motor control.')}
      <p className="text-xs text-[var(--mc-text-subtle)]">{heightMode
        ? 'Set a hand target for each selected side. Hand shape alone does not prove object contact.'
        : 'Capture the pose to detect. Clear the arm or hand group to ignore it; keep at least one group per side.'}</p>
      <details className="space-y-2">
        <summary className="text-xs cursor-pointer text-[var(--mc-text-muted)]">Advanced: legacy hand ranges</summary>
        {sides.map((side) => <React.Fragment key={side}>
          {field(`${side}_hand_min_positions`, `${side} minimum (rad)`)}
          {field(`${side}_hand_max_positions`, `${side} maximum (rad)`)}
        </React.Fragment>)}
        <p className="text-xs text-[var(--mc-text-subtle)]">Used only when hand targets are empty. Target positions take priority.</p>
      </details>
      </>}
      {captureError && <p role="alert" className="text-xs text-amber-600">{captureError}</p>}
      {problem && <p role="status" className="text-xs text-amber-600">{problem}</p>}
      {field('hold_sec', 'Continuous hold (s)', 'Use 0.5 s as an initial completion hold; 0 means immediate.')}
      {field('timeout_sec', 'Timeout (s)', 'Includes the start delay. 0 = unlimited. A timeout fails the task; the following STOP block is not reached.')}
    </div>
  );
}
