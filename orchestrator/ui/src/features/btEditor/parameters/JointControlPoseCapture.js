import React, { useEffect, useRef, useState } from 'react';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';
import {
  captureJointControlGroup, captureJointControlPose, makeJointPoseFile, parseJointPoseFile,
} from './jointPoseFile';

const GROUPS = [
  ['head', 'Head'], ['lift', 'Lift'], ['arms', 'Both arms'], ['hands', 'Both hands'], ['all', 'All'],
];

export default function JointControlPoseCapture({ robotType, nodeLabel, onApplyParams }) {
  const [live, setLive] = useState(false);
  useEffect(() => {
    if (!live) return undefined;
    const timer = window.setTimeout(() => setLive(false), 30000);
    return () => window.clearTimeout(timer);
  }, [live]);
  const { topicData } = useNavigationRosTopic(live ? '/joint_states' : null, { staleMs: 1500, throttleMs: 100 });
  const { topicData: handTopicData } = useNavigationRosTopic(live ? '/arm_hand/joint_states' : null, { staleMs: 1500, throttleMs: 100 });
  const fileInput = useRef(null);
  const [captured, setCaptured] = useState({});
  const [capturedAt, setCapturedAt] = useState('');
  const [message, setMessage] = useState('');
  // Reject malformed samples before merging so positions never shift to another joint.
  const samples = [handTopicData?.data, topicData?.data].filter((sample) => (
    Array.isArray(sample?.name) && sample.name.length > 0
    && sample.name.length === sample.position?.length
  ));
  const pose = samples.length ? {
    name: samples.flatMap((sample) => sample.name),
    position: samples.flatMap((sample) => Array.from(sample.position)),
  } : null;

  const feedbackStatus = !live ? 'Enable live capture to read the current pose for 30 seconds.'
    : !pose ? 'Waiting for fresh /joint_states…'
      : !samples.includes(topicData?.data) ? 'Hand feedback received. Waiting for /joint_states…'
        : 'Live joint feedback received. Choose a group to capture.';

  const apply = (updates) => Object.entries(updates).forEach(([key, value]) => onApplyParams(key, value));

  const capture = (group) => {
    if (!live || !pose) { setMessage('Fresh /joint_states are unavailable'); return; }
    try {
      const updates = group === 'all' ? captureJointControlPose(pose) : captureJointControlGroup(group, pose);
      apply(updates);
      setCaptured((previous) => ({ ...previous, ...updates }));
      setCapturedAt(new Date().toISOString());
      setMessage(`${GROUPS.find(([key]) => key === group)[1]} pose captured and applied`);
    } catch (error) { setMessage(error.message); }
  };

  const saveFile = () => {
    try {
      const contents = JSON.stringify(makeJointPoseFile(captured, robotType, capturedAt), null, 2);
      const url = URL.createObjectURL(new Blob([contents], { type: 'application/json' }));
      const link = document.createElement('a');
      link.href = url;
      link.download = `${String(nodeLabel || 'joint_control').replace(/[^a-zA-Z0-9_-]/g, '_')}_pose.json`;
      document.body.appendChild(link);
      link.click();
      link.remove();
      window.setTimeout(() => URL.revokeObjectURL(url), 1000);
      setMessage('Pose file saved. Use Load pose file to apply it to a JointControl block.');
    } catch (error) { setMessage(error.message); }
  };

  const loadFile = async (event) => {
    const file = event.target.files?.[0];
    event.target.value = '';
    if (!file) return;
    try {
      if (file.size > 100_000) throw new Error('Pose file is too large.');
      const updates = parseJointPoseFile(await file.text(), robotType);
      apply(updates);
      setCaptured(updates);
      setCapturedAt(new Date().toISOString());
      setMessage(`Loaded ${file.name} into JointControl`);
    } catch (error) { setMessage(error.message); }
  };

  return (
    <section className="rounded-lg border border-[var(--mc-border,#e5e7eb)] p-3 space-y-2" aria-label="JointControl pose capture">
      <div className="text-xs font-semibold">Capture current robot pose</div>
      <div className="text-xs text-[var(--mc-text-subtle)]">Capture head, lift, both arms and both 20-joint hands from live joint feedback. Capturing fills the block parameters.</div>
      <button type="button" onClick={() => { setMessage(''); setLive(value => !value); }} className="rounded border px-2 py-1.5 text-xs">
        {live ? 'Stop live capture' : 'Enable live capture'}
      </button>
      <div className="grid grid-cols-2 gap-2">
        {GROUPS.map(([group, label]) => (
          <button key={group} type="button" disabled={!live || !pose} onClick={() => capture(group)}
            className="rounded border border-[var(--mc-border-strong,#d1d5db)] px-2 py-1.5 text-xs disabled:opacity-40">
            Capture {label}
          </button>
        ))}
      </div>
      <div className="flex gap-2">
        <button type="button" disabled={!Object.keys(captured).length} onClick={saveFile}
          className="flex-1 rounded border border-[var(--mc-border-strong,#d1d5db)] px-2 py-1.5 text-xs disabled:opacity-40">
          Save pose file
        </button>
        <button type="button" onClick={() => fileInput.current?.click()}
          className="flex-1 rounded border border-[var(--mc-border-strong,#d1d5db)] px-2 py-1.5 text-xs">
          Load pose file
        </button>
        <input ref={fileInput} type="file" accept=".json,application/json" onChange={loadFile}
          aria-label="JointControl pose file" className="hidden" />
      </div>
      <p role="status" className="text-xs text-[var(--mc-text-subtle)] break-words">
        {feedbackStatus}
        {message && <span className="block">{message}</span>}
      </p>
    </section>
  );
}
