import { useRef, useState } from 'react';
import { parseJointPoseFile } from './jointPoseFile';

const ROBOT = 'ffw_sh5_rev1';
const JOINTS = [
  ...Array.from({ length: 7 }, (_, i) => `arm_l_joint${i + 1}`),
  ...Array.from({ length: 7 }, (_, i) => `arm_r_joint${i + 1}`),
];

export function decodeArmPoseSequence(value) {
  if (!value) return [];
  let data;
  try { data = JSON.parse(atob(value)); } catch { throw new Error('Invalid arm pose sequence'); }
  if (data?.v !== 1 || data.robot_type !== ROBOT
      || JSON.stringify(data.joint_names) !== JSON.stringify(JOINTS)
      || !Array.isArray(data.points) || data.points.length > 20
      || data.points.some((point) => !Array.isArray(point) || point.length !== 14
        || point.some((value) => typeof value !== 'number' || !Number.isFinite(value)))) {
    throw new Error('Arm pose sequence needs ordered SH5 arm joints');
  }
  return data.points.map((positions, index) => ({
    positions,
    label: data.labels?.[index] ? decodeURIComponent(data.labels[index]) : `Pose ${index + 1}`,
  }));
}

export function encodeArmPoseSequence(points) {
  if (!Array.isArray(points) || points.length < 1 || points.length > 20) {
    throw new Error('Add 1–20 saved arm poses');
  }
  return btoa(JSON.stringify({
    v: 1, robot_type: ROBOT, joint_names: JOINTS,
    points: points.map(({ positions }) => positions),
    labels: points.map(({ label }) => encodeURIComponent(label)),
  }));
}

export function armPoseFromFile(contents, name) {
  const params = parseJointPoseFile(contents, ROBOT);
  if (params.enable_arms !== 'true') throw new Error(`${name}: arm pose is not enabled`);
  return {
    label: name,
    positions: ['left_positions', 'right_positions'].flatMap((key) => (
      params[key].split(',').map((value) => Number(value.trim()))
    )),
  };
}

export default function ArmPoseSequenceEditor({ poseSequence, onApplyParams }) {
  const fileInput = useRef(null);
  const [items, setItems] = useState(() => {
    try { return decodeArmPoseSequence(poseSequence); } catch { return []; }
  });
  const [message, setMessage] = useState('Add saved JointControl arm pose files in travel order.');
  const apply = (next) => {
    setItems(next);
    onApplyParams('recording', '');
    onApplyParams('pose_sequence', next.length ? encodeArmPoseSequence(next) : '');
    setMessage(next.length < 2 ? 'Add at least two arm poses to enable replay.'
      : `${next.length} arm poses attached. Save the waypoint task.`);
  };
  const addFiles = async (event) => {
    const files = Array.from(event.target.files || []);
    event.target.value = '';
    if (!files.length) return;
    try {
      if (items.length + files.length > 20 || files.some((file) => file.size > 100_000)) {
        throw new Error('Use at most 20 pose files of 100 KB each.');
      }
      const added = [];
      for (const file of files) added.push(armPoseFromFile(await file.text(), file.name));
      apply([...items, ...added]);
    } catch (error) { setMessage(error.message); }
  };
  const move = (index, shift) => {
    const next = [...items];
    [next[index], next[index + shift]] = [next[index + shift], next[index]];
    apply(next);
  };
  return (
    <section className="rounded-lg border border-[var(--mc-border,#e5e7eb)] p-3 space-y-2" aria-label="Arm pose sequence">
      <div className="text-xs font-semibold">Smooth arm pose sequence</div>
      <p className="text-xs text-[var(--mc-text-subtle)]">Use 2–20 saved JointControl arm poses. Both arms move through them in one trajectory; hands stay unchanged. Motion starts from the current arm pose.</p>
      <button type="button" className="rounded border px-2 py-1.5 text-xs"
        onClick={() => fileInput.current?.click()}>Add saved arm poses</button>
      <input ref={fileInput} type="file" multiple accept=".json,application/json"
        aria-label="JointControl arm pose files" className="hidden" onChange={addFiles} />
      {items.map((item, index) => (
        <div key={`${index}-${item.label}`} className="flex items-center gap-1 text-xs">
          <span className="min-w-0 flex-1 truncate">{index + 1}. {item.label}</span>
          <button type="button" disabled={index === 0} onClick={() => move(index, -1)}
            aria-label={`Move pose ${index + 1} up`} className="rounded border px-1 disabled:opacity-40">↑</button>
          <button type="button" disabled={index === items.length - 1} onClick={() => move(index, 1)}
            aria-label={`Move pose ${index + 1} down`} className="rounded border px-1 disabled:opacity-40">↓</button>
          <button type="button" onClick={() => apply(items.filter((_, i) => i !== index))}
            aria-label={`Remove pose ${index + 1}`} className="rounded border px-1">×</button>
        </div>
      ))}
      <p role="status" className="text-xs break-words">{message}</p>
    </section>
  );
}
