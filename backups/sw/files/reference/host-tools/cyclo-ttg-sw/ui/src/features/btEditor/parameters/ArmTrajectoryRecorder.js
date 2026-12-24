import { useEffect, useRef, useState } from 'react';
import { useNavigationRosTopic } from '../../../hooks/useNavigationRosTopic';

const JOINTS = [
  ...Array.from({ length: 7 }, (_, i) => `arm_l_joint${i + 1}`),
  ...Array.from({ length: 7 }, (_, i) => `arm_r_joint${i + 1}`),
  ...Array.from({ length: 20 }, (_, i) => `finger_l_joint${i + 1}`),
  ...Array.from({ length: 20 }, (_, i) => `finger_r_joint${i + 1}`),
];
const MAX_SECONDS = 30;
const SAMPLE_MS = 50;
const FILE_SCHEMA = 'cyclo_arm_hand_trajectory_v1';

function validateSamples(samples) {
  if (!Array.isArray(samples) || samples.length < 2 || samples.length > 600
      || samples[0]?.[0] !== 0 || samples.at(-1)?.[0] < .1) {
    throw new Error('Recording needs 2–600 samples spanning at least 0.1 seconds.');
  }
  let previous = -1;
  samples.forEach((sample) => {
    if (!Array.isArray(sample) || sample.length !== JOINTS.length + 1
        || sample.some((value) => typeof value !== 'number' || !Number.isFinite(value))
        || sample[0] <= previous || sample[0] > MAX_SECONDS) {
      throw new Error('Recording has invalid joint positions or timestamps.');
    }
    previous = sample[0];
  });
  return samples;
}

export function encodeArmRecording(samples) {
  return btoa(JSON.stringify({ v: 1, robot_type: 'ffw_sh5_rev1', samples }));
}

export function makeArmRecordingFile(recording) {
  let data;
  if (typeof recording !== 'string' || recording.length > 700_000) {
    throw new Error('Attached recording is invalid.');
  }
  try { data = JSON.parse(atob(recording)); } catch { throw new Error('Attached recording is invalid.'); }
  if (data?.v !== 1 || data.robot_type !== 'ffw_sh5_rev1') {
    throw new Error('Attached recording is not for SH5.');
  }
  return {
    schema_version: FILE_SCHEMA,
    robot_type: data.robot_type,
    joint_names: [...JOINTS],
    samples: validateSamples(data.samples),
  };
}

export function parseArmRecordingFile(contents) {
  let file;
  try { file = JSON.parse(contents); } catch { throw new Error('Invalid JSON trajectory file.'); }
  if (file?.schema_version !== FILE_SCHEMA || file.robot_type !== 'ffw_sh5_rev1'
      || !Array.isArray(file.joint_names)
      || file.joint_names.length !== JOINTS.length
      || file.joint_names.some((name, index) => name !== JOINTS[index])) {
    throw new Error('Trajectory file must contain the SH5 arm and hand joints in order.');
  }
  return encodeArmRecording(validateSamples(file.samples));
}

export default function ArmTrajectoryRecorder({ recording, nodeLabel, onApplyParams }) {
  const latest = useRef(new Map());
  const active = useRef(null);
  const fileInput = useRef(null);
  const apply = useRef(onApplyParams);
  apply.current = onApplyParams;
  const [message, setMessage] = useState('Record live follower arm and hand joints.');
  const [recordingNow, setRecordingNow] = useState(false);
  const [count, setCount] = useState(0);

  const onJointState = (msg) => {
    const received = performance.now();
    (msg?.name || []).forEach((name, index) => {
      const value = msg?.position?.[index];
      if (JOINTS.includes(name) && Number.isFinite(value)) latest.current.set(name, { value, received });
    });
  };
  useNavigationRosTopic(recordingNow ? '/joint_states' : null, { throttleMs: 50, onMessage: onJointState });
  useNavigationRosTopic(recordingNow ? '/arm_hand/joint_states' : null, { throttleMs: 50, onMessage: onJointState });

  const snapshot = () => {
    const now = performance.now();
    const values = JOINTS.map((name) => latest.current.get(name));
    if (values.some((item) => !item || now - item.received > 500)) {
      throw new Error('Fresh feedback for all 14 arm and 40 hand joints is required.');
    }
    return values.map(({ value }) => Number(value.toFixed(6)));
  };

  const stop = (save = true) => {
    const session = active.current;
    if (!session) return;
    window.clearInterval(session.timer);
    active.current = null;
    setRecordingNow(false);
    if (!save) { setMessage('Recording discarded.'); return; }
    if (session.samples.length < 2 || session.samples.at(-1)[0] < .1) {
      setMessage('Record at least 0.1 seconds before stopping.');
      return;
    }
    apply.current('recording', encodeArmRecording(session.samples));
    apply.current('pose_sequence', '');
    setMessage(`Attached ${session.samples.length} samples (${session.samples.at(-1)[0].toFixed(2)} s). Save the waypoint task to keep them.`);
  };

  const start = () => {
    try {
      latest.current.clear();
      const session = { started: null, requested: performance.now(), samples: [], timer: null };
      active.current = session;
      setCount(0);
      setRecordingNow(true);
      setMessage('Recording both arms and both hands...');
      session.timer = window.setInterval(() => {
        try {
          const now = performance.now();
          if (session.started === null) {
            if (JOINTS.some(name => !latest.current.has(name))) {
              if (now - session.requested < 2000) return;
              throw new Error('Fresh arm and hand feedback unavailable.');
            }
            session.started = now;
            session.samples.push([0, ...snapshot()]);
            setCount(1);
            return;
          }
          const elapsed = (now - session.started) / 1000;
          const stamp = Math.min(MAX_SECONDS, Number(elapsed.toFixed(3)));
          const values = snapshot();
          if (stamp > session.samples.at(-1)[0]) session.samples.push([stamp, ...values]);
          if (session.samples.length % 5 === 0) setCount(session.samples.length);
          if (elapsed >= MAX_SECONDS || session.samples.length >= 600) stop(true);
        } catch (error) {
          stop(false);
          setMessage(`Recording stopped: ${error.message}`);
        }
      }, SAMPLE_MS);
    } catch (error) { setMessage(error.message); }
  };

  const saveFile = () => {
    try {
      const contents = JSON.stringify(makeArmRecordingFile(recording), null, 2);
      const url = URL.createObjectURL(new Blob([contents], { type: 'application/json' }));
      const link = document.createElement('a');
      link.href = url;
      link.download = `${String(nodeLabel || 'arm_trajectory').replace(/[^a-zA-Z0-9_-]/g, '_')}_trajectory.json`;
      document.body.appendChild(link);
      link.click();
      link.remove();
      window.setTimeout(() => URL.revokeObjectURL(url), 1000);
      setMessage('Trajectory file saved. Load it into another ArmTrajectoryReplay block.');
    } catch (error) { setMessage(error.message); }
  };

  const loadFile = async (event) => {
    const file = event.target.files?.[0];
    event.target.value = '';
    if (!file) return;
    try {
      if (file.size > 1_000_000) throw new Error('Trajectory file is too large.');
      const next = parseArmRecordingFile(await file.text());
      apply.current('recording', next);
      apply.current('pose_sequence', '');
      setMessage(`Loaded ${file.name}. Save the waypoint task to keep it.`);
    } catch (error) { setMessage(error.message); }
  };

  useEffect(() => () => {
    if (active.current) window.clearInterval(active.current.timer);
  }, []);

  return (
    <section className="rounded-lg border border-[var(--mc-border,#e5e7eb)] p-3 space-y-2" aria-label="Arm trajectory recorder">
      <div className="text-xs font-semibold">Arm + hand trajectory</div>
      <p className="text-xs text-[var(--mc-text-subtle)]">Record up to 30 seconds at 20 Hz from live joint feedback. Replay starts only near the recorded start pose.</p>
      <div className="flex gap-2">
        {recordingNow ? <>
          <button type="button" onClick={() => stop(true)} className="rounded border px-2 py-1.5 text-xs">Stop and attach</button>
          <button type="button" onClick={() => stop(false)} className="rounded border px-2 py-1.5 text-xs">Discard</button>
        </> : <button type="button" onClick={start} className="rounded border px-2 py-1.5 text-xs">Record trajectory</button>}
        {!recordingNow && recording && <button type="button" onClick={() => { apply.current('recording', ''); setMessage('Attached recording removed.'); }} className="rounded border px-2 py-1.5 text-xs">Clear</button>}
      </div>
      <div className="flex gap-2">
        <button type="button" disabled={!recording || recordingNow} onClick={saveFile}
          className="rounded border px-2 py-1.5 text-xs disabled:opacity-40">Save trajectory file</button>
        <button type="button" disabled={recordingNow} onClick={() => fileInput.current?.click()}
          className="rounded border px-2 py-1.5 text-xs disabled:opacity-40">Load trajectory file</button>
        <input ref={fileInput} type="file" accept=".json,application/json" onChange={loadFile}
          aria-label="Arm trajectory file" className="hidden" />
      </div>
      <p role="status" className="text-xs break-words">{recordingNow ? `${count} samples. ` : recording ? 'Recording attached. ' : ''}{message}</p>
    </section>
  );
}
