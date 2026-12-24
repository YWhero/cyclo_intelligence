import React, { useEffect, useState } from 'react';

export default function ViTacFormerTaskSetup({ selectedTask, disabled, robotMode = false, onChange }) {
  const [status, setStatus] = useState({ status: 'unprepared' });
  const [error, setError] = useState('');
  const [pending, setPending] = useState(false);
  useEffect(() => {
    let alive = true;
    const poll = async () => {
      try {
        const response = await fetch('/api/vitacformer/tasks/status');
        if (!response.ok) throw new Error('Cannot read task preparation status');
        const value = await response.json();
        if (alive) setStatus(value);
      } catch (e) { if (alive) setError(e.message); }
    };
    poll(); const timer = setInterval(poll, 1000);
    return () => { alive = false; clearInterval(timer); };
  }, []);
  const busy = pending || status.status === 'preparing';
  const prepare = async (task) => {
    if (!task || busy || disabled || !robotMode) return;
    setPending(true); setError('');
    setStatus({ status: 'preparing', task, stage: 'Requesting task preparation' });
    try {
      const response = await fetch(`/api/vitacformer/tasks/${task}/prepare`, { method: 'POST' });
      const value = await response.json();
      if (!response.ok) throw new Error(value.detail || 'Task preparation failed');
      setStatus(value);
    } catch (e) { setError(e.message); setStatus({ status: 'failed', task }); }
    finally { setPending(false); }
  };
  const value = ['Task905', 'Task943'].includes(selectedTask) ? selectedTask : '';
  const prepared = status.status === 'ready' && status.task === value;
  return <div className="mb-3">
    <div className="flex items-center gap-2">
      <label className="w-28 text-sm text-gray-600" htmlFor="vitacformer-task-id">Task / start pose</label>
      <select id="vitacformer-task-id" value={value} disabled={disabled || busy}
        className="border rounded px-2 py-1.5 text-sm" onChange={e => onChange(e.target.value)}>
        <option value="">Select task</option>
        <option value="Task905">Task905 (right hand)</option>
        <option value="Task943">Task943 (left hand)</option>
      </select>
      <button type="button" disabled={disabled || busy || !robotMode || !value} onClick={() => prepare(value)}
        className="px-2 py-1 border rounded text-sm disabled:opacity-50">{prepared ? 'Prepare again' : 'Prepare robot'}</button>
      {busy && <button type="button" className="px-2 py-1 border rounded text-sm" onClick={async () => {
        try { const r = await fetch('/api/vitacformer/tasks/cancel', { method: 'POST' }); if (!r.ok) throw new Error('Cancellation failed'); }
        catch (e) { setError(e.message); }
      }}>Cancel movement</button>}
    </div>
    <p className="ml-28 mt-1 text-xs text-gray-600">Prepare robot moves both arms, hands, head and lift to the recorded start pose and sets the head camera to 1280×720 / 15 Hz. Inference then controls only the selected side.</p>
    {!robotMode && <p className="ml-28 text-sm">Select Real Robot Deploy to prepare the physical robot.</p>}
    <p role="status" className="ml-28 mt-1 text-sm">{error || (status.task === value ? status.stage : '') || 'Select a task, then prepare the robot before loading inference.'}</p>
  </div>;
}
