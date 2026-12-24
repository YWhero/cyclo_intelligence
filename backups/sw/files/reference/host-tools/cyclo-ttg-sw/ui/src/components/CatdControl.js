import React, { useEffect, useRef, useState } from 'react';

const endpoint = '/api/inference/catd';
const defaults = { enabled: false, mode: 'g2_l2_urdf', anchor: 'zero_anchored', reset_on_policy_start: false };

async function query(path = '', options) {
  const response = await fetch(endpoint + path, options);
  const value = await response.json();
  if (!response.ok) throw new Error(value.detail || 'CATD unavailable');
  return value;
}

export default function CatdControl({ active }) {
  const [state, setState] = useState(null);
  const [busy, setBusy] = useState(false);
  const [commandError, setCommandError] = useState('');
  const [connectionError, setConnectionError] = useState('');
  const error = connectionError || commandError;
  const revision = useRef(0);

  useEffect(() => {
    if (!active) return;
    let live = true;
    let timer;
    async function poll() {
      const version = revision.current;
      try {
        const next = await query();
        if (live && version === revision.current) {
          setState(next);
          setConnectionError('');
        }
      } catch (e) {
        if (live && version === revision.current) setConnectionError(e.message);
      } finally {
        if (live) timer = setTimeout(poll, 1000);
      }
    }
    if (!busy) poll();
    return () => { live = false; clearTimeout(timer); };
  }, [active, busy]);

  async function change(patch) {
    revision.current += 1;
    setBusy(true);
    setCommandError('');
    try {
      const config = Object.fromEntries(Object.keys(defaults).map(k => [k, state?.[k] ?? defaults[k]]));
      const next = patch === null ? await query('/reset', { method: 'POST' })
        : await query('', { method: 'PUT', headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ ...config, ...patch }) });
      setState(next);
    } catch (e) { setCommandError(e.message); }
    finally { setBusy(false); }
  }

  return <section className="mx-5 my-3 rounded-lg border p-3 text-sm" aria-label="Right-hand tactile compensation">
    <div className="flex items-center justify-between gap-2">
      <strong>Right-hand tactile</strong>
      <button type="button" role="switch" aria-label="CATD" aria-checked={!!state?.enabled}
        disabled={busy || !state} onClick={() => change({ enabled: !state.enabled })}
        className={`rounded px-3 py-1 font-semibold disabled:opacity-50 ${state?.enabled ? 'bg-blue-600 text-white' : 'bg-gray-100'}`}>
        CATD {state ? (state.enabled ? 'ON' : 'OFF') : '…'}
      </button>
    </div>
    {error && <div role="alert" className="mt-2 text-red-700">{error}
      <button type="button" disabled={busy} onClick={() => change({ enabled: false })} className="ml-2 underline">Set OFF</button>
    </div>}
    {state?.enabled && <div className="my-2" role="status">
      <span>{!state.ready ? 'Waiting for sensors' : state.stale ? 'Stale input · baseline locked' : 'Tracking'}</span>
      {state.mean_b != null && <span> · Mean baseline {state.mean_b.toFixed(1)}</span>}
      {state.latency_ms != null && <span> · {state.latency_ms.toFixed(2)} ms</span>}
      <div className="flex flex-wrap gap-2 text-xs">{state.gf.map((v, i) =>
        <span key={i}>{['Thumb', 'Index', 'Middle', 'Ring', 'Little'][i]} {v.toFixed(2)}</span>)}</div>
      {Object.values(state.errors || {}).join(', ')}
    </div>}
    <details className="mt-2"><summary>CATD settings</summary>
      <fieldset disabled={busy || !state} className="mt-2 grid gap-2">
        <label>Mode <select value={state?.mode || defaults.mode} onChange={e => change({ mode: e.target.value })}>
          {['g2_l2_urdf', 'catd_l2', 'nogate', 'lptn'].map(v => <option key={v}>{v}</option>)}</select></label>
        <label>Output anchor <select value={state?.anchor || defaults.anchor} onChange={e => change({ anchor: e.target.value })}>
          {['zero_anchored', 'cold_recenter'].map(v => <option key={v}>{v}</option>)}</select></label>
        {state?.anchor === 'cold_recenter' && state.cold_anchor_nonzero === 0 &&
          <p className="text-xs text-gray-600">This bundle’s cleaned cold reference is zero on all 45 taxels.</p>}
        <label><input type="checkbox" checked={!!state?.reset_on_policy_start}
          onChange={e => change({ reset_on_policy_start: e.target.checked })} /> Reset on policy start</label>
        <button type="button" disabled={!state?.enabled} className="justify-self-start rounded border px-2 py-1"
          onClick={() => change(null)}>Reset CATD baseline</button>
      </fieldset>
    </details>
  </section>;
}
