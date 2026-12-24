import React, { useEffect, useState } from 'react';

export default function GrootAttentionPreview({ running }) {
  const [open, setOpen] = useState(true);
  const [frame, setFrame] = useState(null);
  const [camera, setCamera] = useState('');
  useEffect(() => {
    setFrame(null);
    if (!open || !running) return undefined;
    const controller = new AbortController();
    let timer;
    let previous;

    async function poll() {
      try {
        const res = await fetch('/files/workspace/.groot-preview/vlm16.json', {
          cache: 'no-store', signal: controller.signal,
        });
        if (!res.ok) throw new Error();
        const next = await res.json();
        if (controller.signal.aborted) return;
        // Use the serving host's clock, including when the browser is remote.
        const age = Date.parse(res.headers.get('Date')) - Number(next.frame_id) / 1e6;
        if (!Number.isFinite(age) || age > 5000 || age < -1000) {
          setFrame(null);
        } else if (previous !== next.frame_id) {
          const views = next.views || (next.jpeg ? [{ camera: next.camera || 'camera', jpeg: next.jpeg }] : []);
          setFrame({ ...next, views });
        }
        previous = next.frame_id;
      } catch {
        if (!controller.signal.aborted) {
          previous = undefined;
          setFrame(null);
        }
      }
      if (!controller.signal.aborted) timer = setTimeout(poll, 250);
    }
    poll();
    return () => { controller.abort(); clearTimeout(timer); };
  }, [open, running]);

  const views = running ? frame?.views || [] : [];
  const selected = views.find(view => view.camera === camera)
    || views.find(view => view.camera === 'cam_left_head') || views[0];

  return <aside className="flex h-full w-full flex-col overflow-hidden rounded-2xl border border-gray-200 bg-white p-3 shadow-md">
    <div className="flex shrink-0 items-center justify-between gap-2">
      <button type="button" aria-expanded={open} className="text-left text-sm font-semibold text-gray-800" onClick={() => setOpen(!open)}>
        VLM attention · Layer {frame?.layer || 16} {open ? '▾' : '▸'}
      </button>
      {open && views.length > 1 && <select aria-label="Attention camera" value={selected.camera}
        onChange={event => setCamera(event.target.value)} className="max-w-[50%] rounded border border-gray-200 text-xs">
        {views.map(view => <option key={view.camera} value={view.camera}>{view.camera}</option>)}
      </select>}
    </div>
    {open && <div className="mt-2 flex min-h-0 flex-1 items-center justify-center text-xs text-gray-600">
      {selected ? <img className="h-full w-full object-contain" src={'data:image/jpeg;base64,' + selected.jpeg}
        alt={'Last prompt token attention on ' + selected.camera} /> : frame?.message || 'Waiting for inference frame'}
    </div>}
  </aside>;
}
