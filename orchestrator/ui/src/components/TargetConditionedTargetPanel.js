import React, { useEffect, useRef, useState } from 'react';
import { targetReady } from '../utils/targetConditioned';

const LABELS = {
  idle: '제품을 선택하세요', selecting: '제품 분할 중…', tracking: '제품 추적 중',
  occluded: '제품이 가려져 명령 보류 중', lost: '추적 상실 · 제품을 다시 선택하세요',
  lagging: '마스크 입력 지연', error: '추적 오류', unavailable: 'LeRobot Docker를 시작하세요',
};

async function request(path, payload) {
  const response = await fetch(`/api/tc-act/${path}`, payload === undefined ? undefined : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload),
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.detail || '타깃 입력 요청 실패');
  return data;
}

export default function TargetConditionedTargetPanel({ isActive = true, running = false }) {
  const [status, setStatus] = useState(null);
  const [open, setOpen] = useState(false);
  const [frame, setFrame] = useState(null);
  const [drag, setDrag] = useState(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);
  const dragRef = useRef(null);

  useEffect(() => {
    if (!isActive) return undefined;
    let cancelled = false;
    const poll = async () => {
      try {
        const data = await request('status');
        if (!cancelled) setStatus(data);
      } catch (failure) {
        if (!cancelled) setStatus({ state: 'unavailable', error: failure.message });
      }
    };
    poll();
    const timer = setInterval(poll, 500);
    return () => { cancelled = true; clearInterval(timer); };
  }, [isActive]);

  useEffect(() => {
    if (!open || !isActive) return undefined;
    let cancelled = false;
    let inFlight = false;
    const poll = async () => {
      if (dragRef.current || inFlight) return;
      inFlight = true;
      try {
        const data = await request('frame');
        if (!cancelled && !dragRef.current) { setFrame(data); setError(''); }
      } catch (failure) {
        if (!cancelled) setError(failure.message);
      } finally { inFlight = false; }
    };
    poll();
    const timer = setInterval(poll, 250);
    return () => { cancelled = true; clearInterval(timer); dragRef.current = null; };
  }, [open, isActive]);

  const coordinate = event => {
    const rect = event.currentTarget.getBoundingClientRect();
    return [Math.max(0, Math.min(1279, (event.clientX - rect.left) * 1280 / rect.width)),
      Math.max(0, Math.min(719, (event.clientY - rect.top) * 720 / rect.height))];
  };

  const begin = event => {
    if (!frame || busy || running || event.button !== 0) return;
    event.preventDefault();
    event.currentTarget.setPointerCapture?.(event.pointerId);
    const point = coordinate(event);
    dragRef.current = { start: point, end: point, frameId: frame.frame_id };
    setDrag(dragRef.current);
  };

  const move = event => {
    if (!dragRef.current) return;
    dragRef.current = { ...dragRef.current, end: coordinate(event) };
    setDrag(dragRef.current);
  };

  const finish = async event => {
    if (!dragRef.current) return;
    const selected = dragRef.current;
    const end = coordinate(event);
    const [x, y] = selected.start;
    const moved = Math.abs(end[0] - x) >= 4 && Math.abs(end[1] - y) >= 4;
    setBusy(true);
    try {
      await request('select', { frame_id: selected.frameId,
        ...(moved ? { box: [Math.min(x, end[0]), Math.min(y, end[1]),
          Math.max(x, end[0]), Math.max(y, end[1])] } : { point: [x, y] }) });
      setStatus(value => ({ ...value, state: 'selecting' }));
      setError('');
    } catch (failure) { setError(failure.message); }
    finally { dragRef.current = null; setDrag(null); setBusy(false); }
  };

  const clear = async () => {
    setBusy(true);
    try { await request('clear', {}); setError(''); }
    catch (failure) { setError(failure.message); }
    finally { setBusy(false); }
  };

  const rectangle = drag && {
    left: `${Math.min(drag.start[0], drag.end[0]) / 1280 * 100}%`,
    top: `${Math.min(drag.start[1], drag.end[1]) / 720 * 100}%`,
    width: `${Math.abs(drag.end[0] - drag.start[0]) / 1280 * 100}%`,
    height: `${Math.abs(drag.end[1] - drag.start[1]) / 720 * 100}%`,
  };

  return <section className="mx-1 my-1 px-3 py-2 rounded-xl border border-gray-200 bg-white text-sm" aria-label="ACT 제품 선택">
    <div className="flex items-center gap-3 flex-wrap">
      <span className={targetReady(status) ? 'text-green-700' : 'text-amber-700'}>
        {LABELS[status?.state] || '타깃 입력 확인 중…'}
      </span>
      {status?.latency_ms != null && <span className="text-gray-500">지연 {Math.round(status.latency_ms)} ms</span>}
      <button type="button" onClick={() => setOpen(true)} disabled={!status?.available}
        className="ml-auto px-3 py-1 rounded-lg bg-indigo-600 text-white disabled:opacity-40">제품 선택 · 확인</button>
      <button type="button" onClick={clear} disabled={busy || !status?.target_id}
        className="px-3 py-1 rounded-lg border border-gray-300 disabled:opacity-40">추적 해제</button>
    </div>
    {status?.error && <p className="mt-1 text-red-600">{status.error}</p>}
    {open && <div className="fixed inset-0 z-[100] bg-black/60 flex items-center justify-center p-4">
      <div role="dialog" aria-modal="true" aria-label="제품 선택" className="w-full max-w-5xl rounded-2xl bg-white p-4 shadow-xl">
        <div className="flex items-center justify-between mb-2">
          <strong>제품 선택</strong>
          <button type="button" onClick={() => setOpen(false)} className="px-3 py-1 rounded-lg border">닫기</button>
        </div>
        <p className="mb-2 text-gray-600">{running ? '추론을 일시 정지한 뒤 제품을 변경하세요.'
          : '제품 안쪽을 클릭하거나 제품 하나의 영역을 드래그하세요.'}</p>
        <div className="relative select-none touch-none bg-gray-900 rounded-lg overflow-hidden"
          onPointerDown={begin} onPointerMove={move} onPointerUp={finish}
          onPointerCancel={() => { dragRef.current = null; setDrag(null); }}>
          {frame ? <img src={`data:image/jpeg;base64,${frame.image_base64}`} alt="왼쪽 헤드 카메라와 선택 제품 마스크"
            draggable={false} className="block w-full" /> : <div className="p-12 text-white">카메라 연결 중…</div>}
          {rectangle && <div className="absolute border-2 border-yellow-300 bg-yellow-200/10 pointer-events-none" style={rectangle} />}
        </div>
        <p className="mt-2 text-gray-600">{busy ? '선택을 적용하는 중…' : LABELS[status?.state]}</p>
        {error && <p role="alert" className="mt-2 text-red-600">{error}</p>}
      </div>
    </div>}
  </section>;
}
