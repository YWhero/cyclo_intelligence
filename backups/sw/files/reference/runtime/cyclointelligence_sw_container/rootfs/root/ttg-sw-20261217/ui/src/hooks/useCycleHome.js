import { useCallback, useEffect, useRef, useState } from 'react';

const API = '/api/inference/cycle-home';

async function request(path = '', options) {
  const response = await fetch(API + path, options);
  const value = await response.json();
  if (!response.ok) throw new Error(value.detail || 'Cycle Home request failed');
  return value;
}

export default function useCycleHome() {
  const [status, setStatus] = useState({ status: 'checking', supported_robots: [] });
  const [pending, setPending] = useState(false);
  const [error, setError] = useState('');
  const [pollError, setPollError] = useState('');
  const generation = useRef(0);
  useEffect(() => {
    let alive = true;
    const poll = async () => {
      const version = generation.current;
      try {
        const value = await request();
        if (alive && version === generation.current) { setStatus(value); setPollError(''); }
      } catch (e) { if (alive) setPollError(e.message); }
    };
    poll();
    const timer = setInterval(poll, 500);
    return () => { alive = false; clearInterval(timer); };
  }, []);
  const start = useCallback(async (robotType, pose) => {
    ++generation.current;
    setPending(true); setError('');
    try {
      const value = await request('', { method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ robot_type: robotType, ...(pose ? { pose } : {}) }) });
      ++generation.current;
      setStatus(value);
    } catch (e) { setError(e.message); }
    finally { setPending(false); }
  }, []);
  const cancel = useCallback(async () => {
    try { await request('/cancel', { method: 'POST' }); }
    catch (e) { setError(e.message); }
  }, []);
  return { status, pending, error: error || pollError, busy: pending || status.status === 'running', start, cancel };
}
