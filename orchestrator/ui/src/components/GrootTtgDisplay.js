import React, { useEffect, useState } from 'react';
import { useSelector } from 'react-redux';
import ROSLIB from 'roslib';
import rosConnectionManager from '../utils/rosConnectionManager';

export default function GrootTtgDisplay({ modelPath, instruction, running }) {
  const url = useSelector(state => state.ros?.rosbridgeUrl);
  const [sample, setSample] = useState(null);
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    setSample(null);
    if (!url || !running) return undefined;
    let active = true, topic, lastTimestamp = 0;
    rosConnectionManager.getConnection(url).then(ros => {
      if (!active || !ros) return;
      topic = new ROSLIB.Topic({ ros, name: '/groot/ttg', messageType: 'std_msgs/msg/String', queue_length: 1 });
      topic.subscribe(message => {
        if (!active) return;
        try {
          const value = JSON.parse(message.data);
          if (value.model_path !== modelPath.trim()) return;
          if (!value.available) { setSample(null); return; }
          if (value.instruction !== instruction || typeof value.frames !== 'number'
            || !Number.isFinite(value.frames) || value.frames < 0
            || typeof value.timestamp !== 'number' || !Number.isFinite(value.timestamp)
            || value.timestamp <= lastTimestamp || value.timestamp * 1000 > Date.now() + 1000) return;
          lastTimestamp = value.timestamp;
          setSample(value);
          setNow(Date.now());
        } catch (_) { /* Ignore malformed telemetry. */ }
      });
    }).catch(() => {});
    const timer = setInterval(() => setNow(Date.now()), 500);
    return () => { active = false; clearInterval(timer); topic?.unsubscribe(); };
  }, [url, modelPath, instruction, running]);
  const stale = sample && now - sample.timestamp * 1000 > 5000;
  const seconds = Number.isFinite(sample?.seconds) && sample.seconds >= 0 ? sample.seconds : null;
  return <div className="mb-3 rounded-md border border-indigo-200 bg-indigo-50 p-3" aria-label="Inferred TTG">
    <div className="text-sm font-medium text-indigo-900">Inferred TTG</div>
    <div role="status" className="text-lg text-indigo-900">
      {!running ? 'Inference stopped' : !sample ? 'Waiting for a TTG prediction…' : stale ? 'TTG prediction is stale' : <>
        {seconds !== null && <span>{seconds.toFixed(2)} s · </span>}{sample.frames.toFixed(1)} frames
      </>}
    </div>
    <p className="text-xs text-indigo-700">Model-predicted time to goal; updates with each prediction.</p>
  </div>;
}
