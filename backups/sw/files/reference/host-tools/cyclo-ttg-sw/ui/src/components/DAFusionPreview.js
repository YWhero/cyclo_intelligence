import React, { useEffect, useState } from 'react';
import { useSelector } from 'react-redux';
import { CYCLO_WEB_VIDEO_SERVER_PORT } from '../config/runtimeConfig';

export default function DAFusionPreview({ isActive = true }) {
  const rosHost = useSelector((state) => state.ros.rosHost);
  const [attempt, setAttempt] = useState(0);
  const [failed, setFailed] = useState(false);
  useEffect(() => {
    if (!failed || !isActive) return undefined;
    const timer = setTimeout(() => { setFailed(false); setAttempt(value => value + 1); }, 2000);
    return () => clearTimeout(timer);
  }, [failed, isActive]);
  return <section aria-label="DA-Fusion instance segmentation" className="h-full flex flex-col rounded-2xl overflow-hidden bg-gray-900 text-white">
    <div className="px-3 py-1 text-sm font-medium">DA-Fusion · Instance segmentation</div>
    <div className="relative flex-1 min-h-0 flex items-center justify-center text-xs text-gray-300">
      <span>{failed ? 'Reconnecting segmentation preview…' : 'Waiting for DA-Fusion preview…'}</span>
      {isActive && rosHost && !failed && <img key={`${rosHost}-${attempt}`} alt="DA-Fusion instance masks"
        className="absolute inset-0 h-full w-full object-contain"
        src={`http://${rosHost}:${CYCLO_WEB_VIDEO_SERVER_PORT}/stream?type=ros_compressed&topic=/preview/dafusion/image&t=${attempt}`}
        onError={() => setFailed(true)} />}
    </div>
    <div className="px-3 py-1 text-[10px] text-gray-300">Head RGB + aligned depth · Colored object masks and confidence</div>
  </section>;
}
