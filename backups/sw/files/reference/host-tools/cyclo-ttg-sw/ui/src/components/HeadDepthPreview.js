import React, { useEffect, useState } from 'react';
import { useSelector } from 'react-redux';
import { CYCLO_WEB_VIDEO_SERVER_PORT } from '../config/runtimeConfig';

export const HEAD_DEPTH_PREVIEW_TOPIC = '/preview/head_depth/image';

export default function HeadDepthPreview({ isActive = true }) {
  const rosHost = useSelector((state) => state.ros.rosHost);
  const [attempt, setAttempt] = useState(0);
  const [failed, setFailed] = useState(false);
  useEffect(() => {
    if (!failed || !isActive) return undefined;
    const timer = setTimeout(() => { setFailed(false); setAttempt((value) => value + 1); }, 2000);
    return () => clearTimeout(timer);
  }, [failed, isActive]);
  return (
    <section aria-label="Head depth preview" className="h-full flex flex-col rounded-2xl overflow-hidden bg-gray-900 text-white">
      <div className="px-3 py-1 text-sm font-medium">Head depth</div>
      <div className="relative flex-1 min-h-0 flex items-center justify-center text-sm text-gray-300">
        <span>{failed ? 'Reconnecting depth preview…' : 'Waiting for depth frames…'}</span>
        {isActive && rosHost && !failed && (
          <img key={`${rosHost}-${attempt}`} alt="Head camera depth"
            className="absolute inset-0 h-full w-full object-contain"
            src={`http://${rosHost}:${CYCLO_WEB_VIDEO_SERVER_PORT}/stream?type=ros_compressed&topic=${HEAD_DEPTH_PREVIEW_TOPIC}&t=${attempt}`}
            onError={() => setFailed(true)} />
        )}
      </div>
      <div className="px-3 py-1 text-[10px] text-gray-300">
        Near (red) 0.1 m → Far (blue) 3 m+ · Black: no depth
      </div>
    </section>
  );
}
