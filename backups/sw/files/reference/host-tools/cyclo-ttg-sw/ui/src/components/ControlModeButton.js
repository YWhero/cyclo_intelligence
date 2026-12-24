// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0

import { useEffect, useId, useLayoutEffect, useRef, useState } from 'react';
import { MdCheck, MdExpandMore, MdSwapHoriz } from 'react-icons/md';
import useControlMode from '../hooks/useControlMode';
import './ControlModeButton.css';

const modes = {
  head: { label: 'Teleop · Head', color: 'White' },
  swerve: { label: 'Teleop · Base', color: 'Yellow' },
  model_action: { label: 'External', color: 'Cyan', effect: 'pulse' },
  starting: { label: 'Starting', color: 'Blue', effect: 'pulse' },
  switching: { label: 'Switching', color: 'Purple', effect: 'blink' },
  error: { label: 'Control error', color: 'Red', effect: 'blink' },
  none: { label: 'No control', color: 'Dark blue' },
  offline: { label: 'Mode unavailable', color: 'Gray' },
};

function displayedMode({ source, fault, joystick, status }) {
  if (!source) return 'offline';
  if (fault) return 'error';
  if (source === 'switching' || source === 'starting') return source;
  if (status?.control_source && status.control_source !== source) return 'switching';
  // AI Worker's non-swerve default is arm_control (also called head_control).
  if (source === 'teleop') return joystick === 'swerve' ? 'swerve' : 'head';
  return source === 'model_action' ? 'model_action' : 'none';
}

function ModeLights({ mode, activeArms, sample }) {
  const effect = (side) => {
    if (sample) return;
    if (mode !== 'head' && mode !== 'swerve') return modes[mode].effect;
    return activeArms === side || activeArms === 'both' ? undefined : 'pulse';
  };
  return (
    <span className="mode-lights" data-mode={mode} aria-hidden="true">
      <i data-effect={effect('left')} /><i data-effect={effect('right')} />
    </span>
  );
}

export default function ControlModeButton({ getRobotInfo, callService }) {
  const control = useControlMode(getRobotInfo, callService);
  const { source, status, pending, canSwitch, error, switchSource } = control;
  const mode = displayedMode(control);
  const { label, color } = modes[mode];
  const target = source === 'teleop' ? 'model_action' : 'teleop';
  const [open, setOpen] = useState(false);
  const root = useRef(null);
  const trigger = useRef(null);
  const panelId = useId();
  const panel = useRef(null);
  const requested = useRef('');

  useLayoutEffect(() => {
    if (!open) return;
    const position = () => {
      const { left, bottom } = root.current.getBoundingClientRect();
      const space = window.innerWidth - left - 12;
      panel.current.style.top = (bottom + 4) + 'px';
      panel.current.style.left = Math.max(8, left + Math.min(0, space - panel.current.offsetWidth)) + 'px';
    };
    position();
    window.addEventListener('resize', position);
    return () => window.removeEventListener('resize', position);
  }, [open, mode]);

  useEffect(() => {
    if (pending) requested.current = pending;
    else if (requested.current) {
      if (open && canSwitch && requested.current === source) {
        setOpen(false);
        trigger.current.focus();
      }
      requested.current = '';
    }
  }, [pending, source, canSwitch, open]);

  useEffect(() => {
    if (!open) return;
    const dismiss = (event) => {
      if (!root.current?.contains(event.target)) setOpen(false);
    };
    document.addEventListener('pointerdown', dismiss);
    document.addEventListener('focusin', dismiss);
    return () => {
      document.removeEventListener('pointerdown', dismiss);
      document.removeEventListener('focusin', dismiss);
    };
  }, [open]);

  return (
    <div ref={root} className="relative shrink-0" onKeyUp={(e) => {
      if (e.code === 'Space' || e.key === ' ' || e.key === 'Enter' || e.key === 'Escape') e.stopPropagation();
    }} onKeyDown={(e) => {
      if (e.code === 'Space' || e.key === ' ' || e.key === 'Enter') e.stopPropagation();
      if (open && e.key === 'Escape') {
        e.stopPropagation();
        trigger.current.focus();
        setOpen(false);
      }
    }}>
      <button type="button" ref={trigger} aria-expanded={open} aria-controls={panelId}
        aria-label={'Control mode: ' + label}
        title={label + (mode === 'offline' ? '' : ' · ' + color)}
        className="h-9 flex items-center gap-2 px-2.5 rounded border border-gray-300 bg-white text-sm font-medium text-gray-800 hover:bg-gray-50 focus-visible:ring-2 focus-visible:ring-blue-500"
        onClick={() => setOpen(!open)}>
        <ModeLights mode={mode} activeArms={status?.active_arms} />
        <span aria-live="polite">{label}</span>
        <MdExpandMore aria-hidden size={18} className={open ? 'rotate-180' : ''} />
      </button>
      {open && (
        <section ref={panel} id={panelId} aria-label="Control mode" className="mode-panel fixed z-50 mt-2 overflow-y-auto rounded-lg border border-gray-300 bg-white p-3 text-sm text-gray-800 shadow-lg">
          <h2 className="font-semibold mb-2">Control mode</h2>
          {['head', 'swerve', 'model_action'].map((key) => (
            <div key={key} className="flex items-center gap-2 py-1.5">
              <ModeLights mode={key} sample />
              <span className={mode === key ? 'font-semibold' : ''}>{modes[key].label}</span>
              {mode === key && <MdCheck className="text-blue-500" size={17} aria-label="Current" />}
              <span className="ml-auto text-xs text-gray-500">{modes[key].color}</span>
            </div>
          ))}
          <div className="mt-2 border-t border-gray-200 pt-2 text-xs leading-5 text-gray-600">
            {source === 'teleop' && (
              <p>Tap both joystick buttons together to switch between head and base. Steady lights show active arms.</p>
            )}
            {pending ? (
              <p role="status">Waiting for {pending === 'teleop' ? 'Teleop' : 'External'} control…</p>
            ) : canSwitch ? (
              <>
                <p className="my-2">Changing control may move the robot.</p>
                <button type="button" onClick={() => switchSource(target)}
                  className="flex w-full items-center justify-center gap-2 rounded bg-blue-600 px-3 py-2 text-sm font-medium text-white hover:bg-blue-700">
                  <MdSwapHoriz size={18} aria-hidden />
                  Switch to {target === 'teleop' ? 'Teleop' : 'External'}
                </button>
              </>
            ) : (
              <p>{mode === 'offline' ? 'Waiting for AI Worker to report its control source.'
                : mode === 'error' ? 'Check the controller before switching modes.'
                : status && !status.control_source ? 'Switching requires an AI Worker version that reports the control source.'
                : 'Waiting for the controller to confirm its state.'}</p>
            )}
            {error && <p role="alert" className="mt-2 break-words text-red-600">{error}</p>}
          </div>
        </section>
      )}
    </div>
  );
}
