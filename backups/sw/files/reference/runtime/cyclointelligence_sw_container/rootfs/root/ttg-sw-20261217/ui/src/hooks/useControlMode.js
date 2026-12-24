// Copyright 2026 ROBOTIS CO., LTD.
// Licensed under the Apache License, Version 2.0

import { useEffect, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import rosConnectionManager from '../utils/rosConnectionManager';

const SOURCE_TIMEOUT_MS = 500;
const JOYSTICK_TOPIC = '/reference/joystick/mode';
const STRING = 'std_msgs/msg/String';

// roslib 1.x Topic doesn't forward QoS. The two event-driven topics need
// transient-local delivery so opening Operate also shows the current mode.
function subscribe(ros, topic, type, callback) {
  const id = 'subscribe:' + topic + ':' + (++ros.idCounter);
  const qos = topic === '/source'
    ? { durability: 'volatile', reliability: 'best_effort', depth: 1 }
    : { durability: 'transient_local', reliability: 'reliable', depth: 1 };
  ros.on(topic, callback);
  ros.callOnConnection({ op: 'subscribe', topic, type, id, qos });
  return () => {
    ros.off(topic, callback);
    if (ros.isConnected) ros.callOnConnection({ op: 'unsubscribe', topic, id });
  };
}

export default function useControlMode(getRobotInfo, callService) {
  const connected = useSelector((state) => state.tasks.heartbeatStatus === 'connected');
  const url = useSelector((state) => state.ros.rosbridgeUrl);
  const [source, setSource] = useState('');
  const [status, setStatus] = useState(null);
  const [joystick, setJoystick] = useState('');
  const [pending, setPending] = useState('');
  const [error, setError] = useState('');
  const session = useRef(null);

  const live = connected && Boolean(source);

  useEffect(() => {
    if (!connected) return;
    const ros = rosConnectionManager.getCurrentConnection();
    if (!ros?.isConnected) return;
    const current = { ros, lastPulse: 0, source: '', request: null };
    session.current = current;
    let expiry;
    function reset() {
      clearTimeout(expiry);
      current.source = '';
      current.request = null;
      setSource('');
      setStatus(null);
      setJoystick('');
      setPending('');
      setError('');
    }
    const unsubscribe = subscribe(ros, '/source', STRING, ({ data }) => {
      current.lastPulse = performance.now();
      current.source = data;
      setSource(data);
      clearTimeout(expiry);
      expiry = setTimeout(reset, SOURCE_TIMEOUT_MS);
    });
    ros.on('close', reset);
    return () => {
      session.current = null;
      ros.off('close', reset);
      unsubscribe();
      reset();
    };
  }, [connected, url]);

  // Re-read the retained state after a heartbeat outage. Never authorize a
  // switch using a status cached before the outage.
  useEffect(() => {
    if (!live || !session.current) return;
    const { ros } = session.current;
    const stopStatus = subscribe(ros, '/control/status',
      'robotis_interfaces/msg/ControlModeStatus', setStatus);
    let cancelled = false;
    let stopJoystick;
    getRobotInfo().catch(() => null).then((info) => {
      if (cancelled || !ros.isConnected) return;
      stopJoystick = subscribe(ros, info?.joystick_mode_topic || JOYSTICK_TOPIC, STRING,
        ({ data }) => setJoystick(data));
    });
    return () => {
      cancelled = true;
      stopStatus();
      stopJoystick?.();
    };
  }, [live, url, getRobotInfo]);

  const fault = status?.state === 5; // ControlModeStatus.STATE_ERROR
  const confirmed = source && status?.control_source === source;
  // STATE_HOLDING and STATE_ACTIVE are the two stable controller states.
  const ready = live && confirmed && ['teleop', 'model_action'].includes(source) &&
    [1, 4].includes(status.state);
  const canSwitch = ready && !pending;

  useEffect(() => {
    if (!pending || !session.current) return;
    const current = session.current;
    if (fault || (ready && source === pending)) {
      current.request = null;
      setPending('');
      return;
    }
    // A successful SetBool response only acknowledges the request. Wait for
    // the controller to finish switching, including any pose preparation.
    const timer = setTimeout(() => {
      current.request = null;
      setPending('');
      setError('Switch not confirmed. Check the robot before trying again.');
    }, 30000);
    return () => clearTimeout(timer);
  }, [pending, ready, source, fault]);

  async function switchSource(target) {
    const current = session.current;
    if (!canSwitch || !current?.ros.isConnected || current.request || current.source !== source ||
        current.ros !== rosConnectionManager.getCurrentConnection() ||
        performance.now() - current.lastPulse >= SOURCE_TIMEOUT_MS ||
        target !== (source === 'teleop' ? 'model_action' : 'teleop')) return;
    const request = {};
    current.request = request;
    setError('');
    setPending(target);
    try {
      const response = await callService('/set_source', 'std_srvs/srv/SetBool',
        { data: target === 'teleop' }, 10000, true);
      if (!response?.success) throw new Error(response?.message || 'Source change rejected.');
    } catch (err) {
      if (current.request !== request) return;
      current.request = null;
      setPending('');
      setError(err.message);
    }
  }

  return { source, status, joystick, pending, fault, canSwitch, error, switchSource };
}
