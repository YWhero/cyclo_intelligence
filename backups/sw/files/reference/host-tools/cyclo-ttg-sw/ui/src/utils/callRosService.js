// Copyright 2026 ROBOTIS CO., LTD.
import ROSLIB from 'roslib';

// Never retry a mutating service: a lost reply does not mean it did not execute.
export default function callRosService(ros, service, type, args, timeoutMs) {
  return new Promise((resolve, reject) => {
    if (!ros?.isConnected) { reject(new Error('ROS connection is not available')); return; }
    const id = `call_service:${service}:${++ros.idCounter}`;
    let settled = false;
    let timer;
    const finish = (error, value) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      ros.off?.(id, response);
      ros.off?.('close', disconnected);
      ros.off?.('error', disconnected);
      if (error) reject(error); else resolve(value);
    };
    const disconnected = () => finish(new Error(`ROS connection lost while calling ${service}; execution outcome is unknown`));
    const response = message => {
      if (message.result === false) {
        finish(new Error(`Service call failed for ${service}: ${message.values?.message || message.values}`));
      } else {
        finish(null, typeof ROSLIB.ServiceResponse === 'function'
          ? new ROSLIB.ServiceResponse(message.values) : (message.values || {}));
      }
    };
    ros.once(id, response);
    ros.on?.('close', disconnected);
    ros.on?.('error', disconnected);
    if (timeoutMs > 0) timer = setTimeout(() => finish(new Error(`Service call timeout for ${service}`)), timeoutMs + 5000);
    try {
      ros.callOnConnection({ op: 'call_service', id, service, type,
        args: new ROSLIB.ServiceRequest(args), timeout: timeoutMs > 0 ? timeoutMs / 1000 : 0 });
    } catch (error) { finish(error); }
  });
}
