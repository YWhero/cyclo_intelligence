// Copyright 2026 ROBOTIS CO., LTD.
import ROSLIB from 'roslib';

// Own both connecting and connected sockets. Late callbacks from an old socket
// must never clear a newer connection or leave an untracked stream running.
export default class RosConnectionManager {
  constructor() {
    this.ros = null;
    this.url = '';
    this.pending = null;
    this.onConnected = null;
  }

  setOnConnected(callback) { this.onConnected = typeof callback === 'function' ? callback : null; }

  getConnection(url) {
    if (this.url !== url) { this.disconnect(); this.url = url; }
    if (this.ros?.isConnected) return Promise.resolve(this.ros);
    if (this.pending) return this.pending.promise;

    const ros = new ROSLIB.Ros();
    this.ros = ros;
    let resolve, reject;
    const promise = new Promise((yes, no) => { resolve = yes; reject = no; });
    const pending = { promise, reject, timer: null };
    this.pending = pending;
    const failed = (message) => {
      if (this.ros !== ros) return;
      clearTimeout(pending.timer);
      this.ros = null;
      this.pending = null;
      reject(new Error(message));
      ros.close();
    };
    pending.timer = setTimeout(() => failed('ROS connection timeout - rosbridge server is not running'), 10000);
    ros.on('connection', () => {
      if (this.ros !== ros) { ros.close(); return; }
      clearTimeout(pending.timer);
      this.pending = null;
      resolve(ros);
      try { this.onConnected?.(); } catch (error) { console.error('ROS connection callback failed:', error); }
    });
    ros.on('error', error => failed(`ROS connection failed: ${error?.message || error}`));
    ros.on('close', () => {
      if (this.ros !== ros) return;
      clearTimeout(pending.timer);
      this.ros = null;
      this.pending = null;
      reject(new Error('ROS connection closed'));
    });
    try { ros.connect(url); } catch (error) { failed(error.message); }
    return promise;
  }

  disconnect() {
    const ros = this.ros;
    this.ros = null;
    if (this.pending) {
      clearTimeout(this.pending.timer);
      this.pending.reject(new Error('ROS connection closed'));
      this.pending = null;
    }
    this.url = '';
    ros?.close();
  }

  isConnected() { return !!this.ros?.isConnected; }
  getCurrentConnection() { return this.isConnected() ? this.ros : null; }
}
