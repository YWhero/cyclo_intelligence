// Copyright 2026 ROBOTIS CO., LTD.
import RosConnectionManager from './RosConnection';

// Only service calls and low-volume BT execution state belong on this socket.
// Rosbridge has a separate outgoing queue per WebSocket connection.
const controlRosConnectionManager = new RosConnectionManager();
export default controlRosConnectionManager;
