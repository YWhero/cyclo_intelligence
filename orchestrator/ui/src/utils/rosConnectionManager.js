// Copyright 2026 ROBOTIS CO., LTD.
import RosConnectionManager from './RosConnection';

// Visualization and ordinary topic traffic. Commands and task execution state
// use controlRosConnectionManager so large topics cannot queue ahead of them.
const rosConnectionManager = new RosConnectionManager();
export default rosConnectionManager;
