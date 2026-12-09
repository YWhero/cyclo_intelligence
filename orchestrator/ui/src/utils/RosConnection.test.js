import ROSLIB from 'roslib';
import RosConnectionManager from './RosConnection';
import telemetry from './rosConnectionManager';
import control from './controlRosConnectionManager';
import { EventEmitter } from 'events';

let sockets;
beforeEach(() => {
  sockets = [];
  jest.useFakeTimers();
  jest.spyOn(ROSLIB, 'Ros').mockImplementation(() => {
    const ros = new EventEmitter();
    ros.connect = jest.fn();
    ros.close = jest.fn();
    sockets.push(ros);
    return ros;
  });
});
afterEach(() => { telemetry.disconnect(); control.disconnect(); jest.restoreAllMocks(); jest.useRealTimers(); });
function connected(ros) { ros.isConnected = true; ros.emit('connection'); }

test('commands and telemetry have separate sockets even for the same URL', async () => {
  const a = telemetry.getConnection('ws://robot');
  const b = control.getConnection('ws://robot');
  expect(sockets).toHaveLength(2);
  connected(sockets[0]); connected(sockets[1]);
  expect(await a).not.toBe(await b);
  expect(await control.getConnection('ws://robot')).toBe(sockets[1]);
});
test('shares pending connections and closes a timed-out socket', async () => {
  const manager = new RosConnectionManager();
  const p = manager.getConnection('ws://robot');
  expect(manager.getConnection('ws://robot')).toBe(p);
  const rejection = expect(p).rejects.toThrow('timeout');
  jest.advanceTimersByTime(10000);
  await rejection;
  expect(sockets[0].close).toHaveBeenCalledTimes(1);
  expect(manager.getCurrentConnection()).toBeNull();
});
test('late events from a replaced socket cannot clear the current connection', async () => {
  const manager = new RosConnectionManager();
  const a = manager.getConnection('ws://old');
  const rejected = expect(a).rejects.toThrow('closed');
  const b = manager.getConnection('ws://new');
  await rejected;
  connected(sockets[1]);
  await b;
  sockets[0].emit('close'); connected(sockets[0]);
  expect(manager.getCurrentConnection()).toBe(sockets[1]);
  expect(sockets[0].close).toHaveBeenCalledTimes(2);
  manager.disconnect();
});
test('disconnect closes an in-progress connection and rejects its waiters', async () => {
  const manager = new RosConnectionManager();
  const p = manager.getConnection('ws://robot');
  const rejected = expect(p).rejects.toThrow('closed');
  manager.disconnect();
  await rejected;
  expect(sockets[0].close).toHaveBeenCalledTimes(1);
  expect(jest.getTimerCount()).toBe(0);
});
