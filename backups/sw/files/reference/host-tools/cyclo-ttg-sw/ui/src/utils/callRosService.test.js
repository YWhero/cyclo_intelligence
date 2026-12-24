import { EventEmitter } from 'events';
import callRosService from './callRosService';
function connection() {
  const ros = new EventEmitter();
  ros.isConnected = true; ros.idCounter = 0; ros.callOnConnection = jest.fn();
  return ros;
}
afterEach(() => jest.useRealTimers());
test('delivers a response once and removes all call listeners', async () => {
  const ros = connection();
  const pending = callRosService(ros, '/bt/load_and_run', 'type', {}, 1000);
  const id = ros.callOnConnection.mock.calls[0][0].id;
  ros.emit(id, { result: true, values: { success: true } });
  expect((await pending).success).toBe(true);
  expect(ros.eventNames()).toEqual([]);
  expect(ros.callOnConnection).toHaveBeenCalledTimes(1);
});
test('disconnect rejects an uncertain operation without replaying it', async () => {
  const ros = connection();
  const pending = callRosService(ros, '/bt/load_and_run', 'type', {}, 30000);
  const rejected = expect(pending).rejects.toThrow('execution outcome is unknown');
  ros.emit('close'); await rejected;
  ros.emit('connection');
  expect(ros.callOnConnection).toHaveBeenCalledTimes(1);
  expect(ros.eventNames()).toEqual([]);
});
test('timeout removes listeners and ignores a late reply without retrying', async () => {
  jest.useFakeTimers();
  const ros = connection();
  const pending = callRosService(ros, '/bt/load_and_run', 'type', {}, 1000);
  const id = ros.callOnConnection.mock.calls[0][0].id;
  const rejected = expect(pending).rejects.toThrow('timeout');
  jest.advanceTimersByTime(6000); await rejected;
  ros.emit(id, { result: true, values: { success: true } });
  expect(ros.eventNames()).toEqual([]);
  expect(ros.callOnConnection).toHaveBeenCalledTimes(1);
});
