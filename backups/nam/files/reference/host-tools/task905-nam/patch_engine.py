from pathlib import Path
r=Path('/home/robotis/vitacformer-nam-integration/cyclo_brain/policy/vitacformer/vitacformer_engine')
p=r/'sensor_client.py';s=p.read_text().replace('        self._joint_history_samples = {}','        self._stamped = {}\n        self._stamped_errors = {}\n        self._joint_history_samples = {}')
s=s.replace('            with self._lock:\n                self._joint_history_samples', '            self._append_stamped("state", msg, frame)\n            with self._lock:\n                self._joint_history_samples')
s=s.replace('            frame = self._hand_pressure_taxels(msg)\n', '            frame = self._hand_pressure_taxels(msg)\n            try:\n                ordered = self._ordered_pressure(msg, sensor_name)\n                self._append_stamped(sensor_name, msg, ordered)\n            except ValueError as exc:\n                with self._lock:\n                    self._stamped_errors[sensor_name] = str(exc)\n')
s+='''

    @staticmethod
    def _ordered_pressure(msg, sensor_name):
        side = 'l' if sensor_name == 'left_hand_pressure' else 'r'
        names = [f'finger_{side}_sensor{i}' for i in range(1, 6)]
        sensors = {s.sensor_name: s for s in msg.sensors}
        if len(sensors) != 5 or set(sensors) != set(names):
            raise ValueError('Unexpected tactile sensor names')
        frames = []
        for name in names:
            sensor = sensors[name]
            channels = dict(zip(sensor.pressure_names, sensor.pressure_values))
            expected = [f'Present Pressure {i}' for i in range(1, 10)]
            if len(channels) != 9 or set(channels) != set(expected):
                raise ValueError('Unexpected tactile pressure names')
            frames.append([channels[k] for k in expected])
        return np.asarray(frames, dtype=np.float32).reshape(45)

    def _append_stamped(self, name, msg, frame):
        try:
            stamp = msg.header.stamp
            timestamp = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if timestamp <= 0 or timestamp > time.time() + .05:
                raise ValueError('Invalid sensor header timestamp')
            with self._lock:
                samples = self._stamped.setdefault(name, deque(maxlen=256 if name != CAMERA_NAME else 20))
                if samples and timestamp <= samples[-1][0]:
                    raise ValueError('Sensor timestamps must increase')
                samples.append((timestamp, frame.copy()))
                self._stamped_errors.pop(name, None)
        except (AttributeError, ValueError) as exc:
            with self._lock:
                self._stamped_errors[name] = str(exc)

    def _update_image(self, cam_name, msg):
        super()._update_image(cam_name, msg)
        import cv2
        # Decode this message rather than borrowing a potentially newer cached frame.
        data = bytes(msg.data) if isinstance(msg.data, (list, tuple)) else msg.data
        bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            self._append_stamped(cam_name, msg, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

    def get_aligned_raw_observation(self):
        names = ('state', 'left_hand_pressure', 'right_hand_pressure', CAMERA_NAME)
        with self._lock:
            for name in names:
                if name in self._stamped_errors:
                    raise RuntimeError(f'Invalid timestamp/input {name}: {self._stamped_errors[name]}')
            histories = {name: list(self._stamped.get(name, ())) for name in names}
        return align_raw_observation(histories, time.time())


def align_raw_observation(histories, now):
    names = ('state', 'left_hand_pressure', 'right_hand_pressure', CAMERA_NAME)
    if any(not histories.get(name) for name in names):
        raise RuntimeError('Timestamped sensor history is not ready')
    # A common 30 Hz grid; never use a message newer than its target.
    t = np.floor(min(now, *(histories[n][-1][0] for n in names[:3])) * 30) / 30
    result = {}
    for name in names:
        samples = histories[name]
        times = np.asarray([x[0] for x in samples])
        if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
            raise RuntimeError(f'{name}: nonmonotonic timestamp')
        max_age = .2 if name == CAMERA_NAME else .1
        if now - times[-1] > max_age or times[-1] > now + .05:
            raise RuntimeError(f'{name}: stale sensor timestamp')
        count, hz = (6, 10) if name == 'state' else (1, 30) if name == CAMERA_NAME else (18, 30)
        targets = t - np.arange(count - 1, -1, -1) / hz
        indices = np.searchsorted(times, targets, side='right') - 1
        if np.any(indices < 0):
            raise RuntimeError(f'{name}: history warmup incomplete')
        tolerance = .2 if name == CAMERA_NAME else 1 / hz + 1e-6
        if np.any(targets - times[indices] > tolerance):
            raise RuntimeError(f'{name}: stale resampling gap')
        result[name] = np.stack([samples[i][1] for i in indices])
    image = result[CAMERA_NAME][0]
    if image.shape != (720, 1280, 3) or image.dtype != np.uint8:
        raise RuntimeError(f'Task905/943 needs uint8 RGB 1280x720; got {image.shape}. Bring up task_name:=Task_000905')
    state = result['state'].astype(np.float32)
    raw = np.concatenate([result['left_hand_pressure'], result['right_hand_pressure']], axis=1).astype(np.float32)
    if state.shape != (6, 54) or raw.shape != (18, 90) or not np.isfinite(state).all() or not np.isfinite(raw).all():
        raise RuntimeError('Invalid aligned state/tactile arrays')
    return state, raw, image, t
'''
p.write_text(s)
p=r/'preprocessing.py';s=p.read_text();needle='        images = self._robot.get_images(format="rgb")';s=s.replace(needle,'''        if getattr(self._policy, "raw_tactile", False):
            state, raw, image, timestamp = self._robot.get_aligned_raw_observation()
            self._observation_timestamp = timestamp
            image = _prepare_image(image, 0)
            tactile = np.concatenate([raw, raw - raw[:1]], axis=1)
            return {
                IMAGE_KEY: torch.from_numpy(image.copy()).permute(2, 0, 1).float().div(255)[None].to(self._device),
                STATE_KEY: torch.from_numpy(state)[None].to(self._device),
                TACTILE_BATCH_KEY: torch.from_numpy(tactile)[None].to(self._device),
            }

'''+needle);p.write_text(s)
p=r/'engine.py';s=p.read_text().replace('            self._policy.reset()','''            self._policy.reset()
            if getattr(self._policy, "raw_tactile", False):
                self._policy.set_task(getattr(request, "task_instruction", "") or "Task905")
                self._loaded_task_id = self._policy.task_id''')
s=s.replace('            self._init_robot(robot_type)','''            self._init_robot(robot_type)
            if getattr(self._policy, "raw_tactile", False):
                self._robot._wait_for(self._robot.get_aligned_raw_observation, 3.0)
                self._action_keys = (["arm_right", "hand_right"] if self._loaded_task_id == 0
                                     else ["arm_left", "hand_left"])''')
s=s.replace('                self._policy.set_task(getattr(request, "task_instruction", ""))','''                value = getattr(request, "task_instruction", "") or ("Task905" if self._loaded_task_id == 0 else "Task943")
                self._policy.set_task(value)
                if self._policy.task_id != self._loaded_task_id:
                    raise ValueError("Task changed: UNLOAD and LOAD before switching execution side")''')
s=s.replace('            chunk = chunk[:self._execution_horizon]','''            chunk = chunk[:self._execution_horizon]
            if getattr(self._policy, "raw_tactile", False):
                chunk = (np.concatenate([chunk[:, 7:14], chunk[:, 34:54]], axis=1)
                         if self._loaded_task_id == 0 else
                         np.concatenate([chunk[:, :7], chunk[:, 14:34]], axis=1))''');p.write_text(s)
