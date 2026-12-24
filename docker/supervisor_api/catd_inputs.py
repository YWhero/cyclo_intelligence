"""Decode the SH5 broadcaster contracts by resource and interface name."""
import numpy as np

BUNDLE_SHA = "f23587d220b4a40c6846e752874bba26bcc02d0944813699c64c559c4d20dc4f"

JOINTS = tuple(f'finger_r_joint{i}' for i in range(1, 21))
SENSORS = tuple(f'finger_r_sensor{i}' for i in range(1, 6))
PRESSURES = tuple(f'Present Pressure {i}' for i in range(1, 10))


def named(names, values):
    pairs = dict(zip(names, values, strict=True))
    if len(pairs) != len(names):
        raise ValueError("duplicate sensor, joint or interface name")
    return pairs


def finite(values):
    result = np.array(values, dtype=np.float32)
    if not np.isfinite(result).all():
        raise ValueError("nonfinite sensor input")
    return result


def pressure(msg):
    if msg.hand_name != 'right':
        raise ValueError(f"unexpected right hand identifier {msg.hand_name!r}")
    sensors = named([s.sensor_name for s in msg.sensors], msg.sensors)
    if set(sensors) != set(SENSORS):
        raise ValueError("expected exactly five right-hand sensors")
    rows = []
    for key in SENSORS:
        s = sensors[key]
        channels = named(s.pressure_names, s.pressure_values)
        rows.extend(channels[k] for k in PRESSURES)
    result = finite(rows)
    if np.any((result < 0) | (result > 255)):
        raise ValueError("invalid pressure count")
    return result


def state(msg):
    joints = named(msg.joint_names, msg.interface_values)
    rows = [named(joints[k].interface_names, joints[k].values) for k in JOINTS]
    values = [finite([row[k] for row in rows]) for k in ('position', 'velocity', 'effort')]
    temp = np.array([row.get('temperature', np.nan) for row in rows], dtype=np.float32)
    return (*values, temp if np.isfinite(temp).all() else None)


def positions(names, values):
    joints = named(names, values)
    return finite([joints[k] for k in JOINTS])


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def trajectory(msg, ros_now, arrival):
    # Translate scheduled point times once, at arrival. A later point is never
    # eligible before its scheduled time. Freshness is based on packet arrival.
    start = seconds(msg.header.stamp) or ros_now
    result = []
    for point in msg.points:
        due = arrival + (start - ros_now) + seconds(point.time_from_start)
        if result and due <= result[-1][0]:
            raise ValueError("nonmonotonic command trajectory")
        result.append((due, positions(msg.joint_names, point.positions)))
    if not result:
        raise ValueError("empty command trajectory")
    return result
