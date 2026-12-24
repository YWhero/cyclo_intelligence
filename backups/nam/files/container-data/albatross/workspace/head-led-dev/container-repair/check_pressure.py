import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from robotis_interfaces.msg import HandPressures

base = Path(__file__).resolve().parent
assert os.environ.get("ROS_DOMAIN_ID") == "199", "Use isolated ROS domain 199"
assert os.environ.get("RMW_IMPLEMENTATION") == "rmw_zenoh_cpp"
rclpy.init()
node = rclpy.create_node("pressure_compatibility_receiver")
counts = {"left": 0, "right": 0}


def receive(message, side):
    assert message.hand_name == side, message.hand_name
    assert len(message.sensors) == 5
    for i, sensor in enumerate(message.sensors):
        assert sensor.sensor_name == f"finger_{side[0]}_sensor{i + 1}"
        assert list(sensor.pressure_names) == [f"Present Pressure {j + 1}" for j in range(9)]
        assert list(sensor.pressure_values) == [i * 10 + j + 1 for j in range(9)]
    counts[side] += 1


subscriptions = [
    node.create_subscription(
        HandPressures, f"/{side}_hand/finger_pressures",
        lambda msg, side=side: receive(msg, side), 10)
    for side in counts
]
with (base / "pressure-publisher.log").open("w") as log:
    process = subprocess.Popen([
        str(base / "build" / "pressure_publish"), "--ros-args",
        "--params-file", str(base / "pressure-params.yaml")], stdout=log, stderr=log)
    try:
        deadline = time.monotonic() + 20
        while min(counts.values()) < 100 and time.monotonic() < deadline:
            assert process.poll() is None, f"publisher exited: {process.returncode}"
            rclpy.spin_once(node, timeout_sec=0.1)
        assert min(counts.values()) >= 100, counts
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
assert process.returncode == 0, process.returncode
result = {"passed": True, "rmw": os.environ["RMW_IMPLEMENTATION"],
          "domain": 199, "messages_validated": counts,
          "sensors_per_hand": 5, "channels_per_sensor": 9,
          "publisher_exit_code": process.returncode}
(base / "pressure-result.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
