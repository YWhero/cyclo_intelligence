#!/usr/bin/env bash
# Run inside dg-aiworker. Dependencies are pinned in dependency-lock.json.
set -eo pipefail
source /root/ros2_ws/install/setup.bash
cd /workspace/head-led-dev
colcon --log-base log-validation build \
  --packages-up-to robotis_interfaces cyclo_teleoperation ffw_robot_manager \
    ffw_joystick_controller ffw_joint_trajectory_command_broadcaster \
  --parallel-workers 2 --cmake-clean-cache \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
colcon --log-base log-validation test --packages-select ffw_robot_manager --event-handlers console_direct+
colcon test-result --test-result-base build/ffw_robot_manager --verbose
cmake -S smoke -B smoke/build
cmake --build smoke/build -j2
ROS_DOMAIN_ID=198 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python smoke/run.py
