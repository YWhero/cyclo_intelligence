#!/usr/bin/env python3
#
# Copyright 2025 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Sungho Woo, Woojin Wie, Wonho Yun

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    bringup_launch_dir = os.path.join(get_package_share_directory('ffw_bringup'), 'launch')

    task_name = LaunchConfiguration('task_name')
    wrist_color_profile = LaunchConfiguration('wrist_color_profile')
    profile_dir = os.path.join(get_package_share_directory('ffw_bringup'), 'config', 'common')
    default_profile = LaunchConfiguration('default_zed_profile')
    task_camera_params = PythonExpression([
        repr(os.path.join(profile_dir, 'task_000905_act_zed.yaml')),
        " if '", task_name, "' == 'Task_000905' else ",
        repr(os.path.join(profile_dir, 'task_000905_zed.yaml')),
        " if '", task_name, "' == 'Task_000943' else ",
        "'", default_profile, "'",
    ])

    head_camera_type = LaunchConfiguration('head_camera_type')
    auto_assign_cameras = LaunchConfiguration('auto_assign_cameras')

    is_zed_head = PythonExpression(["'", head_camera_type, "' == 'zed'"])
    enable_realsense_head = PythonExpression(
        ["'true' if '", head_camera_type, "' == 'realsense' else 'false'"]
    )

    camera_zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch_dir, 'camera_zed.launch.py')),
        launch_arguments={'camera_model': 'zedm',
                          'publish_right_images': LaunchConfiguration('publish_right_images'),
                          'depth_mode': LaunchConfiguration('head_depth_mode'),
                          'ros_params_override_path': task_camera_params}.items(),
        condition=IfCondition(is_zed_head),
    )

    camera_realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_launch_dir, 'camera_realsense.launch.py')),
        launch_arguments={
            'enable_wrist_cameras': LaunchConfiguration('enable_wrist_cameras'),
            'enable_head_camera': enable_realsense_head,
            'auto_assign_cameras': auto_assign_cameras,
            'depth_module.color_profile1': PythonExpression([
                "'", wrist_color_profile, "' or '424,240,15'"
            ]),
            # An explicit wrist profile takes precedence over task defaults.
            # Task905 ACT records a 640x480 right wrist before rotation.
            # RGB-only 15fps also fits the current USB 2.1 connection.
            'depth_module.color_profile2': PythonExpression([
                "'", wrist_color_profile, "' or ('640,480,15' if '",
                task_name, "' == 'Task_000905' else '424,240,15')"
            ]),
            'enable_depth2': PythonExpression([
                "'false' if '", task_name, "' == 'Task_000905' else 'true'"
            ]),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('wrist_color_profile', default_value='',
                              description='Optional RGB width,height,fps override for both wrists.'),
        DeclareLaunchArgument('default_zed_profile', default_value='',
                              description='ZED parameter file to use when no task is selected.'),
        DeclareLaunchArgument('enable_wrist_cameras', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('publish_right_images', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('head_depth_mode', default_value='',
                              description='Optional ZED depth mode override.'),
        DeclareLaunchArgument("task_name", default_value="", choices=["", "Task_000905", "Task_000943"]),
        DeclareLaunchArgument(
            'head_camera_type',
            default_value='zed',
            choices=['zed', 'realsense'],
            description='Head camera type. zed for sg2/bg2/sh5/bh5 (zed mini head + 2 d405 '
                        'wrists). realsense for f2 (d455 head + 2 d405 wrists).'
        ),
        DeclareLaunchArgument(
            'auto_assign_cameras',
            default_value='false',
            choices=['true', 'false'],
            description='Assign RealSense camera roles automatically, or load serials from '
                        'ffw_bringup/config/common/rs_serial.yaml.'
        ),
        camera_zed,
        TimerAction(period=10.0, actions=[camera_realsense]),
    ])
