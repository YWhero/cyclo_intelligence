from pathlib import Path
r=Path('/home/robotis/task905-nam')
p=r/'launch/ffw_sh5_follower_ai.launch.py';s=p.read_text().replace('from launch.substitutions import PathJoinSubstitution','from launch.substitutions import PathJoinSubstitution\nfrom launch.substitutions import PythonExpression')
s=s.replace('    declared_arguments = [','    declared_arguments = [\n        DeclareLaunchArgument("task_name", default_value="", choices=["", "Task_000905"],\n                              description="Task_000905: ViTacFormer best, task ID 0, HD720/15Hz camera"),')
s=s.replace("            'head_camera_type': head_camera_type,","            'head_camera_type': head_camera_type,\n            'task_name': LaunchConfiguration('task_name'),")
p.write_text(s)
p=r/'launch/camera.launch.py';s=p.read_text();s=s.replace("    head_camera_type =", "    task_name = LaunchConfiguration('task_name')\n    task_camera_params = PythonExpression([\n        repr(os.path.join(get_package_share_directory('ffw_bringup'), 'config', 'common', 'task_000905_zed.yaml')),\n        \" if '\", task_name, \"' == 'Task_000905' else ''\"\n    ])\n\n    head_camera_type =")
s=s.replace("launch_arguments={'camera_model': 'zedm'}.items()", "launch_arguments={'camera_model': 'zedm',\n                          'ros_params_override_path': task_camera_params}.items()")
s=s.replace('    return LaunchDescription([','    return LaunchDescription([\n        DeclareLaunchArgument("task_name", default_value="", choices=["", "Task_000905"]),')
p.write_text(s)
(r/'config/task_000905_zed.yaml').write_text('''# Task905 training camera contract. Exposure/WB remain automatic: reference values unknown.
/**:
  ros__parameters:
    general.grab_resolution: HD720
    general.grab_frame_rate: 15
    general.pub_resolution: NATIVE
    general.pub_frame_rate: 15.0
    video.auto_exposure_gain: true
    video.auto_whitebalance: true
''')
