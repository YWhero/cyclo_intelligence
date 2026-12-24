import importlib.util
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from pathlib import Path
import yaml
root=Path('/root/ros2_ws/src/ai_worker/ffw_bringup')
spec=importlib.util.spec_from_file_location('camera_launch',root/'launch/camera.launch.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
ld=m.generate_launch_description()
for task in ('','Task_000905'):
 c=LaunchContext();c.launch_configurations.update(task_name=task,head_camera_type='zed',auto_assign_cameras='false')
 zed=next(x for x in ld.entities if isinstance(x,IncludeLaunchDescription))
 args={perform_substitutions(c,normalize_to_list_of_substitutions(k)):perform_substitutions(c,normalize_to_list_of_substitutions(v)) for k,v in zed.launch_arguments}
 path=args['ros_params_override_path']
 if task:
  params=yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
  assert params['general.grab_resolution']=='HD720'
  assert params['general.grab_frame_rate']==15 and params['general.pub_frame_rate']==15
 else: assert path==''
 print(task or 'default',args)
