from pathlib import Path
import json,yaml,re,shutil
root=Path('/mnt/ssd/sungwoo/ai_worker/ffw_bringup');data=json.loads(Path('/home/robotis/vitacformer-audit/poses/initial_pose_candidates.json').read_text())
base=(root/'config/ffw_sh5_rev1_follower/ffw_sh5_follower_initial_positions.yaml').read_text()
mapping={'arm_l_joint_trajectory_executor':'/leader/joint_trajectory_command_broadcaster_left/joint_trajectory','arm_r_joint_trajectory_executor':'/leader/joint_trajectory_command_broadcaster_right/joint_trajectory','hand_l_joint_trajectory_executor':'/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory','hand_r_joint_trajectory_executor':'/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory','head_joint_trajectory_executor':'/leader/joystick_controller_left/joint_trajectory','lift_joint_trajectory_executor':'/leader/joystick_controller_right/joint_trajectory'}
for task in (905,943):
 blocks=[]
 for block in base.split('/**:')[1:]:
  payload=yaml.safe_load('/**:'+block);section=payload['/**'];name=next(iter(section));params=section[name]['ros__parameters']
  if name in mapping:
   g=data[str(task)]['groups'][mapping[name]];lookup=dict(zip(g['joint_names'],g['initial_command_median']))
   targets=[float(lookup[n]) for n in params['joint_names']]
   # Preserve the existing arm retraction waypoint; replace its final destination.
   for key in list(params):
    if key.startswith('step') and key!='step_names' and not (name.startswith('arm_') and key=='step0'):del params[key]
   params['step_names']=['step0','task_start'] if name.startswith('arm_') else ['task_start']
   params['task_start']=targets
  blocks.append(yaml.safe_dump(payload,sort_keys=False))
 path=root/f'config/ffw_sh5_rev1_follower/task_{task:06d}_initial_positions.yaml'
 path.write_text('# Derived from recorded command targets, episodes 0,1,2,10,20.\n# No robot motion was performed during extraction. See task_initial_pose_provenance.json.\n'+''.join(blocks))
provenance={'method':'median of first recorded absolute command targets across episodes 0,1,2,10,20; first 200ms stability checked','tasks':data}
for task in (905,943):provenance['tasks'][str(task)]['dataset']=json.loads(Path(f'/home/robotis/vitacformer-audit/poses/{task}-revision.json').read_text())
(root/'config/ffw_sh5_rev1_follower/task_initial_pose_provenance.json').write_text(json.dumps(provenance,indent=2))
p=root/'launch/ffw_sh5_follower_ai.launch.py';s=p.read_text().replace('choices=["", "Task_000905"]','choices=["", "Task_000905", "Task_000943"]').replace('description="Task_000905: ViTacFormer best, task ID 0, HD720/15Hz camera"','description="ViTacFormer dataset start pose and HD720/15Hz camera profile"')
s=s.replace("default_value='ffw_sh5_follower_initial_positions.yaml',",'''default_value=PythonExpression([
                "'task_' + '", LaunchConfiguration('task_name'),
                "'.split('_')[-1] + '_initial_positions.yaml' if '",
                LaunchConfiguration('task_name'),
                "' else 'ffw_sh5_follower_initial_positions.yaml'"
            ]),''');p.write_text(s)
p=root/'launch/camera.launch.py';s=p.read_text().replace('choices=["", "Task_000905"]','choices=["", "Task_000905", "Task_000943"]').replace("' == 'Task_000905' else ''", "' in ('Task_000905', 'Task_000943') else ''");p.write_text(s)
# Save the concrete profiles alongside audit output for review.
for task in (905,943):shutil.copy2(root/f'config/ffw_sh5_rev1_follower/task_{task:06d}_initial_positions.yaml',Path('/home/robotis/vitacformer-audit/poses')/f'task_{task:06d}_initial_positions.yaml')
print('Installed dataset-derived SW start profiles for 905 and 943')
