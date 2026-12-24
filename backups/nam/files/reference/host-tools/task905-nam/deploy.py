from pathlib import Path
import shutil
src=Path('/home/robotis/task905-nam'); dst=Path('/mnt/ssd/nam/ai_worker/ffw_bringup'); backup=src/'backup'
for source,target in [(src/'launch/ffw_sh5_follower_ai.launch.py',dst/'launch/ffw_sh5_follower_ai.launch.py'),(src/'launch/camera.launch.py',dst/'launch/camera.launch.py'),(src/'config/task_000905_zed.yaml',dst/'config/common/task_000905_zed.yaml')]:
 if target.exists():
  b=backup/target.relative_to(dst);b.parent.mkdir(parents=True,exist_ok=True)
  if not b.exists():shutil.copy2(target,b)
 shutil.copy2(source,target)
print('Task_000905 launch profile deployed')
