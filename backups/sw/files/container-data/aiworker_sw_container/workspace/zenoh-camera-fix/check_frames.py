import rclpy,time,os,json
from sensor_msgs.msg import Image,CameraInfo,CompressedImage
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node('camera_final_validation');subs=[];counts={};last={};maxgap={}
for t,c in [('/zed/zed_node/left/image_rect_color',Image),('/zed/zed_node/left/camera_info',CameraInfo),('/zed/zed_node/left/image_rect_color/compressed',CompressedImage)]:
 counts[t]=0;maxgap[t]=0
 def cb(m,t=t):
  at=time.monotonic()
  if t in last:maxgap[t]=max(maxgap[t],at-last[t])
  last[t]=at;counts[t]+=1
 subs.append(n.create_subscription(c,t,cb,qos_profile_sensor_data))
start=time.monotonic();printed=start
while time.monotonic()-start<60:
 rclpy.spin_once(n,timeout_sec=.1)
 if time.monotonic()-printed>20:print(counts,flush=True);printed=time.monotonic()
result={'counts':counts,'max_gap_seconds':maxgap,'last_frame_age':{k:time.monotonic()-v for k,v in last.items()}}
print(json.dumps(result),flush=True)
open('/workspace/zenoh-camera-fix/final-frames.json','w').write(json.dumps(result,indent=2))
os._exit(0 if all(v>600 for v in counts.values()) and max(result['last_frame_age'].values())<1 else 1)
