import json,time,os,traceback
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,LaserScan
from iir_vision_rknn.backends import RknnBackend,load_labels
from iir_vision_rknn.annotate import decode_jpeg
from iir_vision_rknn.preprocess import letterbox
from iir_vision_rknn.postprocess import filter_detections
rclpy.init();node=Node('wp4_npu_timing_probe')
latest=[];rates={k:[] for k in ('camera','scan','odom')}
def camera(m):
 latest[:]=[m];rates['camera'].append(time.monotonic())
node.create_subscription(CompressedImage,'/image_raw/compressed',camera,qos_profile_sensor_data)
node.create_subscription(LaserScan,'/scan',lambda m:rates['scan'].append(time.monotonic()),qos_profile_sensor_data)
from nav_msgs.msg import Odometry
node.create_subscription(Odometry,'/odom',lambda m:rates['odom'].append(time.monotonic()),qos_profile_sensor_data)
labels,_=load_labels('/opt/iir/models/current/labels.txt');backend=RknnBackend('/opt/iir/models/current/defect.rknn',labels)
orig=backend._runtime.inference;last={}
def infer(*args,**kwargs):
 t=time.monotonic();out=orig(*args,**kwargs);last['npu_ms']=(time.monotonic()-t)*1000
 last['outputs']=[{'shape':list(x.shape),'dtype':str(x.dtype),'nonfinite':int((~np.isfinite(x)).sum())} for x in out]
 if any(x['nonfinite'] for x in last['outputs']):np.savez('/tmp/wp4-nonfinite.npz',**{str(i):x for i,x in enumerate(out)})
 return out
backend._runtime.inference=infer
result={'frames':[],'cpu_start':Path('/proc/stat').read_text().splitlines()[0],'cpu_count':os.cpu_count()};seen=None
start_cpu=time.process_time();start=time.monotonic()
try:
 for i in range(31):
  deadline=time.monotonic()+5
  while (not latest or (latest[0].header.stamp.sec,latest[0].header.stamp.nanosec)==seen) and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
  assert latest,'NO_CAMERA_FRAME'
  m=latest[0];seen=(m.header.stamp.sec,m.header.stamp.nanosec)
  image=decode_jpeg(bytes(m.data));t=time.monotonic();prepared,scale,px,py=letterbox(image,640);out=infer(inputs=[np.expand_dims(prepared,axis=0)]);elapsed=(time.monotonic()-t)*1000;raw=[]
  row=dict(index=i,backend_ms=elapsed,**last,raw_labels=[x.label for x in raw],filtered_labels=[x.label for x in filter_detections(raw,{'person'})],thermal_mC={p.name:int((p/'temp').read_text()) for p in Path('/sys/class/thermal').glob('thermal_zone*')},npu_freq_hz=int(Path('/sys/class/devfreq/fdab0000.npu/cur_freq').read_text()))
  result['frames'].append(row);print(json.dumps(row),flush=True)
except Exception as e:
 result['error']={'exception':repr(e),**last};traceback.print_exc()
finally:
 result.update(cpu_end=Path('/proc/stat').read_text().splitlines()[0],elapsed_s=time.monotonic()-start,process_cpu_s=time.process_time()-start_cpu,rates=rates)
 Path('/tmp/wp4-raw-npu-30.json').write_text(json.dumps(result,indent=2)+'\n');backend.release();node.destroy_node();rclpy.shutdown()
