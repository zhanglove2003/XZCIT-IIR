import json,time,statistics,resource
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,LaserScan
from iir_vision_rknn.backends import RknnBackend,load_labels
from iir_vision_rknn.annotate import decode_jpeg,draw_detections,encode_jpeg
from iir_vision_rknn.postprocess import filter_detections
rclpy.init()
node=Node('wp4_readonly_perf_probe')
frames=[]; scans=[]
node.create_subscription(CompressedImage,'/image_raw/compressed',lambda m:frames.append((time.monotonic(),m)),qos_profile_sensor_data)
node.create_subscription(LaserScan,'/scan',lambda m:scans.append(time.monotonic()),qos_profile_sensor_data)
labels,_=load_labels('/opt/iir/models/current/labels.txt')
backend=RknnBackend('/opt/iir/models/current/defect.rknn',labels)
raw_inference=backend._runtime.inference
npu_ms=[]
def timed_inference(*args,**kwargs):
    t=time.monotonic();result=raw_inference(*args,**kwargs);npu_ms.append((time.monotonic()-t)*1000);return result
backend._runtime.inference=timed_inference
rows=[];seen=0
start_cpu=Path('/proc/stat').read_text().splitlines()[0]
for i in range(31):
    deadline=time.monotonic()+5
    while len(frames)==seen and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    assert len(frames)>seen,'NO_NEW_SHARED_CAMERA_FRAME'
    seen=len(frames);message=frames[-1][1]
    timings={};started=time.monotonic();cpu=time.process_time();t=started
    image=decode_jpeg(bytes(message.data));timings['decode_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
    raw=backend.infer(image);timings['backend_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
    detections=filter_detections(raw,{'person'});annotated=draw_detections(image,detections);timings['filter_draw_ms']=(time.monotonic()-t)*1000;t=time.monotonic()
    encode_jpeg(image,90);encode_jpeg(annotated,90);timings['encode_ms']=(time.monotonic()-t)*1000
    timings.update(index=i,npu_ms=npu_ms[-1],total_ms=(time.monotonic()-started)*1000,cpu_ms=(time.process_time()-cpu)*1000,stamp_sec=message.header.stamp.sec,stamp_nanosec=message.header.stamp.nanosec,raw_labels=[d.label for d in raw],filtered_labels=[d.label for d in detections],thermal_mC={p.name:int((p/'temp').read_text()) for p in Path('/sys/class/thermal').glob('thermal_zone*')},devfreq_hz={p.name:int((p/'cur_freq').read_text()) for p in Path('/sys/class/devfreq').glob('*') if (p/'cur_freq').exists()})
    rows.append(timings)
    print(json.dumps(timings),flush=True)
end_cpu=Path('/proc/stat').read_text().splitlines()[0]
result={'warmup':rows[0],'frames':rows[1:],'cpu_stat_start':start_cpu,'cpu_stat_end':end_cpu,'online_cpus':__import__('os').cpu_count(),'scan_receipts':scans,'image_receipts':[t for t,m in frames]}
Path('/tmp/wp4-profile-30.json').write_text(json.dumps(result,indent=2)+'\n')
backend.release();node.destroy_node();rclpy.shutdown()
