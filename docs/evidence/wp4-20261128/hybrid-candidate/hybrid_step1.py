from rknn.api import RKNN
r=RKNN(verbose=False)
try:
 assert r.config(mean_values=[[0,0,0]],std_values=[[255,255,255]],target_platform='rk3588')==0
 assert r.load_onnx(model='/home/snow/yolo_rknn_convert/yolov8n.onnx')==0
 assert r.hybrid_quantization_step1(dataset='/tmp/iir-wp4-quant-20261128/dataset.txt',proposal=False)==0
finally:
 r.release()
