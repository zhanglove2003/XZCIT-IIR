from rknn.api import RKNN
r = RKNN(verbose=False)
try:
    ret = r.hybrid_quantization_step2(
        model_input='/tmp/iir-wp4-quant-20261128/yolov8n.model',
        data_input='/tmp/iir-wp4-quant-20261128/yolov8n.data',
        model_quantization_cfg='/tmp/iir-wp4-quant-20261128/yolov8n-float-output.cfg',
    )
    if ret != 0:
        raise RuntimeError(f'hybrid_quantization_step2 returned {ret}')
    ret = r.export_rknn('/tmp/iir-wp4-quant-20261128/yolov8n-rk3588-hybrid.rknn')
    if ret != 0:
        raise RuntimeError(f'export_rknn returned {ret}')
finally:
    r.release()
