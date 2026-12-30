# NPU 感知输出的一帧检测结果（driver_npu_perception 发布）
# 发布频率：随推理帧率（典型 10~15Hz）；算法容器订阅此 topic 做融合/规划
ProtocolHeader header
string camera_frame              # 来源相机 frame_id（如 front_cam / fisheye_l）
PerceptionDetection[] detections # 本帧所有检测目标（已按置信度门限过滤）
string model_version           # 模型版本标识（便于算法侧区分不同模型输出，如 "yolov5n-0.0.1"）
float32 infer_ms                 # 单次推理耗时（ms），监控用
