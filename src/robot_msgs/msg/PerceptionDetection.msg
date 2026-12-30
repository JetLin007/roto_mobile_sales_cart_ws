# 单个检测目标（NPU 推理输出的原始检测结果）
# 坐标系：camera 光学系（z 朝前，x 朝右，y 朝下），单位像素（bbox）
uint8 CLASS_PERSON=0        # 行人
uint8 CLASS_CART=1          # 车辆/其他购物车
uint8 CLASS_OBSTACLE=2       # 通用障碍物
uint8 CLASS_SHELF=3          # 货架

uint8 class_id              # CLASS_*
float32 confidence          # 0.0~1.0，置信度
int32 x1                    # bbox 左上 x（像素）
int32 y1                    # bbox 左上 y（像素）
int32 x2                    # bbox 右下 x（像素）
int32 y2                    # bbox 右下 y（像素）
float32 distance_m          # 估测距离（m），无深度估计时为 NaN
