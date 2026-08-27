from ultralytics import YOLO

# 加载训练模型
model = YOLO("best.pt")

# 导出专门适配 OpenCV 4.5.4 的 ONNX 模型
model.export(
    format="onnx",
    opset=11,        # 核心：降低算子版本，兼容老版 OpenCV
    dynamic=False,   # 固定输入尺寸，避免动态维度兼容问题
    nms=False,       # 核心：移除内置 NMS 算子，OpenCV 4.5.4 不支持
    simplify=False   # 暂不开启简化，避免引入额外兼容问题
)

