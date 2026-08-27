import math
import os

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
# from ultralytics import YOLO
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from ball_detect.ultralytics_yolo_det import (
    UltralyticsYOLODetect,
    UltralyticsYOLODetectConfig,
)

PACKAGE_NAME = "ball_detect"
MODEL_PATH = os.path.join(get_package_share_directory(PACKAGE_NAME), "model", "best_640.bin")
COLOR_TOPIC = "/ascamera_hp60c/camera_publisher/rgb0/image"
DEPTH_TOPIC = "/ascamera_hp60c/camera_publisher/depth0/image_raw"

# IMGSZ = 640
CONF = 0.7
CLASS_NAME = "tennis-ball"
CLASSES_NUM = 1
FRAME_ID = "camera_link"
NMS = 0.7

DETECTIONS_TOPIC = "/tennis_ball/detections"
DEBUG_IMAGE_TOPIC = "/tennis_ball/image"

SHOW_WINDOW = False
WINDOW_NORMAL = True
WINDOW_NAME = "Tennis Ball Detect"


def raw_depth_to_2d(depth_frame):
    if depth_frame is None:
        return None

    if depth_frame.ndim == 2:
        return depth_frame

    if depth_frame.ndim == 3:
        return depth_frame[:, :, 0]

    return None


def resize_depth_to_color(depth_frame, color_shape):
    depth = raw_depth_to_2d(depth_frame)
    if depth is None:
        return None

    color_h, color_w = color_shape[:2]
    if depth.shape[:2] == (color_h, color_w):
        return depth

    return cv2.resize(depth, (color_w, color_h), interpolation=cv2.INTER_NEAREST)


def depth_at(depth_frame, center, color_shape):
    depth = resize_depth_to_color(depth_frame, color_shape)
    if depth is None:
        return math.nan

    x, y = center
    h, w = depth.shape[:2]
    if not (0 <= x < w and 0 <= y < h):
        return math.nan

    half_size = 3
    x1 = max(0, x - half_size)
    x2 = min(w, x + half_size + 1)
    y1 = max(0, y - half_size)
    y2 = min(h, y + half_size + 1)

    values = depth[y1:y2, x1:x2].astype(np.float32)
    values = values[np.isfinite(values) & (values > 0)]
    if values.size == 0:
        return math.nan

    if np.issubdtype(depth.dtype, np.integer):
        values *= 0.001

    return float(np.median(values))

# def get_best_target(model, results):
#     best_target = None
#     best_area = -1

#     for result in results:
#         if result.boxes is None:
#             continue

#         for box in result.boxes:
#             cls_id = int(box.cls[0])
#             cls_name = model.names[cls_id]
#             if cls_name != CLASS_NAME:
#                 continue

#             x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
#             area = max(0, x2 - x1) * max(0, y2 - y1)
#             if area <= best_area:
#                 continue

#             best_area = area
#             best_target = {
#                 "box": (x1, y1, x2, y2),
#                 "center": ((x1 + x2) // 2, (y1 + y2) // 2),
#                 "class_id": cls_id,
#                 "class_name": cls_name,
#                 "conf": float(box.conf[0]),
#             }

#     return best_target

def get_best_target_from_bpu(boxes, scores, cls_ids):
    best_target = None
    best_area = -1

    for box, score, cls_id in zip(boxes, scores, cls_ids):
        x1, y1, x2, y2 = map(int, box.tolist())
        area = max(0, x2 - x1) * max(0, y2 - y1)
        if area <= best_area:
            continue

        best_area = area
        best_target = {
            "box": (x1, y1, x2, y2),
            "center": ((x1 + x2) // 2, (y1 + y2) // 2),
            "class_id": int(cls_id),
            "class_name": CLASS_NAME,
            "conf": float(score),
        }

    return best_target
def draw_target(image, target, distance_m):
    x1, y1, x2, y2 = target["box"]
    cx, cy = target["center"]

    cv2.rectangle(image, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.circle(image, (cx, cy), 5, (0, 0, 255), -1)

    if math.isnan(distance_m):
        label = f"{CLASS_NAME} {target['conf']:.2f}"
    else:
        label = f"{CLASS_NAME} {target['conf']:.2f} {distance_m:.3f}m"

    cv2.putText(
        image,
        label,
        (x1, max(20, y1 - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 0),
        2,
    )


def make_bgr8_image_msg(frame, header):
    image = np.asarray(frame)
    if image.dtype != np.uint8:
        image = np.clip(image, 0, 255).astype(np.uint8)

    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.ndim == 3 and image.shape[2] == 4:
        image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

    image = np.ascontiguousarray(image)

    msg = Image()
    msg.header.stamp = header.stamp
    msg.header.frame_id = header.frame_id or FRAME_ID
    msg.height = image.shape[0]
    msg.width = image.shape[1]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = image.shape[1] * 3
    msg.data = image.tobytes()
    return msg


class TennisTrackNode(Node):
    def __init__(self):
        super().__init__("detect_node")

        self.bridge = CvBridge()
        # self.model = YOLO(MODEL_PATH)
        cfg = UltralyticsYOLODetectConfig(
        model_path=MODEL_PATH,
        classes_num=CLASSES_NUM,
        score_thres=CONF,
        nms_thres=NMS,
        reg=16,
        resize_type=1,
        strides=[8, 16, 32],)
        self.latest_depth = None
        self.model = UltralyticsYOLODetect(cfg)
        self.model.set_scheduling_params(priority=0, bpu_cores=[0])

        self.detection_pub = self.create_publisher(Detection3DArray, DETECTIONS_TOPIC, 10)
        self.image_pub = self.create_publisher(Image, DEBUG_IMAGE_TOPIC, 10)
        self.color_sub = self.create_subscription(Image, COLOR_TOPIC, self.on_color_image, 10)
        self.depth_sub = self.create_subscription(Image, DEPTH_TOPIC, self.on_depth_image, 10)

        if SHOW_WINDOW:
            flag = cv2.WINDOW_NORMAL if WINDOW_NORMAL else cv2.WINDOW_AUTOSIZE
            cv2.namedWindow(WINDOW_NAME, flag)

        self.get_logger().info(f"网球识别节点启动，订阅: {COLOR_TOPIC} 和 {DEPTH_TOPIC}")

    def on_depth_image(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as exc:
            self.get_logger().warn(f"深度图转换失败: {exc}")
            return

        self.latest_depth = depth

    def on_color_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"彩色图转换失败: {exc}")
            return

        # results = self.model.predict(
        #     frame,
        #     imgsz=IMGSZ,
        #     conf=CONF,
        #     verbose=False,
        # )
        boxes, scores, cls_ids = self.model.predict(frame)

        target = get_best_target_from_bpu(boxes, scores, cls_ids)

        if target is not None:
            distance_m = depth_at(self.latest_depth, target["center"], frame.shape)
            self.publish_detection(target, distance_m, msg)
            # draw_target(frame, target, distance_m)

        # self.publish_debug_image(frame, msg)

        if SHOW_WINDOW:
            cv2.imshow(WINDOW_NAME, frame)
            cv2.waitKey(1)

    def publish_debug_image(self, frame, source_msg):
        image_msg = make_bgr8_image_msg(frame, source_msg.header)
        self.image_pub.publish(image_msg)

    def publish_detection(self, target, distance_m, image_msg):
        stamp = image_msg.header.stamp
        frame_id = image_msg.header.frame_id or FRAME_ID

        detection_msg = self.make_detection_msg(target, distance_m, stamp, frame_id)
        detection_array = Detection3DArray()
        detection_array.header.stamp = stamp
        detection_array.header.frame_id = frame_id
        detection_array.detections.append(detection_msg)
        self.detection_pub.publish(detection_array)

    def make_detection_msg(self, target, distance_m, stamp, frame_id):
        x1, y1, x2, y2 = target["box"]
        cx, cy = target["center"]

        msg = Detection3D()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.id = str(target["class_id"])
        msg.bbox.center.position.x = float(cx)
        msg.bbox.center.position.y = float(cy)
        msg.bbox.center.position.z = float(distance_m)
        msg.bbox.size.x = float(x2 - x1)
        msg.bbox.size.y = float(y2 - y1)
        msg.bbox.size.z = 0.0

        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = str(target["class_id"])
        result.hypothesis.score = float(target["conf"])
        result.pose.pose.position.x = float(cx)
        result.pose.pose.position.y = float(cy)
        result.pose.pose.position.z = float(distance_m)
        msg.results.append(result)

        return msg

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()

    if not os.path.exists(MODEL_PATH):
        raise FileNotFoundError(f"找不到模型: {MODEL_PATH}")

    node = TennisTrackNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
