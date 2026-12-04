"""F-01 AI 객체 탐지 노드.

카메라 컬러 영상 -> YOLO(ONNX) -> /safe_rover/detections (DetectionArray)

실행:
  ros2 run safe_rover_vision detector
  ros2 run safe_rover_vision detector --ros-args -p model_path:=/home/ubuntu/share/tmp/saferover_models/ppe_320.onnx

F-02: 사람(person)의 ppe_status = OK / NO_HELMET / NO_VEST / NO_PPE / NEED_CHECK (ppe.py)
아직 하지 않은 것: position / has_position (F-03, 깊이로 3차원 위치)
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from safe_rover_interfaces.msg import Detection, DetectionArray

from .ppe import PpeTracker
from .yolo_onnx import YoloOnnx

# 모델 클래스 이름 -> 인터페이스 class_name (12/4 인터페이스 검토에서 확정, 파라미터로 바꿀 수 있음)
DEFAULT_CLASS_MAP = [
    'Person:person',
    'Hardhat:helmet',
    'NO-Hardhat:no_helmet',
    'Safety Vest:vest',
    'NO-Safety Vest:no_vest',
    'machinery:excavator',
]

COLORS = {'person': (255, 200, 0), 'helmet': (0, 200, 0), 'vest': (0, 200, 0),
          'no_helmet': (0, 0, 255), 'no_vest': (0, 0, 255), 'excavator': (0, 200, 255)}


class DetectorNode(Node):
    def __init__(self):
        super().__init__('safe_rover_detector')
        self.declare_parameter('model_path', '/home/ubuntu/share/tmp/saferover_models/ppe_v3_320.onnx')
        self.declare_parameter('image_topic', '/depth_cam/rgb/image_raw')
        self.declare_parameter('conf', 0.5)              # 신뢰도 기준 (F-01 초안 0.5)
        self.declare_parameter('class_conf', ['no_helmet:0.3', 'excavator:0.4'])   # 클래스별 기준 (v3에서 no_helmet 신뢰도가 낮음, 12/4)
        self.declare_parameter('iou', 0.45)              # 겹침 제거 기준
        self.declare_parameter('threads', 3)             # onnxruntime 스레드
        self.declare_parameter('class_map', DEFAULT_CLASS_MAP)
        self.declare_parameter('publish_debug_image', False)   # 상자 그린 영상(jpg) 발행 여부
        self.declare_parameter('camera_timeout', 3.0)    # 이 시간(초) 동안 영상이 없으면 경고 (CAMERA_LOST)
        self.declare_parameter('ppe_confirm_frames', 5)  # F-02: 연속 N프레임 같은 판정이면 확정
        self.declare_parameter('head_ratio', 0.33)       # F-02: 사람 상자 위쪽 몇 %를 머리로 볼지

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.class_map = dict(s.split(':', 1) for s in g('class_map'))
        self.conf = float(g('conf'))
        self.class_conf = {k: float(v) for k, v in (s.split(':', 1) for s in g('class_conf') if s)}
        min_conf = min([self.conf] + list(self.class_conf.values()))   # 모델에서는 가장 낮은 기준으로 받고, 아래에서 클래스별로 거름
        self.camera_timeout = float(g('camera_timeout'))
        self.debug = bool(g('publish_debug_image'))

        self.ppe = PpeTracker(g('ppe_confirm_frames'))
        self.head_ratio = float(g('head_ratio'))
        self.yolo = YoloOnnx(g('model_path'), min_conf, g('iou'), g('threads'))
        self.get_logger().info('모델: {} (입력 {}), 클래스: {}'.format(
            g('model_path'), self.yolo.size, list(self.yolo.names.values())))

        self.bridge = CvBridge()
        self.latest = None            # 가장 최근 영상 메시지 (처리 전)
        self.last_rx = time.time()
        self.lost_warned = False
        self.n_done, self.t_stat = 0, time.time()

        self.pub = self.create_publisher(DetectionArray, '/safe_rover/detections', 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '/safe_rover/detections/image/compressed', 1) \
            if self.debug else None
        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        self.create_timer(0.02, self.step)          # 새 영상이 있을 때만 추론 (가장 최근 1장만)
        self.get_logger().info('영상 대기: {}'.format(g('image_topic')))

    def on_image(self, msg):
        self.latest = msg
        self.last_rx = time.time()
        if self.lost_warned:
            self.get_logger().info('영상 다시 수신')
            self.lost_warned = False

    def step(self):
        if self.latest is None:
            if time.time() - self.last_rx > self.camera_timeout and not self.lost_warned:
                self.get_logger().warn('CAMERA_LOST: {:.0f}초 동안 영상 없음'.format(self.camera_timeout))
                self.lost_warned = True
            return
        msg, self.latest = self.latest, None
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        dets = self.yolo.detect(frame)

        out = DetectionArray()
        out.header = msg.header                     # 영상 시각·좌표계 그대로 (깊이와 맞출 때 필요)
        for name, conf, x1, y1, x2, y2 in dets:
            cname = self.class_map.get(name, name)
            if conf < self.class_conf.get(cname, self.conf):
                continue
            d = Detection()
            d.class_name = cname
            d.confidence = conf
            d.x_min, d.y_min, d.x_max, d.y_max = x1, y1, x2, y2
            d.has_position = False                  # F-03에서 채움
            d.ppe_status = ''
            out.detections.append(d)

        # F-02 보호구 판정: 사람마다 머리·몸통 위치의 보호구 상자로 판정, 연속 N프레임이면 확정
        persons = [d for d in out.detections if d.class_name == 'person']
        items = [(d.class_name, d.confidence, (d.x_min, d.y_min, d.x_max, d.y_max))
                 for d in out.detections if d.class_name != 'person']
        statuses = self.ppe.update([(d.x_min, d.y_min, d.x_max, d.y_max) for d in persons], items,
                                   head_ratio=self.head_ratio)
        for d, st in zip(persons, statuses):
            d.ppe_status = st
        self.pub.publish(out)

        if self.dbg_pub is not None:
            for d in out.detections:
                c = COLORS.get(d.class_name, (200, 200, 200))
                cv2.rectangle(frame, (d.x_min, d.y_min), (d.x_max, d.y_max), c, 2)
                label = '{} {:.2f}{}'.format(d.class_name, d.confidence, ' ' + d.ppe_status if d.ppe_status else '')
                cv2.putText(frame, label, (d.x_min, max(12, d.y_min - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
            img = CompressedImage()
            img.header, img.format = msg.header, 'jpeg'
            img.data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            self.dbg_pub.publish(img)

        self.n_done += 1
        if time.time() - self.t_stat >= 10.0:
            self.get_logger().info('처리 {:.1f} FPS, 마지막 탐지 {}개'.format(
                self.n_done / (time.time() - self.t_stat), len(out.detections)))
            self.n_done, self.t_stat = 0, time.time()


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
