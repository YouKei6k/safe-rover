"""F-01 AI 객체 탐지 노드.

카메라 컬러 영상 -> YOLO(ONNX) -> /safe_rover/detections (DetectionArray)

실행:
  ros2 run safe_rover_vision detector
  ros2 run safe_rover_vision detector --ros-args -p model_path:=/home/ubuntu/share/tmp/saferover_models/ppe_320.onnx

F-02: 사람(person)의 ppe_status = OK / NO_HELMET / NO_VEST / NO_PPE / NEED_CHECK (ppe.py)
F-03: 깊이 영상으로 position / has_position, 작업자–중장비 가장자리 거리 (depth.py)
F-04: 거리·보호구로 위험 등급 -> /safe_rover/risk, 캡처 사진 저장 (risk.py)
      팔이 PATROL 자세(지점에서 감시 중)일 때만 위험을 판단 (이동 중 HOME 자세에서는 판단 안 함, 12/7 회의)
"""
import os
import threading
import time
from collections import deque

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from safe_rover_interfaces.msg import Detection, DetectionArray, Risk

from .depth import box_depth, edge_distance, to_meters, to_point
from .ppe import PpeTracker
from .risk import RiskJudge, describe
from .yolo_onnx import YoloOnnx

try:                                                   # 팔 서보 명령 (Hiwonder ros_robot_controller)
    from ros_robot_controller_msgs.msg import ServosPosition
except ImportError:
    ServosPosition = None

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
        self.declare_parameter('model_path', '/home/ubuntu/share/tmp/saferover_models/ppe_v4_320.onnx')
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
        self.declare_parameter('depth_topic', '/depth_cam/depth/image_raw')     # F-03: 컬러에 정렬된 깊이 (depth_registration:=true)
        self.declare_parameter('info_topic', '/depth_cam/rgb/camera_info')      # F-03: 정렬된 깊이는 컬러 카메라 내부값을 씀
        self.declare_parameter('danger_distance', 0.5)   # F-04: 이 거리(m) 이내 위험
        self.declare_parameter('caution_distance', 1.0)  # F-04: 이 거리(m) 이내 주의
        self.declare_parameter('repeat_sec', 10.0)       # F-04: 같은 사건 재발행 금지 시간(초)
        self.declare_parameter('capture_dir', '/home/ubuntu/share/tmp/saferover_captures')   # F-04: 위험 캡처 저장 폴더
        self.declare_parameter('pose_gate', True)        # F-04: PATROL 자세일 때만 위험 판단
        # servo_states는 실제 값이 아니라 항상 500을 보내므로(12/7 확인), 팔에 보낸 명령으로 자세를 추적
        self.declare_parameter('servo_topic', '/ros_robot_controller/bus_servo/set_position')
        self.declare_parameter('patrol_pose', [500, 600, 250, 317, 500])   # 서보 1~5번 (12/2 확정)
        self.declare_parameter('pose_tolerance', 25)     # 서보 값 허용 오차 (약 6도)
        self.declare_parameter('min_period', 0.0)        # 팔이 PATROL일 때도 탐지 최소 간격(초), 0이면 매 프레임 (CPU 절약, 12/11)
        self.declare_parameter('idle_period', 1.0)       # 팔이 PATROL이 아닐 때(주행 중) 이 간격(초)으로만 계산(관리자 화면은 1.5초 넘은 상자를 지움), 0이면 매 프레임 (CPU를 Nav2에 양보)
        self.declare_parameter('depth_reliable', True)   # 깊이를 RELIABLE로 받기 (BEST_EFFORT면 큰 깊이 메시지가 계산 중 통째로 버려짐, 12/9)
        self.declare_parameter('depth_max_age', 0.5)     # F-03: 컬러와 깊이 시각 차이가 이보다 크면 깊이를 쓰지 않음(초)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.class_map = dict(s.split(':', 1) for s in g('class_map'))
        self.conf = float(g('conf'))
        self.class_conf = {k: float(v) for k, v in (s.split(':', 1) for s in g('class_conf') if s)}
        min_conf = min([self.conf] + list(self.class_conf.values()))   # 모델에서는 가장 낮은 기준으로 받고, 아래에서 클래스별로 거름
        self.camera_timeout = float(g('camera_timeout'))
        self.debug = bool(g('publish_debug_image'))

        self.ppe = PpeTracker(g('ppe_confirm_frames'))
        self.risk = RiskJudge(g('danger_distance'), g('caution_distance'), g('repeat_sec'))
        self.capture_dir = g('capture_dir')
        self.pose_gate = bool(g('pose_gate'))
        self.idle_period = float(g('idle_period'))
        self.min_period = float(g('min_period'))
        self.last_infer = 0.0
        self.n_skip = 0
        self.patrol_pose = [int(v) for v in g('patrol_pose')]
        self.pose_tol = int(g('pose_tolerance'))
        self.arm, self.arm_until = {}, 0.0   # 마지막으로 보낸 서보 값, 그 동작이 끝나는 시각
        if self.pose_gate and ServosPosition is None:
            self.get_logger().warn('ros_robot_controller_msgs가 없어 팔 자세 확인 없이 위험을 판단합니다 (pose_gate 끔)')
            self.pose_gate = False
        os.makedirs(self.capture_dir, exist_ok=True)
        self.head_ratio = float(g('head_ratio'))
        self.yolo = YoloOnnx(g('model_path'), min_conf, g('iou'), g('threads'))
        self.get_logger().info('모델: {} (입력 {}), 클래스: {}'.format(
            g('model_path'), self.yolo.size, list(self.yolo.names.values())))

        self.bridge = CvBridge()
        self.latest = None            # 가장 최근 영상 메시지 (처리 전)
        self.last_rx = time.time()
        self.lost_warned = False
        self.n_done, self.t_stat = 0, time.time()
        self.depth_buf = deque(maxlen=15)   # 최근 깊이 메시지 (stamp 초, 도착 시각, msg) 약 0.5초 분량
        self.latest_rx = 0.0          # 처리할 영상이 도착한 시각
        self.depth_how = '없음' 
        self.k = None                 # camera_info.k
        self.depth_max_age = float(g('depth_max_age'))
        self.min_distance = None      # 이번 프레임 작업자–중장비 최소 거리 (m, F-04에서 사용)
        self.last_arm = 'UNKNOWN'

        self.pub = self.create_publisher(DetectionArray, '/safe_rover/detections', 10)
        self.risk_pub = self.create_publisher(Risk, '/safe_rover/risk', 10)
        self.dbg_pub = self.create_publisher(CompressedImage, '/safe_rover/detections/image/compressed', 1) \
            if self.debug else None
        self.create_subscription(Image, g('image_topic'), self.on_image, qos_profile_sensor_data)
        # 깊이·내부값은 YOLO 계산(step)과 다른 스레드에서 받음: 계산이 길어도 깊이 수신이 밀리지 않게 (12/9)
        self.rx_group = MutuallyExclusiveCallbackGroup()
        self.n_depth = 0
        self.depth_lock = threading.Lock()
        depth_qos = qos_profile_sensor_data
        if g('depth_reliable'):
            depth_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, g('depth_topic'), self.on_depth, depth_qos,
                                 callback_group=self.rx_group)
        self.create_subscription(CameraInfo, g('info_topic'), self.on_info, qos_profile_sensor_data,
                                 callback_group=self.rx_group)
        if self.pose_gate:
            self.create_subscription(ServosPosition, g('servo_topic'), self.on_servo, 10)
        self.create_timer(0.02, self.step)          # 새 영상이 있을 때만 추론 (가장 최근 1장만)
        self.get_logger().info('영상 대기: {}'.format(g('image_topic')))

    def on_image(self, msg):
        self.latest = msg
        self.last_rx = self.latest_rx = time.time()
        if self.lost_warned:
            self.get_logger().info('영상 다시 수신')
            self.lost_warned = False

    def draw(self, frame, out):
        for d in out.detections:
            c = COLORS.get(d.class_name, (200, 200, 200))
            cv2.rectangle(frame, (d.x_min, d.y_min), (d.x_max, d.y_max), c, 2)
            label = '{} {:.2f}{}'.format(d.class_name, d.confidence, ' ' + d.ppe_status if d.ppe_status else '')
            cv2.putText(frame, label, (d.x_min, max(12, d.y_min - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
        if self.min_distance is not None:
            cv2.putText(frame, 'distance {:.2f} m'.format(self.min_distance), (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return frame

    def publish_risk(self, msg, frame, out, ev):
        level, rtype, dist = ev
        r = Risk()
        r.header = msg.header
        r.level, r.type, r.distance = level, rtype, float(dist)
        r.description = describe(level, rtype, dist)
        name = time.strftime('%Y%m%d_%H%M%S') + '_{}_{}.jpg'.format(level, rtype)
        path = os.path.join(self.capture_dir, name)
        if cv2.imwrite(path, self.draw(frame.copy(), out)):
            r.image_path = path
        else:
            self.get_logger().warn('캡처 저장 실패: {}'.format(path))
        self.risk_pub.publish(r)
        self.get_logger().info('위험 발행: 등급 {} {} ({})'.format(level, rtype, r.description))

    def on_servo(self, msg):
        for sp in msg.position:                 # 일부 서보만 보낸 명령도 있으므로 덮어쓰기
            self.arm[int(sp.id)] = int(sp.position)
        self.arm_until = time.time() + float(msg.duration)

    def arm_state(self):
        """'PATROL' / 'OTHER' / 'MOVING'(움직이는 중) / 'UNKNOWN'(노드 시작 후 팔 명령이 없음)"""
        if not self.pose_gate:
            return 'PATROL'
        if not self.arm:
            return 'UNKNOWN'
        if time.time() < self.arm_until:
            return 'MOVING'
        for sid, target in enumerate(self.patrol_pose, start=1):
            if sid not in self.arm or abs(self.arm[sid] - target) > self.pose_tol:
                return 'OTHER'
        return 'PATROL'

    def on_depth(self, msg):
        with self.depth_lock:
            self.n_depth += 1
            self.depth_buf.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, time.time(), msg))

    def on_info(self, msg):
        if self.k is None:
            self.get_logger().info('카메라 내부값 수신: fx {:.1f}, cx {:.1f}'.format(msg.k[0], msg.k[2]))
        self.k = list(msg.k)

    def step(self):
        if self.latest is None:
            if time.time() - self.last_rx > self.camera_timeout and not self.lost_warned:
                self.get_logger().warn('CAMERA_LOST: {:.0f}초 동안 영상 없음'.format(self.camera_timeout))
                self.lost_warned = True
            return
        msg, self.latest = self.latest, None
        t_rx = self.latest_rx
        # 주행 중(팔이 PATROL 아님)에는 위험 판단을 안 하므로 YOLO도 idle_period마다 한 번만 (관리자 화면 상자는 느리게 갱신)
        if self.idle_period > 0 and self.arm_state() != 'PATROL' and time.time() - self.last_infer < self.idle_period:
            self.n_skip += 1
            return
        # 위험 판단 중(팔 PATROL)에도 min_period보다 자주 계산하지 않음 (CPU를 카메라·Nav2에 양보)
        if self.min_period > 0 and time.time() - self.last_infer < self.min_period:
            self.n_skip += 1
            return
        self.last_infer = time.time()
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

        # F-03 깊이: 상자 안쪽 중앙값 -> 3차원 위치, 작업자–중장비 가장자리 거리
        # YOLO 계산(약 0.3초) 동안 깊이가 계속 들어오므로, 보관한 것 중 컬러와 시각이 가장 가까운 깊이를 고름
        # 시각(stamp)이 안 맞으면(컬러·깊이 시계가 다를 때) 도착 시각이 가장 가까운 깊이를 씀
        depth_m, dmsg = None, None
        if self.depth_buf and self.k is not None:
            with self.depth_lock:
                buf = list(self.depth_buf)
            t_img = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t_d, _, m = min(buf, key=lambda e: abs(e[0] - t_img))
            if abs(t_d - t_img) <= self.depth_max_age:
                dmsg, self.depth_how = m, '있음(시각)'
            else:
                _, a_d, m = min(buf, key=lambda e: abs(e[1] - t_rx))
                if abs(a_d - t_rx) <= self.depth_max_age:
                    dmsg, self.depth_how = m, '있음(도착, 시각차 {:.2f}s)'.format(t_d - t_img)
                else:
                    self.depth_how = '없음(시각차 {:.2f}s)'.format(t_d - t_img)
        elif self.k is None:
            self.depth_how = '없음(camera_info 없음)'
        else:
            self.depth_how = '없음(깊이 영상 없음)'
        if dmsg is not None:
            depth_m = to_meters(self.bridge.imgmsg_to_cv2(dmsg, 'passthrough'), dmsg.encoding)
        zs = {}
        if depth_m is not None:
            sx, sy = depth_m.shape[1] / frame.shape[1], depth_m.shape[0] / frame.shape[0]   # 깊이·컬러 크기가 다를 때
            for i, d in enumerate(out.detections):
                z = box_depth(depth_m, (d.x_min * sx, d.y_min * sy, d.x_max * sx, d.y_max * sy))
                if z is None:
                    continue
                zs[i] = z
                x, y, _ = to_point((d.x_min + d.x_max) / 2.0, (d.y_min + d.y_max) / 2.0, z, self.k)
                d.position.x, d.position.y, d.position.z = x, y, z
                d.has_position = True
        self.min_distance = None
        person_dist = {}             # 사람 detection id -> 가장 가까운 중장비까지 거리
        for i, p in enumerate(out.detections):
            if p.class_name != 'person' or i not in zs:
                continue
            for j, e in enumerate(out.detections):
                if e.class_name != 'excavator' or j not in zs:
                    continue
                dist = edge_distance((p.x_min, p.y_min, p.x_max, p.y_max), zs[i],
                                     (e.x_min, e.y_min, e.x_max, e.y_max), zs[j], self.k)
                if id(p) not in person_dist or dist < person_dist[id(p)]:
                    person_dist[id(p)] = dist
                if self.min_distance is None or dist < self.min_distance:
                    self.min_distance = dist

        # F-02 보호구 판정: 사람마다 머리·몸통 위치의 보호구 상자로 판정, 연속 N프레임이면 확정
        persons = [d for d in out.detections if d.class_name == 'person']
        items = [(d.class_name, d.confidence, (d.x_min, d.y_min, d.x_max, d.y_max))
                 for d in out.detections if d.class_name != 'person']
        statuses = self.ppe.update([(d.x_min, d.y_min, d.x_max, d.y_max) for d in persons], items,
                                   head_ratio=self.head_ratio)
        for d, st in zip(persons, statuses):
            d.ppe_status = st

        # F-04 위험 등급: 사람마다 (보호구 판정, 중장비까지 거리) -> 가장 높은 등급, 같은 사건 10초 재발행 금지
        self.last_arm = self.arm_state()
        if self.last_arm == 'PATROL':          # 이동 중(HOME)이나 자세를 모를 때는 판단하지 않음
            ev = self.risk.judge([(d.ppe_status, person_dist.get(id(d))) for d in persons])
            if ev is not None and self.risk.should_publish(ev[0], ev[1], time.time()):
                self.publish_risk(msg, frame, out, ev)
        else:
            self.risk.prox_count = 0             # 감시를 다시 시작하면 거리 연속 횟수도 처음부터
        self.pub.publish(out)

        if self.dbg_pub is not None:
            frame = self.draw(frame, out)
            img = CompressedImage()
            img.header, img.format = msg.header, 'jpeg'
            img.data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            self.dbg_pub.publish(img)

        self.n_done += 1
        if time.time() - self.t_stat >= 10.0:
            self.get_logger().info('처리 {:.1f} FPS{}, 마지막 탐지 {}개, 깊이 {} (10초간 {}장 수신), 작업자–중장비 {}, 팔 {}'.format(
                self.n_done / (time.time() - self.t_stat),
                ' (주행 중 절약: {}장 건너뜀)'.format(self.n_skip) if self.n_skip else '', len(out.detections),
                self.depth_how, self.n_depth,
                '{:.2f} m'.format(self.min_distance) if self.min_distance is not None else '-',
                {'PATROL': 'PATROL(판단함)', 'OTHER': 'PATROL 아님(판단 안 함)', 'MOVING': '움직이는 중(판단 안 함)',
                 'UNKNOWN': '명령 받은 적 없음 - arm_patrol 필요(판단 안 함)'}[self.last_arm]))
            self.n_done, self.n_skip, self.n_depth, self.t_stat = 0, 0, 0, time.time()


def main():
    rclpy.init()
    node = DetectorNode()
    ex = MultiThreadedExecutor(num_threads=2)   # 1: 영상·계산, 2: 깊이·내부값 수신
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
