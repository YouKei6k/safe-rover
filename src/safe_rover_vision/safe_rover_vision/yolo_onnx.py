"""YOLOv8 ONNX detector (onnxruntime, CPU).

ultralytics 없이 ONNX 파일만으로 탐지한다. (로봇 도커에 이미 있는 onnxruntime·OpenCV·numpy만 사용)
- 입력: BGR 영상 (크기 상관없음, 비율 유지해 정사각형으로 맞춤 = letterbox)
- 출력: [(클래스 이름, 신뢰도, x1, y1, x2, y2), ...]  좌표는 원래 영상 픽셀
"""
import ast

import cv2
import numpy as np
import onnxruntime as ort


def nms_by_class(xywh, scores, classes, conf, iou):
    """클래스별 겹친 상자 제거.

    OpenCV 4.7 이상은 NMSBoxesBatched를 쓰고, 그보다 낮은 버전(예: 4.5.4)은
    클래스마다 상자를 멀리 떨어뜨려(offset) NMSBoxes 한 번으로 같은 결과를 낸다.
    """
    if hasattr(cv2.dnn, 'NMSBoxesBatched'):
        return cv2.dnn.NMSBoxesBatched(xywh, scores, classes, conf, iou)
    off = 10000.0                                     # 영상 크기보다 충분히 큰 값
    shifted = [[x + c * off, y + c * off, w, h] for (x, y, w, h), c in zip(xywh, classes)]
    return cv2.dnn.NMSBoxes(shifted, scores, conf, iou)


class YoloOnnx:
    def __init__(self, model_path, conf=0.5, iou=0.45, threads=3):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = int(threads)      # Jetson Nano: 카메라 켠 상태에서 3이 가장 빠름 (12/3 측정)
        self.sess = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        self.size = int(inp.shape[2])                 # 320 또는 640 (export 때 imgsz)
        meta = self.sess.get_modelmeta().custom_metadata_map
        self.names = ast.literal_eval(meta['names']) if 'names' in meta else {}   # {0: 'Hardhat', ...}
        self.conf = float(conf)
        self.iou = float(iou)

    def _letterbox(self, img):
        """비율을 유지해 size×size 로 줄이고 남는 곳은 회색(114)으로 채운다."""
        h, w = img.shape[:2]
        r = min(self.size / h, self.size / w)
        nw, nh = int(round(w * r)), int(round(h * r))
        px, py = (self.size - nw) / 2, (self.size - nh) / 2
        resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(py - 0.1)), int(round(py + 0.1))
        left, right = int(round(px - 0.1)), int(round(px + 0.1))
        out = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        return out, r, left, top

    def detect(self, bgr):
        h, w = bgr.shape[:2]
        img, r, px, py = self._letterbox(bgr)
        blob = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        pred = self.sess.run(None, {self.input_name: blob})[0][0].T      # (N, 4 + 클래스 수)

        scores = pred[:, 4:]
        cls = scores.argmax(axis=1)
        conf = scores[np.arange(len(scores)), cls]
        keep = conf >= self.conf
        if not keep.any():
            return []
        pred, cls, conf = pred[keep], cls[keep], conf[keep]

        # 중심(cx, cy), 크기(bw, bh) -> 원래 영상의 좌상단 x, y, 너비, 높이
        cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        x1 = (cx - bw / 2 - px) / r
        y1 = (cy - bh / 2 - py) / r
        x2 = (cx + bw / 2 - px) / r
        y2 = (cy + bh / 2 - py) / r
        x1, x2 = np.clip(x1, 0, w - 1), np.clip(x2, 0, w - 1)
        y1, y2 = np.clip(y1, 0, h - 1), np.clip(y2, 0, h - 1)

        xywh = np.stack([x1, y1, x2 - x1, y2 - y1], axis=1).tolist()
        idx = nms_by_class(xywh, conf.tolist(), cls.tolist(), self.conf, self.iou)   # 클래스별 겹침 제거
        out = []
        for i in np.array(idx).flatten():
            name = self.names.get(int(cls[i]), str(int(cls[i])))
            out.append((name, float(conf[i]), int(x1[i]), int(y1[i]), int(x2[i]), int(y2[i])))
        out.sort(key=lambda d: -d[1])
        return out
