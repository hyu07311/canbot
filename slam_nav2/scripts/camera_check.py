#!/usr/bin/env python3
"""카메라 · YOLO · 라이다 점검 화면 (모터 없이 동작)

  python3 ~/slam_nav2/scripts/camera_check.py      (camera_check.sh 가 카메라 · 라이다와 함께 실행)

창 하나: [왼쪽] D435i 컬러 + YOLO 박스   [오른쪽] 뎁스(거리) 컬러 화면   [위] 라이다 정면 거리
  초록 박스 : 시연 기준 통과 (종류 Coca-Cola, 점수 >= 0.25) → 이게 떠야 mission 이 캔을 찾음
  노랑 박스 : 종류는 맞는데 점수가 모자람 (0.10~0.25) → 캔이 멀거나 · 잘리거나 · 어두움
  회색 박스 : (새 모델은 1종이라 거의 안 나옴)
  박스 글씨 : 종류 점수 / 뎁스 거리(m, 박스 가운데의 가까운 쪽 15%)
  뎁스 화면 : 가까울수록 빨강 → 멀수록 파랑, 검정 = 측정 안 됨(너무 가깝거나 반사)
터미널에도 0.5초마다 라이다 거리 · 검출 결과를 출력. 끝: 창에서 q 또는 터미널에서 Ctrl+C
"""
import math
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

os.environ.setdefault('YOLO_OFFLINE', '1')
from ultralytics import YOLO  # noqa: E402

MODEL = os.path.expanduser('~/yolo/coke_yolo26n.engine')   # 2026-11-29 코카콜라 전용 학습 모델
TARGET = {'Coca-Cola'}           # 시연 검출기(cola_detector) 설정과 같음
CONF_MISSION = 0.25
CONF_SHOW = 0.10
DEPTH_MAX = 2.0                  # 뎁스 화면 색 범위 (m)


class CameraCheck(Node):
    def __init__(self):
        super().__init__('camera_check')
        self.br = CvBridge()
        self.color = self.depth = self.scan = None
        self.create_subscription(Image, '/camera/d435i/color/image_raw', lambda m: setattr(self, 'color', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/d435i/aligned_depth_to_color/image_raw',
                                 lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.model = YOLO(MODEL, task='detect')
        self.last_print = 0.0

    def lidar_front(self):
        """라이다 정면(±10°)과 ±30° 최소 거리. 로봇 몸체 반사(0.06 m 이하)는 제외."""
        sc = self.scan
        if sc is None:
            return None, None
        best10 = best30 = float('inf')
        for i, r in enumerate(sc.ranges):
            a = math.atan2(math.sin(sc.angle_min + i * sc.angle_increment),
                           math.cos(sc.angle_min + i * sc.angle_increment))
            if not math.isfinite(r) or r <= 0.06:
                continue
            if abs(a) <= math.radians(10):
                best10 = min(best10, r)
            if abs(a) <= math.radians(30):
                best30 = min(best30, r)
        return best10, best30

    def step(self):
        if self.color is None:
            return None
        img = self.br.imgmsg_to_cv2(self.color, 'bgr8')
        depth = self.br.imgmsg_to_cv2(self.depth, 'passthrough').astype(np.float32) / 1000.0 \
            if self.depth is not None else None
        r = self.model.predict(img, imgsz=640, conf=CONF_SHOW, verbose=False)[0]
        dets = []
        for b in r.boxes:
            x1, y1, x2, y2 = [int(v) for v in b.xyxy[0]]
            name, conf = r.names[int(b.cls[0])], float(b.conf[0])
            d = None
            if depth is not None and depth.shape[:2] == img.shape[:2]:
                cx, cy, hw, hh = (x1 + x2) // 2, (y1 + y2) // 2, max(2, (x2 - x1) // 4), max(2, (y2 - y1) // 4)
                patch = depth[cy - hh:cy + hh, cx - hw:cx + hw]
                patch = patch[patch > 0.05]
                if patch.size:
                    d = float(np.percentile(patch, 15))
            ok = name in TARGET and conf >= CONF_MISSION
            col = (0, 220, 0) if ok else ((0, 220, 255) if name in TARGET else (160, 160, 160))
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
            label = f'{name} {conf:.2f}' + (f' / {d:.2f}m' if d else '')
            cv2.putText(img, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
            dets.append((ok, name, conf, d))
        # 뎁스 컬러 화면
        if depth is not None:
            dn = np.clip(depth / DEPTH_MAX, 0, 1)
            dcol = cv2.applyColorMap((255 - dn * 255).astype(np.uint8), cv2.COLORMAP_JET)
            dcol[depth <= 0.01] = 0
            dcol = cv2.resize(dcol, (img.shape[1], img.shape[0]))
            h, w = img.shape[:2]
            cv2.line(dcol, (w // 2 - 10, h // 2), (w // 2 + 10, h // 2), (255, 255, 255), 1)
            cv2.line(dcol, (w // 2, h // 2 - 10), (w // 2, h // 2 + 10), (255, 255, 255), 1)
            c = depth[h // 2, w // 2] if depth.shape[:2] == (h, w) else 0
            cv2.putText(dcol, f'center {c:.2f} m' if c > 0 else 'center: no depth', (10, h - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        else:
            dcol = np.zeros_like(img)
            cv2.putText(dcol, 'no depth', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        view = np.hstack([img, dcol])
        f10, f30 = self.lidar_front()
        top = (f'LIDAR front(+-10deg) {f10:.2f} m   (+-30deg) {f30:.2f} m' if f10 is not None
               else 'LIDAR: no /scan')
        ok_n = sum(1 for d in dets if d[0])
        top += f'   |   YOLO pass {ok_n} / shown {len(dets)}'
        cv2.rectangle(view, (0, 0), (view.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(view, top, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if time.monotonic() - self.last_print > 0.5:
            self.last_print = time.monotonic()
            txt = ', '.join(f"{'OK ' if ok else ''}{n} {c:.2f}" + (f' {d:.2f}m' if d else '')
                            for ok, n, c, d in sorted(dets, key=lambda x: -x[2])[:4]) or '검출 없음'
            lid = f'라이다 정면 {f10:.2f} m (±30° {f30:.2f} m)' if f10 is not None else '라이다 없음'
            print(f'[{time.strftime("%H:%M:%S")}] {lid} | YOLO: {txt}', flush=True)
        return view


def main():
    rclpy.init()
    n = CameraCheck()
    print(__doc__.split('터미널에도')[0])
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.02)
            view = n.step()
            if view is not None:
                cv2.imshow('camera_check (q = quit)', view)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
