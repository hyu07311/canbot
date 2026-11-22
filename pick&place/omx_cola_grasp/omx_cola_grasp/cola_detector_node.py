"""YOLO(학습한 콜라 모델) + D435i 정렬 뎁스 -> /cola/target_point (PointStamped, 카메라 optical 프레임).

필요: realsense2_camera 를 align_depth.enable:=true 로 실행
  ros2 launch realsense2_camera rs_launch.py camera_name:=d435i align_depth.enable:=true rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=640x480x30
오린에서는 model_path 에 TensorRT .engine 파일을 쓰면 훨씬 빠름 (yolo export format=engine half=True)
"""
import os
os.environ.setdefault('YOLO_OFFLINE', '1')   # 인터넷 확인 시도 안 함 (오프라인 동작)
import cv2  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import PointStamped
from ultralytics import YOLO

from omx_cola_grasp.depth_utils import deproject, robust_depth


class ColaDetector(Node):
    def __init__(self):
        super().__init__('cola_detector')
        p = self.declare_parameter
        p('model_path', 'best.pt')
        p('target_class', 'cola')          # 학습 시 클래스 이름
        p('conf_threshold', 0.5)
        p('imgsz', 640)
        p('device', '0')                   # 오린 GPU. CPU 테스트는 'cpu'
        p('color_topic', '/camera/d435i/color/image_raw')
        p('depth_topic', '/camera/d435i/aligned_depth_to_color/image_raw')
        p('info_topic', '/camera/d435i/color/camera_info')
        p('output_topic', '/cola/target_point')
        p('publish_debug_image', True)
        p('depth_percentile', 0.15)
        p('select', 'nearest')             # nearest = 가장 가까운 물체 / score = 신뢰도 - 0.1*거리        # bbox 중앙 영역 뎁스의 분위수. 투명 병 너머 배경을 피하려고 가까운 쪽 사용

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gp = gp
        self.model = YOLO(gp('model_path'))
        names = self.model.names
        wanted = [c.strip() for c in str(gp('target_class')).split(',') if c.strip()]   # 예: 'cup,bottle'
        ids = [i for i, n in names.items() if n in wanted]
        if not ids:
            raise RuntimeError(f"모델에 '{gp('target_class')}' 클래스 없음. 클래스 목록: {names}")
        self.class_ids = ids
        self.class_id = ids[0]
        self.bridge = CvBridge()
        self.k = None

        self.create_subscription(CameraInfo, gp('info_topic'), self._on_info, qos_profile_sensor_data)
        color = message_filters.Subscriber(self, Image, gp('color_topic'), qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(self, Image, gp('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 5, 0.05)
        self.sync.registerCallback(self._on_images)
        self.pub = self.create_publisher(PointStamped, gp('output_topic'), 10)
        self.dbg = self.create_publisher(Image, '/cola/debug_image', 1) if gp('publish_debug_image') else None
        self.get_logger().info(f"모델 로드: {gp('model_path')} (클래스 '{gp('target_class')}'={self.class_id})")

    def _publish_debug(self, img, header):
        if self.dbg is not None:
            out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
            out.header = header
            self.dbg.publish(out)

    def _on_info(self, msg):
        self.k = list(msg.k)

    def _on_images(self, color_msg, depth_msg):
        if self.k is None:
            return
        img = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        scale = 0.001 if depth.dtype.kind == 'u' else 1.0     # 16UC1(mm) / 32FC1(m)

        r = self.model.predict(img, imgsz=self.gp('imgsz'), conf=self.gp('conf_threshold'),
                               classes=self.class_ids, device=self.gp('device'), verbose=False)[0]
        plot = r.plot()
        if len(r.boxes) == 0:
            self._publish_debug(plot, color_msg.header)
            return

        best = None   # 신뢰도 높고 가까운 캔 선택
        for box in r.boxes:
            x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
            d = robust_depth(depth, x1, y1, x2, y2, scale, percentile=self.gp('depth_percentile'))
            if d is None:
                continue
            score = -d if self.gp('select') == 'nearest' else float(box.conf[0]) - 0.1 * d
            if best is None or score > best[0]:
                best = (score, (x1 + x2) / 2, (y1 + y2) / 2, d)
        if best is None:
            self._publish_debug(plot, color_msg.header)
            return

        _, u, v, d = best
        cv2.circle(plot, (int(u), int(v)), 8, (255, 0, 255), -1)          # 선택된 목표 (분홍)
        cv2.putText(plot, f'target {d:.3f} m', (int(u) + 10, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
        self._publish_debug(plot, color_msg.header)
        x, y, z = deproject(u, v, d, self.k)
        msg = PointStamped()
        msg.header = color_msg.header           # frame: camera_color_optical_frame
        msg.point.x, msg.point.y, msg.point.z = x, y, z
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ColaDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
