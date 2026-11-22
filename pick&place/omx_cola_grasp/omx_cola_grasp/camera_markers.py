"""손목 카메라(D435i)와 로보티즈 마운트(stand_rs-d435_s01.stl) 3D 모델을 RViz 마커로 표시.

좌표: d435i_link = RealSense camera_link (왼쪽 IR 렌즈 위치, x 전방 / y 왼쪽 / z 위).
- D435 메시: realsense2_description 의 _d435.urdf.xacro 와 같은 오프셋.
- 마운트 STL (mm, X=렌즈 방향, Y=위, Z=오른쪽): 카메라 뒷면이 STL X=0 면, 카메라 중심이 (Y=12.5, Z=0).
  -> camera_link 기준 위치 (-0.02075, -0.0175, -0.0125), Rx(+90°).
"""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from visualization_msgs.msg import Marker, MarkerArray


def mesh_marker(mid, frame, uri, pos, quat, scale, rgba):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = 'wrist_camera', mid, Marker.MESH_RESOURCE, Marker.ADD
    m.mesh_resource = uri
    m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
    m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = quat
    m.scale.x = m.scale.y = m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    m.mesh_use_embedded_materials = False
    return m


class CameraMarkers(Node):
    def __init__(self):
        super().__init__('camera_markers')
        frame = self.declare_parameter('camera_frame', 'd435i_link').value
        stl = os.path.join(get_package_share_directory('omx_cola_grasp'), 'meshes', 'stand_rs-d435_s01.stl')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/wrist_camera_markers', qos)
        s = 0.70710678
        arr = MarkerArray(markers=[
            # D435 본체: 메시 원점은 앞 유리판, 두 IR 렌즈 사이. rpy (pi/2, 0, pi/2)
            mesh_marker(0, frame, 'package://realsense2_description/meshes/d435.dae',
                        (0.0043, -0.0175, 0.0), (0.5, 0.5, 0.5, 0.5), 1.0, (0.75, 0.75, 0.78, 1.0)),
            # 로보티즈 마운트 (mm -> m)
            mesh_marker(1, frame, 'file://' + stl,
                        (-0.02075, -0.0175, -0.0125), (s, 0.0, 0.0, s), 0.001, (0.15, 0.45, 0.95, 1.0)),
        ])
        self.timer = self.create_timer(1.0, lambda: self.pub.publish(arr))
        self.get_logger().info(f'카메라/마운트 모델 표시: {frame}')


def main():
    rclpy.init()
    rclpy.spin(CameraMarkers())


if __name__ == '__main__':
    main()
