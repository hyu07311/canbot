"""전체 흐름: 카메라 TF + YOLO 검출 + 집기 노드 + 미션 노드.

미리 실행: hardware.launch.py, move_group.launch.py, realsense(camera_name:=d435i, 640x480x30 프로필 — README 참고), Nav2(지도 포함)
예) ros2 launch omx_cola_grasp mission.launch.py execute:=true model_path:=/home/orin/yolo/best.engine \
      pickup_pose:='[1.0, 0.5, 0.0]' return_pose:='[0.0, 0.0, 0.0]'
시작: ros2 service call /cola/start_mission std_srvs/srv/Trigger   (auto_start:=true 면 바로)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('omx_cola_grasp')
    passthrough = ['execute', 'use_sim_time', 'model_path', 'target_class', 'camera_tf', 'camera_frame',
                   'cam_parent', 'cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw']
    defaults = {'execute': 'false', 'use_sim_time': 'false', 'model_path': 'best.pt',
                'target_class': 'cola', 'camera_tf': 'true', 'camera_frame': 'd435i_link',
                'cam_parent': 'link5', 'cam_x': '0.053', 'cam_y': '0.012', 'cam_z': '0.046',
                'cam_pitch': '0.1248'}  # 손목 D435i 실측 보정값 (2026-11-22, 로보티즈 원래 값 0.070 0 0.052)
    args = [DeclareLaunchArgument(n, default_value=defaults.get(n, '0.0')) for n in passthrough] + [
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('pickup_pose', default_value='[0.0]', description='[x, y, yaw] map, 생략=[0.0]'),
        DeclareLaunchArgument('return_pose', default_value='[0.0]'),
        DeclareLaunchArgument('fine_approach', default_value='true'),
    ]
    grasp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'grasp.launch.py')),
        launch_arguments=[(n, LC(n)) for n in passthrough] + [
            ('detector', 'true'), ('grasp_target_topic', '/cola/grasp_target')])
    mission = Node(
        package='omx_cola_grasp', executable='mission_node', name='cola_mission', output='screen',
        parameters=[{
            'use_sim_time': LC('use_sim_time'),
            'auto_start': ParameterValue(LC('auto_start'), value_type=bool),
            'pickup_pose': ParameterValue(LC('pickup_pose'), value_type=None),
            'return_pose': ParameterValue(LC('return_pose'), value_type=None),
            'fine_approach': ParameterValue(LC('fine_approach'), value_type=bool),
            'grasp_target_topic': '/cola/grasp_target',
        }])
    return LaunchDescription(args + [grasp, mission])
