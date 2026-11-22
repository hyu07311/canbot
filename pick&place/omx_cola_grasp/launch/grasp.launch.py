"""카메라 static TF + 콜라 검출 + 집기 노드 실행.

D435i는 로보티즈 전용 마운트(stand_rs-d435_s01)로 그리퍼 위(손목)에 고정 -> link5 -> d435i_link 고정 TF (eye-in-hand).
기본값은 로보티즈 open_manipulator_perceptions/ar_pose.launch 의 값: "0.070 0 0.052 0 0 0 link5 camera_link".
카메라를 몸체에 고정했다면 cam_parent:=base_link 와 실측값 사용.
realsense: ros2 launch realsense2_camera rs_launch.py camera_name:=d435i align_depth.enable:=true rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=640x480x30
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('omx_cola_grasp'), 'config', 'grasp_params.yaml')
    args = [
        DeclareLaunchArgument('execute', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('detector', default_value='false', description='YOLO 검출 노드 실행'),
        DeclareLaunchArgument('model_path', default_value='best.pt'),
        DeclareLaunchArgument('target_class', default_value='cola', description='COCO 기본 모델 테스트 시 bottle'),
        DeclareLaunchArgument('conf_threshold', default_value='0.25',
                              description='COCO 기본 모델은 캔을 cup 0.3 정도로 봄 -> 0.25'),
        DeclareLaunchArgument('detect_topic', default_value='/cola/target_point', description='검출 결과 토픽'),
        DeclareLaunchArgument('grasp_target_topic', default_value='/cola/target_point',
                              description='grasp_node 입력. 미션 모드에선 /cola/grasp_target'),
        DeclareLaunchArgument('camera_tf', default_value='true', description='base_link->D435i 프레임 발행'),
        # URDF에 Pi 카메라용 camera_link가 이미 있어 충돌 -> realsense를 camera_name:=d435i 로 실행
        DeclareLaunchArgument('camera_frame', default_value='d435i_link'),
        # 실측 보정값 [m, rad] (link5 기준, 2026-11-22 손끝 터치 + 핸드아이 피치). 로보티즈 원래 값: 0.070 0 0.052, 각도 0
        DeclareLaunchArgument('cam_parent', default_value='link5'),
        DeclareLaunchArgument('cam_x', default_value='0.053'),
        DeclareLaunchArgument('cam_y', default_value='0.012'),
        DeclareLaunchArgument('cam_z', default_value='0.046'),
        DeclareLaunchArgument('cam_roll', default_value='0.0'),
        DeclareLaunchArgument('cam_pitch', default_value='0.1248'),   # 아래로 숙이면 + (실측 7.15°)
        DeclareLaunchArgument('cam_yaw', default_value='0.0'),
    ]
    sim = {'use_sim_time': LC('use_sim_time')}
    return LaunchDescription(args + [
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_tf',
             condition=IfCondition(LC('camera_tf')), parameters=[sim],
             arguments=['--x', LC('cam_x'), '--y', LC('cam_y'), '--z', LC('cam_z'),
                        '--roll', LC('cam_roll'), '--pitch', LC('cam_pitch'), '--yaw', LC('cam_yaw'),
                        '--frame-id', LC('cam_parent'), '--child-frame-id', LC('camera_frame')]),
        Node(package='omx_cola_grasp', executable='cola_detector', name='cola_detector', output='screen',
             condition=IfCondition(LC('detector')),
             parameters=[sim, {'model_path': LC('model_path'), 'target_class': LC('target_class'),
                               'output_topic': LC('detect_topic'),
                               'conf_threshold': ParameterValue(LC('conf_threshold'), value_type=float)}]),
        Node(package='omx_cola_grasp', executable='grasp_node', name='cola_grasp', output='screen',
             parameters=[params, sim, {'execute': LC('execute'),
                                                'target_topic': LC('grasp_target_topic')}]),
    ])
