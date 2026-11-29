"""한 번에 실행: 하드웨어(팔·바퀴, 라이다 제외) + MoveIt + D435i + 검출기 + 손목 카메라 TF + grasp_node (+ RViz).

  ros2 launch omx_cola_grasp system.launch.py            # RViz 포함
  ros2 launch omx_cola_grasp system.launch.py rviz:=false
그다음: ros2 run omx_cola_grasp pick_place [--execute] [--off]
끝낼 때: ros2 run omx_cola_grasp arm_off  (준비 자세 -> 바로 토크 OFF) 후 이 launch 를 Ctrl+C

- 검출 결과는 /cola/live_point (grasp_node 는 /cola/target_point 만 받음 -> 검출만으로 팔이 움직이지 않음)
- mission:=true (팀 시연 미션 aruco/turtlebot3_mission 용): 검출 결과 -> /cola/target_point (mission_node · arm_server 가 구독),
  grasp_node 입력 -> /grasp/target (arm_server 가 안정된 목표 1개만 넘김), 완료 신호 /grasp/result
- grasp_node 는 execute:=false 로 시작. pick_place 가 필요할 때만 켬
- 인터넷 불필요: YOLO_OFFLINE=1, 모델·메시·설정 모두 로컬
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC


def inc(pkg, name, args=None, cond=None):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=(args or {}).items(), condition=cond)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('model_path', default_value='/home/orin/yolo/coke_yolo26n.engine'),   # 2026-11-29 코카콜라 전용 학습 모델
        DeclareLaunchArgument('target_class', default_value='Coca-Cola'),
        DeclareLaunchArgument('conf_threshold', default_value='0.25'),
        DeclareLaunchArgument('mission', default_value='false', description='팀 시연 미션용 토픽 연결'),
        SetEnvironmentVariable('YOLO_OFFLINE', '1'),
        # 1) 하드웨어 (켤 때 OpenCR 펌웨어가 팔을 대기 자세로 들어 올림 -> 주변 비우기)
        inc('turtlebot3_manipulation_bringup', 'base.launch.py'),
        # 2) 카메라
        inc('realsense2_camera', 'rs_launch.py', {
            'camera_name': 'd435i', 'align_depth.enable': 'true', 'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '640x480x30', 'depth_module.depth_profile': '480x270x30'}),
        # 3) 하드웨어가 뜬 뒤 MoveIt / 검출기 / grasp_node / RViz
        TimerAction(period=12.0, actions=[
            inc('turtlebot3_manipulation_moveit_config', 'move_group.launch.py', {'use_sim': 'false'}),
            # 단독 집기·놓기 (pick_place 도구)
            inc('omx_cola_grasp', 'grasp.launch.py', {
                'execute': 'false', 'detector': 'true', 'camera_tf': 'true',
                'model_path': LC('model_path'), 'target_class': LC('target_class'),
                'conf_threshold': LC('conf_threshold'),
                'detect_topic': '/cola/live_point'}, cond=UnlessCondition(LC('mission'))),
            # 팀 시연 미션 (mission_node · arm_server)
            inc('omx_cola_grasp', 'grasp.launch.py', {
                'execute': 'true', 'detector': 'true', 'camera_tf': 'true',
                'model_path': LC('model_path'), 'target_class': LC('target_class'),
                'conf_threshold': LC('conf_threshold'),
                'detect_topic': '/cola/target_point', 'grasp_target_topic': '/grasp/target'},
                cond=IfCondition(LC('mission'))),
            inc('omx_cola_grasp', 'view.launch.py', cond=IfCondition(LC('rviz'))),
        ]),
    ])
