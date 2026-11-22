"""MoveIt RViz + 카메라 점구름/영상/인식 위치를 한 화면에. (move_group, 하드웨어, realsense는 따로 실행)"""
import os
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mc = get_package_share_directory('turtlebot3_manipulation_moveit_config')
    desc = xacro.process_file(os.path.join(get_package_share_directory('turtlebot3_manipulation_description'),
                                           'urdf', 'turtlebot3_manipulation.urdf.xacro')).toxml()
    with open(os.path.join(mc, 'config', 'turtlebot3_manipulation.srdf')) as f:
        srdf = f.read()
    with open(os.path.join(mc, 'config', 'kinematics.yaml')) as f:
        kin = yaml.safe_load(f)
    rviz = os.path.join(get_package_share_directory('omx_cola_grasp'), 'rviz', 'moveit_camera.rviz')
    return LaunchDescription([
        Node(package='omx_cola_grasp', executable='camera_markers', name='camera_markers'),
        Node(
        package='rviz2', executable='rviz2', name='rviz2_moveit_camera', output='log', arguments=['-d', rviz],
        parameters=[{'robot_description': desc, 'robot_description_semantic': srdf}, kin])])
