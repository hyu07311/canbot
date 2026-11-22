from glob import glob
from setuptools import setup

pkg = 'omx_cola_grasp'
setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/config', glob('config/*.yaml')),
        ('share/' + pkg + '/launch', glob('launch/*.py')),
        ('share/' + pkg + '/rviz', glob('rviz/*.rviz')),
        ('share/' + pkg + '/meshes', glob('meshes/*.stl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        f'grasp_node = {pkg}.grasp_node:main',
        f'cola_detector = {pkg}.cola_detector_node:main',
        f'mission_node = {pkg}.mission_node:main',
        f'camera_markers = {pkg}.camera_markers:main',
        f'handeye_calib = {pkg}.handeye_calib:main',
        f'arm_pose = {pkg}.arm_tools:pose_main',
        f'arm_off = {pkg}.arm_tools:off_main',
        f'arm_status = {pkg}.arm_tools:status_main',
        f'pick_place = {pkg}.pick_place:main',
        f'touch_calib = {pkg}.touch_calib:main',
    ]},
)
