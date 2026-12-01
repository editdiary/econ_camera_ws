"""카메라 + Unitree L2 LiDAR를 함께 기동하고 단일 bag(mcap)으로 녹화.

실행:
  ros2 launch econ_camera_ros record_all.launch.py                    # 연결된 카메라 자동 감지
  ros2 launch econ_camera_ros record_all.launch.py devices:=0,1,2     # 장치 직접 지정
  ros2 launch econ_camera_ros record_all.launch.py output:=~/bags/run01   # 저장 경로 지정

구성: capture 노드 + LiDAR(unitree_lidar_ros2 launch_no_rviz.py 재사용) + bag record.
녹화 토픽: /camera{N}/image_raw/compressed (N = 녹화 카메라) + /unilidar/cloud, /unilidar/imu,
/tf, /tf_static.
사전조건: 호스트 NIC 192.168.1.2/24, ping 192.168.1.62 OK (LiDAR 이더넷).
LiDAR가 연결돼 있지 않아도 카메라 녹화는 진행된다(LiDAR 토픽만 0개) — 녹화 후
`tools/check_recording.py`와 `mapping/check_lidar_bag.py`로 확인한다.
Ctrl-C 시 카메라 노드·LiDAR 노드·recorder 함께 종료.
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from econ_cam import controls
from econ_camera_ros import record_config


def _setup(context):
    detected = [c["dev"] for c in controls.detect_cameras()]
    devs = record_config.resolve_devices(LaunchConfiguration("devices").perform(context), detected)
    summary, warn = record_config.device_summary(devs)
    ws_root = record_config.ws_root_from_prefix(get_package_prefix("econ_camera_ros"))
    output = record_config.output_path(
        os.path.expanduser(LaunchConfiguration("output").perform(context)), ws_root)
    if os.path.exists(output):
        raise RuntimeError(f"bag 경로가 이미 있다: {output} — 다른 output을 지정한다")
    os.makedirs(os.path.dirname(output), exist_ok=True)  # ros2 bag은 마지막 폴더만 만든다
    lidar_launch = os.path.join(get_package_share_directory("unitree_lidar_ros2"),
                                "launch_no_rviz.py")
    return [
        LogInfo(msg=("[경고] " if warn else "") + summary),
        LogInfo(msg=f"bag 저장 경로: {output}"),
        Node(package="econ_camera_ros", executable="capture", name="econ_camera_capture",
             output="screen", parameters=[{"devices": devs}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch)),
        ExecuteProcess(cmd=record_config.record_cmd(devs, lidar=True, output=output),
                       output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("devices", default_value="auto",
                              description="'auto'(연결된 AR0234 전부) 또는 장치 번호 목록(예: 0,1,2)"),
        DeclareLaunchArgument("output", default_value="",
                              description="bag 폴더 경로. 비우면 <ws>/data/lab_test/rosbag2_<timestamp>"),
        OpaqueFunction(function=_setup),
    ])
