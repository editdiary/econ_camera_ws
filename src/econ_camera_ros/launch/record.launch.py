"""카메라만 녹화: capture 노드 + ros2 bag record(mcap). LiDAR 불필요.

실행:
  ros2 launch econ_camera_ros record.launch.py                    # 연결된 카메라 자동 감지
  ros2 launch econ_camera_ros record.launch.py devices:=0,1,2     # 장치 직접 지정
  ros2 launch econ_camera_ros record.launch.py output:=run01      # bag 폴더 이름 지정

bag은 실행 디렉터리에 rosbag2_<timestamp>/(또는 output)로 생성된다. 녹화 토픽은
/camera{N}/image_raw/compressed (N = 녹화 카메라). Ctrl-C 시 노드와 recorder가 함께 종료된다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from econ_cam import controls
from econ_camera_ros import record_config


def _setup(context):
    detected = [c["dev"] for c in controls.detect_cameras()]
    devs = record_config.resolve_devices(LaunchConfiguration("devices").perform(context), detected)
    summary, warn = record_config.device_summary(devs)
    output = LaunchConfiguration("output").perform(context)
    return [
        LogInfo(msg=("[경고] " if warn else "") + summary),
        Node(package="econ_camera_ros", executable="capture", name="econ_camera_capture",
             output="screen", parameters=[{"devices": devs}]),
        ExecuteProcess(cmd=record_config.record_cmd(devs, lidar=False, output=output),
                       output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("devices", default_value="auto",
                              description="'auto'(연결된 AR0234 전부) 또는 장치 번호 목록(예: 0,1,2)"),
        DeclareLaunchArgument("output", default_value="",
                              description="bag 폴더 경로. 비우면 rosbag2_<timestamp>"),
        OpaqueFunction(function=_setup),
    ])
