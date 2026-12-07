"""카메라 + LiDAR + Vision60 로봇 토픽을 하나의 bag(mcap)으로 녹화.

실행:
  ros2 launch econ_camera_ros record_robot.launch.py                 # 카메라 자동 감지 + LiDAR + 로봇
  ros2 launch econ_camera_ros record_robot.launch.py lidar:=false    # LiDAR 없이
  ros2 launch econ_camera_ros record_robot.launch.py devices:=0,1 output:=~/bags/run01
  ros2 launch econ_camera_ros record_robot.launch.py robot_iface:=eno1

구성: record_all과 같은 capture 노드·LiDAR 드라이버 + **domain_bridge** + bag record.
- 로봇 토픽은 도메인 123·CycloneDDS에 있다. domain_bridge 프로세스만 Cyclone(로봇망 인터페이스
  고정)으로 띄워 우리 도메인(ROS_DOMAIN_ID, 기본 0)으로 옮겨 오고, 녹화기는 지금처럼 기본 RMW로
  카메라·LiDAR·로봇 토픽을 한 bag에 쓴다. 로봇 쪽엔 구독자 하나가 늘 뿐이고 우리 토픽은 로봇
  도메인에 나가지 않는다.
- LiDAR 드라이버의 /tf는 로봇 /tf와 섞이지 않게 **/unilidar/tf로 remap**한다.
- 브리지·녹화는 이 환경에 메시지 형 정의가 있는 로봇 토픽만 넣는다(없는 것은 시작 로그에 나열).
  Ghost 전용 형까지 넣으려면 그 메시지 패키지 ws를 이 ws보다 **먼저** source한 뒤 실행한다.
사전조건: `sudo apt install ros-humble-domain-bridge`, 로봇망(eno1) 연결, LiDAR 쓰면 192.168.1.2/24.
확인: `tools/check_recording.py`(카메라)·`mapping/check_lidar_bag.py`(LiDAR)·`ros2 bag info`(로봇).
"""

import os
import tempfile

from ament_index_python.packages import (get_package_prefix, get_package_share_directory,
                                         get_packages_with_prefixes)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

from econ_cam import controls
from econ_camera_ros import record_config, robot_topics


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
    use_lidar = LaunchConfiguration("lidar").perform(context).lower() in ("1", "true", "yes")
    iface = LaunchConfiguration("robot_iface").perform(context)

    # 로봇 토픽 → 브리지 설정(설치된 형만)
    robot, skipped = robot_topics.bridgeable_topics(set(get_packages_with_prefixes()))
    to_domain = int(os.environ.get("ROS_DOMAIN_ID", "0") or 0)
    if to_domain == robot_topics.ROBOT_DOMAIN_ID:
        raise RuntimeError("ROS_DOMAIN_ID가 로봇 도메인(123)과 같다 — 우리 쪽은 다른 도메인이어야 한다")
    cfg = tempfile.NamedTemporaryFile("w", prefix="robot_bridge_", suffix=".yaml", delete=False)
    cfg.write(robot_topics.bridge_config(robot, to_domain=to_domain))
    cfg.close()
    bridge_env = robot_topics.robot_env(iface)
    bridge_env.pop("ROS_DOMAIN_ID")  # 도메인은 YAML의 from/to가 정한다

    extra = (record_config.LIDAR_TOPICS_REMAPPED if use_lidar else []) + [t for t, _ in robot]
    actions = [
        LogInfo(msg=("[경고] " if warn else "") + summary),
        LogInfo(msg=f"bag 저장 경로: {output}"),
        LogInfo(msg=f"로봇 토픽 {len(robot)}개 브리지(도메인 {robot_topics.ROBOT_DOMAIN_ID}→"
                    f"{to_domain}, {iface}), 제외 {len(skipped)}개: "
                    + ", ".join(f"{t}[{r}]" for t, r in skipped)),
        Node(package="econ_camera_ros", executable="capture", name="econ_camera_capture",
             output="screen", parameters=[{"devices": devs}]),
        ExecuteProcess(cmd=["ros2", "run", "domain_bridge", "domain_bridge", cfg.name],
                       additional_env=bridge_env, output="screen"),
    ]
    if use_lidar:
        lidar_launch = os.path.join(get_package_share_directory("unitree_lidar_ros2"),
                                    "launch_no_rviz.py")
        actions.append(GroupAction([
            SetRemap(src="/tf", dst=record_config.LIDAR_TF_REMAPPED),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch)),
        ]))
    actions.append(ExecuteProcess(
        cmd=record_config.record_cmd(devs, lidar=False, output=output, extra_topics=extra),
        output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("devices", default_value="auto",
                              description="'auto'(연결된 AR0234 전부) 또는 장치 번호 목록(예: 0,1,2)"),
        DeclareLaunchArgument("output", default_value="",
                              description="bag 폴더 경로. 비우면 <ws>/data/lab_test/rosbag2_<timestamp>"),
        DeclareLaunchArgument("lidar", default_value="true",
                              description="true면 Unitree L2 LiDAR도 기동·녹화(/tf는 /unilidar/tf로)"),
        DeclareLaunchArgument("robot_iface", default_value=robot_topics.ROBOT_IFACE,
                              description="로봇망 인터페이스(CycloneDDS 고정용)"),
        OpaqueFunction(function=_setup),
    ])
