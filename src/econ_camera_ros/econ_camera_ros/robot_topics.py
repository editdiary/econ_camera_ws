"""Vision60 로봇 상태·명령·GQ7 토픽 목록과 그 토픽을 받기 위한 DDS 설정 — 순수 모듈(ROS 불필요).

출처: `docs/all_topics/Vision60_every-record_topics.md`(동료 연구원의 상시 기록기 `robot_logger`).
목록은 그 기록기가 실제로 실행하는 `ros2 bag record` 인자와 같은 50개(영상·깊이·점구름 제외).

로봇 토픽은 우리 카메라/LiDAR(기본 도메인 0, 기본 RMW)와 **다른 DDS 도메인**에 있다:
`ROS_DOMAIN_ID=123` + `rmw_cyclonedds_cpp`. 또한 CycloneDDS가 기본으로 고르는 인터페이스
(Wi-Fi 등)로는 로봇 쪽 참가자를 못 찾으므로 **로봇망 인터페이스(eno1)로 고정**해야 한다
(2026-12-07 실측: 기본 69토픽·로봇 발행자 0 → eno1 고정 193토픽·수신 정상).

하나의 bag에 넣는 방법 = **domain_bridge**(`ros-humble-domain-bridge`): 브리지 프로세스만
Cyclone+eno1로 띄워 도메인 123 토픽을 구독하고 우리 도메인(기본 0)에 다시 발행한다. 로봇 쪽엔
구독자 하나가 늘 뿐이고, 카메라·LiDAR는 검증된 기본 RMW(FastDDS) 그대로다.
브리지가 다시 발행할 때도 같은 형 정의가 필요하므로 `bridge_config`는 설치된 형만 넣는다.
"""

ROBOT_DOMAIN_ID = 123
ROBOT_RMW = "rmw_cyclonedds_cpp"
ROBOT_IFACE = "eno1"

# (토픽, 종류, 메시지 형) — 종류: "state"=계속 나옴, "event"=누가 보낼 때만(정지 상태 0건 정상).
# 형은 2026-12-07 도메인 123 `ros2 topic list -t` 실측. None = 형 미상(브리지 불가). rtk_nav 2개는 동료 소스에서 확인.
ROBOT_TOPIC_SPECS = [
    # 로봇(MCU) 상태
    ("/mcu/state/vel", "state", "geometry_msgs/msg/TwistStamped"),
    ("/mcu/state/rel_pose", "state", "geometry_msgs/msg/PoseStamped"),
    ("/mcu/state/z_rel", "state", "std_msgs/msg/Float32"),
    ("/mcu/state/imu", "state", "sensor_msgs/msg/Imu"),
    ("/mcu/state/d_imu", "state", "draper_msgs/msg/ImuBundle"),
    ("/mcu/state/se2twist_des", "state", "geometry_msgs/msg/TwistStamped"),
    ("/mcu/state/residuals", "state", "std_msgs/msg/Float32MultiArray"),
    ("/mcu/state/toe_array", "state", "draper_msgs/msg/ToeArray"),
    ("/mcu/state/plannerLog", "state", "robot_control_msgs/msg/PlannerLog"),
    ("/mcu/state/motorData", "state", "sensor_msgs/msg/JointState"),
    ("/mcu/state/jointURDF", "state", "sensor_msgs/msg/JointState"),
    ("/mcu/state/battery", "state", "sensor_msgs/msg/BatteryState"),
    ("/ghost_bms_info", "state", "ghost_bms_interfaces/msg/GhostBMSInfo"),
    ("/state/heartbeat", "state", "ghost_manager_interfaces/msg/Heartbeat"),
    ("/mcu/state/param", "event", "ghost_manager_interfaces/msg/Param"),
    ("/mcu/command/param", "event", "ghost_manager_interfaces/msg/Param"),
    ("/sensor_status_text", "state", "std_msgs/msg/String"),
    ("/mm/status", "state", "std_msgs/msg/String"),
    # 명령(사람/원격이 보낼 때만)
    ("/mcu/command/manual_twist", "event", "geometry_msgs/msg/Twist"),
    ("/mcu/command/remote_twist", "event", "geometry_msgs/msg/Twist"),
    ("/mcu/command/robotMode", "event", "std_msgs/msg/UInt64"),
    ("/mcu/command/pose", "event", "geometry_msgs/msg/Pose"),
    ("/command/setAction", "event", "std_msgs/msg/UInt32"),
    ("/command/setControlMode", "event", "std_msgs/msg/UInt32"),
    ("/command/setEStop", "event", "std_msgs/msg/UInt32"),
    ("/command/setRun", "event", "std_msgs/msg/UInt32"),
    ("/command/setGait", "event", "std_msgs/msg/UInt32"),
    ("/command/setRobotMode", "event", "std_msgs/msg/UInt64"),
    ("/command/setHighStep", "event", "std_msgs/msg/UInt32"),
    ("/command/setBlindStairs", "event", "std_msgs/msg/UInt32"),
    ("/command/setHill", "event", "std_msgs/msg/UInt32"),
    ("/command/setSand", "event", "std_msgs/msg/UInt32"),
    ("/command/setLegLock", "event", "std_msgs/msg/UInt32"),
    ("/joy", "event", "sensor_msgs/msg/Joy"),
    # GQ7(GNSS/INS, gx5 드라이버)
    ("/gx5/nav/odom", "state", "nav_msgs/msg/Odometry"),
    ("/gx5/nav/status", "state", "ros2_mscl_interfaces/msg/MSCLFilterStatus"),
    ("/gx5/imu/data", "state", "sensor_msgs/msg/Imu"),
    ("/gx5/mag", "state", "sensor_msgs/msg/MagneticField"),
    ("/gx5/compass", "state", "std_msgs/msg/Float64"),
    ("/gx5/device/status", "state", "ros2_mscl_interfaces/msg/MSCLStatus"),
    ("/gx5/gnss1/fix", "state", "sensor_msgs/msg/NavSatFix"),
    ("/gx5/gnss2/fix", "state", "sensor_msgs/msg/NavSatFix"),
    ("/gx5/gnss1/fixInfo", "state", "ros2_mscl_interfaces/msg/GNSSFixInfo"),
    ("/gx5/gnss2/fixInfo", "state", "ros2_mscl_interfaces/msg/GNSSFixInfo"),
    ("/gx5/rtk/status", "state", "ros2_mscl_interfaces/msg/RTKStatus"),
    # 좌표·주행
    ("/tf", "state", "tf2_msgs/msg/TFMessage"),
    ("/tf_static", "state", "tf2_msgs/msg/TFMessage"),
    ("/odom", "state", "nav_msgs/msg/Odometry"),
    # 주행 도구(rtk_nav node.py)를 켤 때만 발행 — 평소 0건이 정상이라 event로 분류
    ("/rtk_nav/state", "event", "std_msgs/msg/String"),
    ("/rtk_nav/alive", "event", "std_msgs/msg/String"),
]
ROBOT_TOPICS = [t for t, _, _ in ROBOT_TOPIC_SPECS]
EVENT_TOPICS = {t for t, k, _ in ROBOT_TOPIC_SPECS if k == "event"}
# 동료 기록기 목록엔 있지만 평소 발행자가 없는 토픽(2026-12-07·08 실측). 브리지·녹화엔 그대로 두되
# 점검 도구는 '문제'로 세지 않는다 — 매번 ❌가 떠서 진짜 문제를 가리지 않게.
SILENT_TOPICS = {"/gx5/device/status", "/odom"}
# 로봇 컴퓨터(Xavier) — 로봇망 연결 확인(ping)용.
ROBOT_HOST = "192.168.168.105"

# Ghost 전용 메시지 형 — humble 기본엔 없다. 동료 ws에서 정의·빌드 파일만 복사한 src/ghost_msgs/
# (gitignore, README 참고)를 빌드해 쓴다. 없으면 bridgeable_topics가 해당 토픽을 뺀다.
CUSTOM_TYPE_PACKAGES = [
    "draper_msgs",
    "robot_control_msgs",
    "ghost_bms_interfaces",
    "ghost_manager_interfaces",
    "ros2_mscl_interfaces",
]


def cyclonedds_uri(iface=ROBOT_IFACE):
    """CycloneDDS를 한 인터페이스로 고정하는 인라인 설정(CYCLONEDDS_URI 값)."""
    return (
        "<CycloneDDS><Domain><General><Interfaces>"
        f'<NetworkInterface name="{iface}"/>'
        "</Interfaces></General></Domain></CycloneDDS>"
    )


def robot_env(iface=ROBOT_IFACE, domain=ROBOT_DOMAIN_ID):
    """로봇 토픽을 받는 프로세스에 덮어쓸 환경변수."""
    return {
        "ROS_DOMAIN_ID": str(domain),
        "RMW_IMPLEMENTATION": ROBOT_RMW,
        "CYCLONEDDS_URI": cyclonedds_uri(iface),
    }


def type_package(msg_type):
    """'pkg/msg/Name' -> 'pkg'."""
    return msg_type.split("/")[0]


def bridgeable_topics(available_packages):
    """(브리지·녹화할 (토픽, 형) 목록, 빠진 (토픽, 이유) 목록).

    available_packages: 이 환경에서 찾을 수 있는 메시지 패키지 이름 집합(런치가 ament index로 조회).
    형 미상(None)이거나 형 패키지가 없는 토픽은 뺀다 — 넣으면 domain_bridge가 형을 못 불러온다.
    """
    keep, skipped = [], []
    for topic, _, msg_type in ROBOT_TOPIC_SPECS:
        if msg_type is None:
            skipped.append((topic, "형 미상(발행자 없음)"))
        elif type_package(msg_type) not in available_packages:
            skipped.append((topic, f"형 정의 없음({type_package(msg_type)})"))
        else:
            keep.append((topic, msg_type))
    return keep, skipped


def bridge_config(topics, to_domain=0, name="robot_bridge", from_domain=ROBOT_DOMAIN_ID):
    """domain_bridge YAML 문자열. topics = [(토픽, 형)]. 이름 바꾸지 않고 그대로 옮긴다."""
    lines = [f"name: {name}", f"from_domain: {from_domain}", f"to_domain: {to_domain}", "topics:"]
    for topic, msg_type in topics:
        lines += [f"  {topic}:", f"    type: {msg_type}"]
    return "\n".join(lines) + "\n"
