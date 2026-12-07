"""Vision60 로봇 상태·명령·GQ7 토픽 목록과 그 토픽을 받기 위한 DDS 설정 — 순수 모듈(ROS 불필요).

출처: `docs/all_topics/Vision60_every-record_topics.md`(동료 연구원의 상시 기록기 `robot_logger`).
목록은 그 기록기가 실제로 실행하는 `ros2 bag record` 인자와 같은 50개(영상·깊이·점구름 제외).

로봇 토픽은 우리 카메라/LiDAR(기본 도메인 0, 기본 RMW)와 **다른 DDS 도메인**에 있다:
`ROS_DOMAIN_ID=123` + `rmw_cyclonedds_cpp`. 또한 CycloneDDS가 기본으로 고르는 인터페이스
(Wi-Fi 등)로는 로봇 쪽 참가자를 못 찾으므로 **로봇망 인터페이스(eno1)로 고정**해야 한다
(2026-12-07 실측: 기본 69토픽·로봇 발행자 0 → eno1 고정 193토픽·수신 정상).
"""

ROBOT_DOMAIN_ID = 123
ROBOT_RMW = "rmw_cyclonedds_cpp"
ROBOT_IFACE = "eno1"

# (토픽, 종류) — 종류: "state"=계속 나옴, "event"=누가 보낼 때만(정지 상태 0건 정상)
ROBOT_TOPIC_SPECS = [
    # 로봇(MCU) 상태
    ("/mcu/state/vel", "state"),
    ("/mcu/state/rel_pose", "state"),
    ("/mcu/state/z_rel", "state"),
    ("/mcu/state/imu", "state"),
    ("/mcu/state/d_imu", "state"),
    ("/mcu/state/se2twist_des", "state"),
    ("/mcu/state/residuals", "state"),
    ("/mcu/state/toe_array", "state"),
    ("/mcu/state/plannerLog", "state"),
    ("/mcu/state/motorData", "state"),
    ("/mcu/state/jointURDF", "state"),
    ("/mcu/state/battery", "state"),
    ("/ghost_bms_info", "state"),
    ("/state/heartbeat", "state"),
    ("/mcu/state/param", "event"),
    ("/mcu/command/param", "event"),
    ("/sensor_status_text", "state"),
    ("/mm/status", "state"),
    # 명령(사람/원격이 보낼 때만)
    ("/mcu/command/manual_twist", "event"),
    ("/mcu/command/remote_twist", "event"),
    ("/mcu/command/robotMode", "event"),
    ("/mcu/command/pose", "event"),
    ("/command/setAction", "event"),
    ("/command/setControlMode", "event"),
    ("/command/setEStop", "event"),
    ("/command/setRun", "event"),
    ("/command/setGait", "event"),
    ("/command/setRobotMode", "event"),
    ("/command/setHighStep", "event"),
    ("/command/setBlindStairs", "event"),
    ("/command/setHill", "event"),
    ("/command/setSand", "event"),
    ("/command/setLegLock", "event"),
    ("/joy", "event"),
    # GQ7(GNSS/INS, gx5 드라이버)
    ("/gx5/nav/odom", "state"),
    ("/gx5/nav/status", "state"),
    ("/gx5/imu/data", "state"),
    ("/gx5/mag", "state"),
    ("/gx5/compass", "state"),
    ("/gx5/device/status", "state"),
    ("/gx5/gnss1/fix", "state"),
    ("/gx5/gnss2/fix", "state"),
    ("/gx5/gnss1/fixInfo", "state"),
    ("/gx5/gnss2/fixInfo", "state"),
    ("/gx5/rtk/status", "state"),
    # 좌표·주행
    ("/tf", "state"),
    ("/tf_static", "state"),
    ("/odom", "state"),
    ("/rtk_nav/state", "state"),
    ("/rtk_nav/alive", "state"),
]
ROBOT_TOPICS = [t for t, _ in ROBOT_TOPIC_SPECS]
EVENT_TOPICS = {t for t, k in ROBOT_TOPIC_SPECS if k == "event"}

# Ghost 전용 메시지 형 — 이 ws/humble엔 정의가 없어 그대로는 기록 불가(rosbag2가 건너뜀).
# 정의 원본은 로봇(Xavier), Orin엔 동료의 ~/rtk_nav_ws에 미러 설치(다른 계정, 읽기 권한 없음).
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
