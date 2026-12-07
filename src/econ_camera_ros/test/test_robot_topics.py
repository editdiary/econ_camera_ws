from econ_camera_ros.robot_topics import (EVENT_TOPICS, ROBOT_TOPICS, cyclonedds_uri,
                                          robot_env)


def test_topic_list_matches_logger():
    assert len(ROBOT_TOPICS) == 50
    assert len(set(ROBOT_TOPICS)) == 50
    assert all(t.startswith("/") for t in ROBOT_TOPICS)
    assert EVENT_TOPICS <= set(ROBOT_TOPICS)
    assert "/command/setEStop" in EVENT_TOPICS and "/mcu/state/imu" not in EVENT_TOPICS


def test_robot_env_pins_interface():
    env = robot_env("eth9")
    assert env["ROS_DOMAIN_ID"] == "123"
    assert env["RMW_IMPLEMENTATION"] == "rmw_cyclonedds_cpp"
    assert 'name="eth9"' in cyclonedds_uri("eth9")


def test_bridgeable_topics_skips_missing_types():
    from econ_camera_ros.robot_topics import ROBOT_TOPIC_SPECS, bridgeable_topics
    std = {"std_msgs", "geometry_msgs", "sensor_msgs", "nav_msgs", "tf2_msgs"}
    keep, skipped = bridgeable_topics(std)
    assert len(keep) + len(skipped) == len(ROBOT_TOPIC_SPECS)
    kept = dict(keep)
    assert kept["/mcu/state/vel"] == "geometry_msgs/msg/TwistStamped"
    assert "/mcu/state/d_imu" not in kept and kept["/rtk_nav/state"] == "std_msgs/msg/String"
    keep_all, _ = bridgeable_topics(std | {"draper_msgs"})
    assert "/mcu/state/d_imu" in dict(keep_all)


def test_bridge_config_yaml():
    import yaml
    from econ_camera_ros.robot_topics import bridge_config
    cfg = yaml.safe_load(bridge_config([("/joy", "sensor_msgs/msg/Joy")], to_domain=5))
    assert cfg["from_domain"] == 123 and cfg["to_domain"] == 5
    assert cfg["topics"]["/joy"]["type"] == "sensor_msgs/msg/Joy"
