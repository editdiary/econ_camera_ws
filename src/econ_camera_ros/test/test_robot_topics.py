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
