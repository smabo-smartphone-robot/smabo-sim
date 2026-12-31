"""SimRobot speaks smabo-mcu protocol: frames in, frames out."""

import json
import math

import pytest

from smabo_sim.config import Config
from smabo_sim.engines import create_engine
from smabo_sim.protocol_gen import PROTOCOL_VERSION
from smabo_sim.robot import SimRobot
from smabo_sim.world import World


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def make(overrides=None, world=None):
    cfg = Config(overrides={"sim": {"encoder_noise": 0.0, "lidar_noise": 0.0, "seed": 1,
                                    "motor_time_constant": 1e-6}, **(overrides or {})})
    world = world or World.from_dict({"shapes": [{"type": "room", "x": 0, "y": 0, "w": 10, "h": 10}]})
    out: list[dict] = []
    clock = Clock()
    robot = SimRobot(cfg, create_engine("kinematic", world, cfg),
                     lambda s: out.append(json.loads(s)), clock=clock, wall=lambda: 1000.25)
    return robot, out, clock


def run(robot, clock, seconds, dt=0.01):
    for _ in range(int(round(seconds / dt))):
        clock.t += dt
        robot.physics_step(dt)


def publish(robot, topic, msg):
    robot.on_message(json.dumps({"op": "publish", "topic": topic, "msg": msg}))


def test_rosbridge_connect_advertises_and_subscribes_like_the_mcu():
    robot, out, _ = make()
    robot.on_server_connect()
    adv = {(f["topic"], f["type"]) for f in out if f["op"] == "advertise"}
    sub = {(f["topic"], f["type"]) for f in out if f["op"] == "subscribe"}
    assert ("/odom", "nav_msgs/msg/Odometry") in adv
    assert ("/scan", "sensor_msgs/msg/LaserScan") in adv
    assert ("/cmd_vel", "geometry_msgs/msg/Twist") in sub
    assert ("/joint_trajectory", "trajectory_msgs/msg/JointTrajectory") in sub
    said = {f["topic"]: f["msg"] for f in out if f["op"] == "publish"}
    assert said["/hello"]["client"] == "smabo-mcu" and said["/hello"]["http_port"] == 80
    assert said["/mobile_robot_info"]["enabled"] is True and said["/joint_info"]["arms"]
    assert "/sensor_info" in said


def test_connect_publishes_config_without_wifi():
    robot, out, _ = make()
    robot.on_server_connect()
    pub = [f for f in out if f["op"] == "publish" and f["topic"] == "/config"]
    assert len(pub) == 1
    cfg = json.loads(pub[0]["msg"]["data"])
    assert cfg["dc"]["wheel_separation"] == 0.13
    assert "wifi" not in cfg
    # advertise comes before the publish (rosbridge requires it)
    assert out.index(pub[0]) > max(i for i, f in enumerate(out) if f["op"] == "advertise")


def test_cmd_vel_drives_and_the_wheels_report_their_speed():
    robot, out, clock = make()
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}, "angular": {"z": 0.0}})
    robot._last_wheel_pub = clock.t
    run(robot, clock, 0.2)
    robot.publish_wheels()
    js = [f for f in out if f.get("topic") == "/joint_states"][-1]["msg"]
    r = robot.cfg.get("dc.wheel_radius")
    assert js["name"] == ["left_wheel_joint", "right_wheel_joint"]
    assert [w * r for w in js["velocity"]] == pytest.approx([0.2, 0.2], rel=1e-3)
    assert [a * r for a in js["position"]] == pytest.approx([0.04, 0.04], rel=1e-2)
    assert robot.engine.pose().x == pytest.approx(0.04, rel=1e-2)
    # /odom, integrated by the sim's firmware as smabo-mcu does, then the wheels
    topics = [f.get("topic") for f in out if f.get("topic") in ("/odom", "/joint_states")]
    assert topics[-2:] == ["/odom", "/joint_states"]
    odom = [f for f in out if f.get("topic") == "/odom"][-1]["msg"]
    assert odom["pose"]["pose"]["position"]["x"] == pytest.approx(0.04, rel=1e-2)
    assert odom["twist"]["twist"]["linear"]["x"] == pytest.approx(0.2, rel=1e-3)


def test_robot_stops_after_cmd_timeout():
    robot, _, clock = make()
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
    run(robot, clock, 2.0)
    assert robot.engine.pose().x == pytest.approx(0.1, abs=0.01)   # 0.5 s of motion


def test_wall_blocks_translation_but_encoders_keep_counting():
    world = World.from_dict({"shapes": [{"type": "wall", "x1": 0.15, "y1": -1, "x2": 0.15, "y2": 1}]})
    robot, _, clock = make(world=world)
    for _ in range(10):
        publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
        run(robot, clock, 0.1)
    assert robot.engine.pose().x < 0.07
    d_l, _ = robot.engine.read_wheel_distance()
    assert d_l == pytest.approx(0.2, rel=0.05)


def test_drive_ignored_when_drive_modes_off():
    robot, _, clock = make({"modes": {"encoder_drive": False, "dc_drive": False}})
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
    run(robot, clock, 0.3)
    assert robot.engine.pose().x == pytest.approx(0.0)


def test_servo_command_moves_joint_states():
    robot, out, clock = make({"modes": {"servos": True}})
    publish(robot, "/joint_trajectory", {"joint_names": ["arm_joint_1"],
                                      "points": [{"positions": [math.radians(30)],
                                                  "time_from_start": {"sec": 0, "nanosec": 0}}]})
    run(robot, clock, 1.0)
    robot.publish_joint_states()
    js = [f for f in out if f.get("topic") == "/joint_states"][-1]["msg"]
    pos = dict(zip(js["name"], js["position"]))
    assert math.degrees(pos["arm_joint_1"]) == pytest.approx(30.0)
    assert js["header"]["stamp"] == {"sec": 1000, "nanosec": 250000000}


def test_scan_matches_ld06_message_shape_and_sees_walls():
    robot, out, _ = make()
    robot.publish_scan()
    msg = [f for f in out if f.get("topic") == "/scan"][-1]["msg"]
    assert msg["header"]["frame_id"] == "laser"
    assert len(msg["ranges"]) == 360 and msg["angle_min"] == 0.0
    assert msg["ranges"][0] == pytest.approx(5.0, abs=1e-3)      # +x wall
    assert msg["ranges"][90] == pytest.approx(5.0, abs=1e-3)     # +y wall (CCW)


def test_scan_off_when_lidar_mode_off():
    robot, out, _ = make({"modes": {"lidar": False}})
    robot.publish_scan()
    assert not [f for f in out if f.get("topic") == "/scan"]


@pytest.mark.parametrize("engine", ["kinematic", "mujoco"])
def test_distance_sensors_in_the_settings_are_simulated(engine):
    if engine == "mujoco":
        pytest.importorskip("mujoco")
    cfg = {"sensors": {"front": {"driver": "x", "x": 0.07, "max_range": 6.0, "fov_deg": 10},
                       "left": {"driver": "x", "y": 0.08, "yaw_deg": 90, "max_range": 2.0},
                       "off": {"driver": "x", "enabled": False}}}
    robot, out, _ = make(cfg)
    if engine == "mujoco":
        robot.engine = create_engine("mujoco", robot.engine.world, robot.cfg)
        robot.engine.step(0.01)
    robot.publish_ranges()
    got = {f["msg"]["header"]["frame_id"]: f["msg"] for f in out if f.get("topic") == "/range"}
    assert set(got) == {"front", "left"}
    assert got["front"]["range"] == pytest.approx(4.93, abs=0.01)      # the wall at x = 5
    assert got["left"]["range"] is None and got["left"]["max_range"] == 2.0     # nothing in reach
    assert robot.status_json()["sensors"] == {"front": True, "left": True}


def test_ping_is_echoed_on_pong():
    robot, out, _ = make()
    publish(robot, "/ping", {"data": "tok-1"})
    assert out[-1] == {"op": "publish", "topic": "/pong", "msg": {"data": "tok-1"}}


def test_set_mode_enforces_encoder_over_dc():
    robot, _, _ = make()
    robot.set_mode({"dc_drive": True})
    assert robot.cfg.get("modes.dc_drive") is False and robot.cfg.get("modes.encoder_drive") is True


def test_set_config_rebuilds_servos_keeping_position():
    # by hand only: the neck's default random motion would move it too
    robot, _, clock = make({"modes": {"servos": True}, "servos": {"behavior": "manual"}})
    publish(robot, "/joint_trajectory", {"joint_names": ["head_pan"], "points": [{"positions": [math.radians(40)]}]})
    run(robot, clock, 1.0)
    robot.set_config({"servos": {"joints": {"head_pan": {"max_speed": 30}}}})
    assert math.degrees(robot.servos.state()["head_pan"]) == pytest.approx(40.0)
    assert robot.cfg.get("servos.joints.head_pan.max_speed") == 30


def test_rest_config_masks_wifi_password_and_keeps_it_on_echo():
    robot, _, _ = make()
    robot.cfg.update({"wifi": {"ssid": "home", "password": "secret"}})
    assert robot.config_json()["wifi"] == {**robot.cfg.data["wifi"], "password": "****"}
    # sending the masked settings back must not overwrite the real password
    robot.set_config({"wifi": {"ssid": "home2", "password": "****"}})
    assert robot.cfg.data["wifi"]["password"] == "secret"
    assert robot.cfg.data["wifi"]["ssid"] == "home2"
    robot.set_config({"wifi": {"password": "****"}})
    assert robot.cfg.data["wifi"]["password"] == "secret"
    robot.set_config({"wifi": {"password": "new"}})
    assert robot.cfg.data["wifi"]["password"] == "new"


def test_hello_on_connect_and_warning_on_server_protocol_mismatch():
    robot, out, _ = make()
    robot.on_server_connect()
    hello = [f for f in out if f.get("topic") == "/hello" and f["op"] == "publish"]
    assert hello[0]["msg"]["protocol"] == PROTOCOL_VERSION
    out.clear()
    publish(robot, "/server/info", {"protocol": PROTOCOL_VERSION, "server": "smabo-server"})
    assert not [f for f in out if f["op"] == "notice"]
    other = PROTOCOL_VERSION + 1
    publish(robot, "/server/info", {"protocol": other, "server": "smabo-server"})
    publish(robot, "/server/info", {"protocol": other, "server": "smabo-server"})
    notes = [f for f in out if f["op"] == "notice"]
    assert len(notes) == 1 and "protocol mismatch" in notes[0]["message"]   # warned once


def test_encoder_drive_spins_at_the_commanded_rate_despite_min_duty():
    robot, _, clock = make({"dc": {"min_duty": 0.7}})
    yaw0 = robot.engine.pose().yaw
    for _ in range(40):                                    # 2 s, cmd_vel and encoders at 20 Hz
        publish(robot, "/cmd_vel", {"linear": {"x": 0.0}, "angular": {"z": 0.6}})
        run(robot, clock, 0.05)
        robot.publish_wheels()
    assert robot.engine.pose().yaw - yaw0 == pytest.approx(1.2, rel=0.05)



def test_the_emergency_stop_holds_the_robot_until_released():
    robot, out, clock = make()
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
    run(robot, clock, 0.1)
    publish(robot, "/emergency_stop", {"data": True})
    x = robot.engine.pose().x
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
    run(robot, clock, 0.3)
    assert robot.engine.pose().x == pytest.approx(x, abs=1e-3)
    assert any(f.get("message") == "emergency stop" for f in out if f["op"] == "notice")
    publish(robot, "/emergency_stop", {"data": False})
    publish(robot, "/cmd_vel", {"linear": {"x": 0.2}})
    run(robot, clock, 0.2)
    assert robot.engine.pose().x > x + 0.02


def test_a_joint_range_beyond_the_servo_is_put_at_its_ends():
    robot, _, _ = make()
    robot.set_config({"servos": {"joints": {"head_pan": {"min_angle": -120, "max_angle": 100}}}})
    assert robot.cfg.get("servos.joints.head_pan.min_angle") == -90
    assert robot.cfg.get("servos.joints.head_pan.max_angle") == 90
