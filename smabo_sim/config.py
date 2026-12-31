"""Configuration store with the same schema as smabo-mcu's config.json.

``DEFAULTS`` mirrors ``smabo-mcu/config.py`` key for key, so smabo-web's
config editor (which talks to ``GET/POST /config``) sees exactly what it would
see on the real board. Hardware-only keys (pins, I2C, Wi-Fi) are kept for
parity but have no effect in the simulator.

Differences from smabo-mcu defaults, chosen so the simulator works out of the
box against a server on this PC (``dart run smabo_server``, or smabo-app in the
iOS Simulator):

  * ``server`` → ``localhost:9090``, path ``/``.
  * ``modes``  → servos, encoder_drive and lidar on.
  * ``http``   → port 80 like the board; where it can't be opened (Linux
                 without root, or taken) the simulator falls back to 8080.
  * ``sim``    → simulator-only settings (engine, world, noise, rates).

An smabo-mcu ``config.json`` can be loaded on top (``--config``) to simulate a
specific robot with its real geometry and servo limits.
"""

from __future__ import annotations

import copy
import json
import os
from typing import Any


def _servo(channel, lo, hi, init=0, max_speed=120, enabled=True, invert=False):
    """Same helper as smabo-mcu/config.py (500-2500 µs pulse range)."""
    return {
        "channel": channel,
        "min_angle": lo,
        "max_angle": hi,
        "min_us": 500,
        "max_us": 2500,
        "actuation_range": 180,  # deg the servo turns from min_us to max_us
        "init_angle": init,
        "max_speed": max_speed,  # deg/s, 0 = jump instantly
        "enabled": enabled,
        "invert": invert,
    }


DEFAULTS: dict[str, Any] = {
    "wifi": {"ssid": "your-ssid", "password": "your-password", "hostname": "smabo-sim"},
    "improv": {"enabled": True, "name": ""},  # BLE Wi-Fi setup; the sim has no BLE
    # The server to connect to: smabo-app, or smabo_server run on a PC.
    "server": {
        "host": "localhost",
        "port": 9090,
    },
    "http": {"port": 80},
    "i2c": {"sda": 18, "scl": 5, "freq": 400000},
    "pca9685": {"address": 0x40, "freq": 50},
    "modes": {                   # those of the default model (sim.model)
        "servos": False,
        "dc_drive": False,
        "encoder_drive": True,
        "lidar": True,
    },
    "servos": {
        "behavior": "random",
        "joints": {
            "left_hand":   _servo(0, -90, 90, 0,   0),
            "right_hand":  _servo(1, -90, 90, 0,   0),
            "head_pan":    _servo(2, -90, 90, 0, 120),
            "head_tilt":   _servo(3, -10, 10, 0, 120),
            "arm_joint_1": _servo(4, -90, 90, 0,  90),
            "arm_joint_2": _servo(5, -90, 90, 0,  90),
            "arm_joint_3": _servo(6, -90, 90, 0,  90),
            "arm_joint_4": _servo(7, -90, 90, 0,  90),
        },
        "random_groups": [
            {"name": "neck", "joints": ["head_pan", "head_tilt"], "interval": [1.0, 5.0],
             "step": {"head_pan": [3.0, 30.0], "head_tilt": [2.0, 6.0]},
             "saccade_spread": 0.4, "drift": 0.04, "center_pull": 0.15,
             "main_sequence": [13.2, 1.27]},
        ],
        "joint_states_rate": 20.0,
    },
    # the arm's shape, as on the board (smabo-mcu/config.py)
    "arms": [{
        "name": "arm",
        "steps": [
            {"xyz": [0.010, 0.0, 0.105], "joint": "arm_joint_1", "axis": [0.0, 0.0, 1.0]},
            {"xyz": [0.0, 0.0, 0.0365], "joint": "arm_joint_2", "axis": [0.0, 1.0, 0.0]},
            {"xyz": [0.0, 0.0, 0.0515], "joint": "arm_joint_3", "axis": [0.0, 1.0, 0.0]},
            {"xyz": [0.0125, 0.0012, 0.06745]},
        ],
        "gripper_joint": "arm_joint_4",
        "gripper_open": 1.5707963, "gripper_closed": -1.5707963,
        "keep_out": [{"min": [-0.06, -0.08, 0.0], "max": [0.067, 0.08, 0.095]}],
    }],
    "dc": {
        "drive": "diff",           # how the base moves (smabo-mcu drive_diff.py); the simulator has only diff
        "pins": {"pwma": 32, "ain2": 33, "ain1": 25, "stby": 26,
                 "bin1": 27, "bin2": 14, "pwmb": 12},
        "pwm_freq": 1000,
        "max_linear": 0.30,
        "max_angular": 1.50,
        "max_lateral": 0.0,
        "min_turning_radius": 0.0,  # m, for a car-like base; 0: it turns on the spot
        "wheel_radius": 0.030,
        "wheel_separation": 0.130,
        "min_duty": 0.0,
        "trim": 0.0,               # straight-line trim (> 0: the robot drifts right)
        "start_duty": 0.0,         # board only (kick-start); not modelled
        "kick_ms": 150,
        "speed_control": True,     # encoder_drive: PI wheel speed control (smabo-mcu)
        "speed_kp": 2.0,
        "speed_ki": 15.0,
        "speed_i_max": 0.6,
        "brake": True,             # board only (short-brake on stop); not modelled
        "invert_left": False,
        "invert_right": False,
        "cmd_timeout": 0.5,
    },
    "encoder": {
        "left": {"a": 19, "b": 21},
        "right": {"a": 22, "b": 23},
        "cpr": 1440,
        "publish_rate": 20.0,
        "odom_frame": "odom",
        "base_frame": "base_link",
        "covariance": {"pose_xx": 0.001, "pose_yy": 0.001, "pose_aa": 0.001,
                       "twist_vv": 0.001, "twist_ww": 0.001},
    },
    "lidar": {
        "uart": 2, "rx": 4, "tx": 0, "baud": 230400,
        "frame_id": "laser",
        "bins": 360,
        "range_min": 0.05,
        "range_max": 12.0,
    },
    # distance sensors, as on the board (smabo-mcu/sensors.py): their place and
    # reach are simulated, "driver" is not loaded. "z" (m, base_link) is for the simulator.
    "sensors": {},
    # batteries, as on the board (smabo-mcu/batteries.py): not simulated
    "batteries": {},
    # ---- the browser view (http://localhost:<http.port>/view, MuJoCo) ---
    "view": {"width": 960, "height": 600, "fps": 15.0, "jpeg_quality": 80},
    # ---- the smartphone (smabo-app's part of the robot) -----------------
    "phone": {
        "enabled": True,                # face, IMU and camera of the phone in the holder
        "camera_side": "robot_left",    # end of the phone with the front camera (= device top)
        "screen": {"width": 512, "height": 256, "fps": 30.0},
        # The app's own settings live on the phone's REST /config (phone/settings.py,
        # port http_port), not on smabo-mcu's: these keys are what it maps to.
        "http_port": 8081,              # the phone's REST /config (smabo-app serves the same)
        "imu_enabled": True,
        "imu_rate": 100.0,              # Hz (visual-inertial odometry); at most sim.physics_rate
        # front camera; streamed over WebRTC like smabo-app (needs aiortc): to each
        # smabo-web that shows it, and to a program outside the phone (smabo-ros)
        # when send_video is on. send_results is kept for the app's settings.
        "camera": {"width": 640, "height": 480, "hfov_deg": 60.0, "fps": 20.0, "stream": True,
                   "front": True,      # only the front camera is simulated
                   "send_results": True, "send_video": True},
        # Odometry: the sim's firmware sends /odom itself, as smabo-mcu does (odom.py).
        # What of it the phone sends outside (the app's settings).
        "odometry": {"send_odom": True},
        # GPS (/gps/fix, sensor_msgs/NavSatFix) like smabo-app's geolocator stream.
        # World x = east, y = north (ROS ENU); origin is where world (0, 0) lies.
        "gps": {"enabled": True, "rate": 1.0,
                "origin": {"latitude": 35.681236, "longitude": 139.767125, "altitude": 40.0},
                "map_rotation_deg": 0.0,        # world frame rotated CCW from ENU
                "accuracy": 3.0},               # m: reported accuracy and noise size
        # /speech/say read aloud on the host (macOS say / espeak-ng), like flutter_tts
        "tts": {"enabled": True, "language": "en-US", "voice": "", "rate": 0},
        # what was said: typed text is sent as recognized (/speech_to_text, like
        # smabo-app's on-device recognition); the host microphone is recorded and
        # sent as audio (/speech/audio) for a program outside the phone
        "voice": {"enabled": True, "max_seconds": 10.0, "silence_ms": 1500, "silence_rms": 600.0,
                  "wake_word": "smabo", "stt_locale": "en_US",    # kept for the app's settings
                  "send_text": True, "send_audio": True},
        "speech": {"bubble": True, "ignore_repeated": True},      # /speech/say on the face
        "face": {"auto_hide": True, "auto_hide_seconds": 5},      # the app's UI; no effect here
    },
    # ---- simulator only -------------------------------------------------
    "sim": {
        "engine": "kinematic",         # kinematic | mujoco
        "model": "nav",                 # robot per roadmap step: phone | base | hand | neck | mobile |
                                        # encmobile | arm | nav (smabo_sim/models.py)
        "world": "",                    # path to a world YAML ("" = bundled room)
        "view_port": 8090,              # simulator-only pages (/view, /phone); the board has none
        "physics_rate": 100.0,          # Hz
        "motor_time_constant": 0.08,    # s, first-order lag of each wheel's speed
        "robot_radius": 0.09,           # m, footprint used for collisions
        "laser_offset": [0.0, 0.0],     # m, laser frame in base_link (URDF laser_joint)
        "lidar_rate": 10.0,             # Hz, LD06 spins at ~10 Hz
        "lidar_noise": 0.005,           # m, std of range noise
        "encoder_noise": 0.01,          # relative std of measured wheel speed
        "seed": None,                   # RNG seed (None = random)
        # mujoco engine
        "description": "",              # smabo_description folder for meshes ("" = auto-detect, "none" = simple shapes)
        "timestep": 0.002,              # s, physics step
        "servo_kp": 1.5,                # N·m/rad, servo position gain (torque capped at SG90 stall)
    },
}


def deep_merge(base: dict, override: dict) -> dict:
    """Recursively merge ``override`` onto ``base`` without mutating either."""
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


class Config:
    """In-memory config with dot-path access, optionally persisted to a file.

    Parameters
    ----------
    path : str, optional
        JSON file (smabo-mcu ``config.json`` format) merged over ``DEFAULTS``.
        When ``persist`` is true, changes made over REST are written back.
    persist : bool
        Write changes back to ``path`` (like smabo-mcu flash mirror).
    """

    def __init__(self, path: str | None = None, persist: bool = False,
                 overrides: dict | None = None) -> None:
        self.path = path
        self.persist = bool(path) and persist
        data = DEFAULTS
        if path and os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                data = deep_merge(data, json.load(f))
        self.data: dict[str, Any] = deep_merge(data, overrides or {})

    def get(self, dotted: str, default: Any = None) -> Any:
        """Read ``"a.b.c"``; returns ``default`` when any part is missing."""
        node: Any = self.data
        for part in dotted.split("."):
            if not isinstance(node, dict) or part not in node:
                return default
            node = node[part]
        return node

    def update(self, patch: dict) -> None:
        """Deep-merge a patch (same semantics as smabo-mcu ``Config.update``)."""
        self.data = deep_merge(self.data, patch)
        self.save()

    def save(self) -> None:
        if not self.persist or self.path is None:
            return
        tmp = f"{self.path}.tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2, ensure_ascii=False)
        os.replace(tmp, self.path)
