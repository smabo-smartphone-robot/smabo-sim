"""Simulated robot: smabo-mcu ``Robot`` orchestrator on top of an engine.

Mirrors ``smabo-mcu/robot.py``:

  * the same connection to the server (smabo-app, or smabo_server on a PC), with
    the same advertise / subscribe sets, and saying who and what it is
    (``/hello``, ``/joint_info`` …, ``/config``) on every connect,
  * the same inbound topics (``/cmd_vel``, ``/joint_trajectory``, ``/ping``,
    ``/emergency_stop``; ``/joint_command`` is taken and ignored: no velocity
    joints are simulated),
  * the same outbound topics,
  * the same mode gating (servos / dc_drive / encoder_drive / lidar),
  * the same ``servos.behavior = "random"`` motion (``random_motion``),
  * the same REST semantics (``config_json`` / ``set_config`` / ``set_mode``).

One deliberate difference: header stamps use the host's wall clock, which on
a simulator host is also ROS time. (smabo-mcu stamps with ``ticks_ms``, i.e.
milliseconds since boot.)
"""

from __future__ import annotations

import json
import math
import random
import time
import logging
from typing import Callable

import numpy as np

from . import __version__
from .config import Config
from .engines import Engine
from .firmware import DriveFirmware, ServoFirmware, trimmed
from .models import RobotModel
from .odom import Odometry, odom_msg
from .protocol import MCU_ADVERTISE, MCU_SUBSCRIBE, hello_msg, server_info_warning
from .random_motion import RandomMotion
from .robot_info import robot_info, wheel_joint


log = logging.getLogger(__name__)


def ros_stamp(t: float) -> dict:
    sec = int(t)
    return {"sec": sec, "nanosec": int((t - sec) * 1e9)}



# simulator-only keys: not on smabo-mcu's REST /config nor on the topic
SIM_ONLY_KEYS = ("phone", "sim", "view")


SIM_MCU_CLIENT = "smabo-mcu"
WIFI_PASSWORD_MASK = "****"   # GET /config never returns the Wi-Fi password


def fit_servo_limits(patch: dict, current: dict) -> dict:
    """As smabo-mcu/config_rules.py: each joint's range (min_angle / max_angle)
    is kept within what its servo turns (±actuation_range / 2)."""
    servos = patch.get("servos")
    if not isinstance(servos, dict):
        return patch
    joints = servos.get("joints")
    if not isinstance(joints, dict):
        return patch
    now = ((current or {}).get("servos") or {}).get("joints") or {}
    fitted = {}
    for name, jp in joints.items():
        if isinstance(jp, dict) and jp:
            prev = now.get(name)
            merged = {**(prev if isinstance(prev, dict) else {}), **jp}
            half = (merged.get("actuation_range") or 180) / 2.0
            jp = dict(jp)
            for key in ("min_angle", "max_angle"):
                v = merged.get(key)
                if isinstance(v, (int, float)) and not isinstance(v, bool) and abs(v) > half:
                    jp[key] = max(-half, min(half, v))
        fitted[name] = jp
    return {**patch, "servos": {**servos, "joints": fitted}}

class SimRobot:
    """Owns firmware + engine; produces outbound frames through ``send``.

    Parameters
    ----------
    cfg : Config
    engine : Engine
    send : callable(str)
        Sends one text frame to the server (dropped while disconnected).
    clock, wall : callable() -> float
        Monotonic clock for control, wall clock for header stamps. Injected
        for tests.
    """

    def __init__(self, cfg: Config, engine: Engine, send: Callable[[str], None],
                 clock: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time) -> None:
        self.cfg = cfg
        self.engine = engine
        self.send = send
        self.http_port: int | None = None    # the REST port actually opened (when not http.port)
        self.clock = clock
        self.wall = wall
        self.drive = DriveFirmware(cfg)
        self.servos = ServoFirmware(cfg.get("servos.joints") or {})
        self.stopped = False   # /emergency_stop: nothing moves until it is released
        self.random_motion = RandomMotion(cfg, random.Random(cfg.get("sim.seed")))
        self._last_wheel_pub = clock()
        self.odom = Odometry()      # where the wheels say it is (/odom), as smabo-mcu's
        self.wheel_angles = [0.0, 0.0]  # rad, left and right (/joint_states), as smabo-mcu's
        self.on_server_settings_changed: Callable[[], None] | None = None
        self._protocol_warning: str | None = None

    # ------------------------------------------------------------------ #
    # outbound helpers
    # ------------------------------------------------------------------ #
    def _frame(self, obj: dict) -> None:
        self.send(json.dumps(obj))

    def publish(self, topic: str, msg: dict) -> None:
        self._frame({"op": "publish", "topic": topic, "msg": msg})

    def notice(self, message: str) -> None:
        self._frame({"op": "notice", "message": message})

    def mode(self, name: str) -> bool:
        return bool(self.cfg.get(f"modes.{name}", False))

    def drive_enabled(self) -> bool:
        return self.mode("dc_drive") or self.mode("encoder_drive")

    # ------------------------------------------------------------------ #
    # connection lifecycle
    # ------------------------------------------------------------------ #
    def on_server_connect(self) -> None:
        for topic, typ in MCU_ADVERTISE:
            self._frame({"op": "advertise", "topic": topic, "type": typ})
        for topic, typ in MCU_SUBSCRIBE:
            self._frame({"op": "subscribe", "topic": topic, "type": typ})
        self.say_hello()
        self.sync_config_to_server()

    def say_hello(self) -> None:
        """Who we are, and where the REST config API is (again when its port changed)."""
        port = self.http_port or int(self.cfg.get("http.port", 80))
        self.publish("/hello", hello_msg(SIM_MCU_CLIENT, __version__, port))

    def sync_config_to_server(self) -> None:
        """Say what the robot is (robot_info.py, the board's), and publish the
        settings (minus wifi) on /config for smabo-web's settings screen."""
        snapshot = {k: v for k, v in self.config_json().items() if k != "wifi"}
        for topic, msg in robot_info(snapshot):
            self.publish(topic, msg)
        self.publish("/config", {"data": json.dumps(snapshot)})

    # ------------------------------------------------------------------ #
    # inbound
    # ------------------------------------------------------------------ #
    def on_message(self, text: str) -> None:
        try:
            data = json.loads(text)
        except ValueError:
            return
        if data.get("op") == "publish":
            self._on_publish(data.get("topic"), data.get("msg") or {})

    def _on_publish(self, topic: str | None, msg: dict) -> None:
        now = self.clock()
        if topic == "/emergency_stop":
            on = (msg or {}).get("data") is True
            if on != self.stopped:
                self.stopped = on
                if on:
                    self.drive.stop()
                    self.servos.hold()
                self.notice("emergency stop" if on else "emergency stop released")
        elif self.stopped and topic in ("/cmd_vel", "/joint_trajectory", "/joint_command"):
            return                                  # nothing moves until it is released
        elif topic == "/cmd_vel":
            if self.drive_enabled():
                lin = (msg.get("linear") or {}).get("x", 0.0)
                lat = (msg.get("linear") or {}).get("y", 0.0)
                ang = (msg.get("angular") or {}).get("z", 0.0)
                self.drive.set_closed_loop(self.mode("encoder_drive"))
                self.drive.set_cmd_vel(float(lin), float(ang), now, float(lat))
        elif topic == "/joint_trajectory":
            if self.mode("servos"):
                self.servos.load_trajectory(msg.get("joint_names") or [], msg.get("points") or [], now)
        elif topic == "/ping":
            self.publish("/pong", {"data": (msg or {}).get("data", "")})
        elif topic == "/server/info":
            warning = server_info_warning(msg, SIM_MCU_CLIENT)
            if warning and warning != self._protocol_warning:
                log.warning(warning)
                self.notice(warning)
            self._protocol_warning = warning

    # ------------------------------------------------------------------ #
    # periodic work (called by the runner)
    # ------------------------------------------------------------------ #
    def physics_step(self, dt: float) -> None:
        now = self.clock()
        if self.mode("servos"):
            if not self.stopped:
                self.random_motion.tick(now, self.servos)    # servos.behavior = "random"
            self.servos.tick(now, dt)
        self.engine.set_joint_targets(self.servos.state())
        self.drive.set_closed_loop(self.mode("encoder_drive"))
        if self.drive_enabled():
            self.engine.set_wheel_targets(*self.drive.wheel_targets(now))
        else:
            self.drive.stop()
            self.engine.set_wheel_targets(0.0, 0.0)
        self.engine.step(dt)

    def publish_wheels(self) -> None:
        now = self.clock()
        dt = now - self._last_wheel_pub
        self._last_wheel_pub = now
        d_l, d_r = self.engine.read_wheel_distance()
        if not self.mode("encoder_drive") or dt <= 0:
            return
        v_l, v_r = trimmed(d_l / dt, d_r / dt, self.cfg.get("dc.trim", 0.0))
        self.drive.update_speed(v_l, v_r, dt)               # firmware speed control
        # as smabo-mcu's wheel_publisher.py: /odom (integrated here), then the wheels' /joint_states
        vx, wz = (v_l + v_r) / 2.0, (v_r - v_l) / self.cfg.get("dc.wheel_separation")
        self.odom.integrate(vx, 0.0, wz, dt)
        self.publish("/odom", odom_msg(self.cfg.get("encoder") or {}, self.odom, vx, 0.0, wz,
                                       int(self.wall() * 1000)))
        r = self.cfg.get("dc.wheel_radius")
        turn = [v_l / r, v_r / r]
        self.wheel_angles = [a + w * dt for a, w in zip(self.wheel_angles, turn)]
        self.publish("/joint_states", {
            "header": {"stamp": ros_stamp(self.wall()), "frame_id": ""},
            "name": [wheel_joint("left"), wheel_joint("right")],
            "position": list(self.wheel_angles),
            "velocity": turn,
        })

    def publish_joint_states(self) -> None:
        if not self.mode("servos"):
            return
        state = self.servos.state()
        self.publish("/joint_states", {
            "header": {"stamp": ros_stamp(self.wall()), "frame_id": ""},
            "name": list(state.keys()),
            "position": list(state.values()),
            "velocity": [0.0] * len(state),
            "effort": [0.0] * len(state),
        })

    def publish_servo_states(self) -> None:
        """``Robot._servo_states_task``: an OK /diagnostics status ``<host>: random motion``
        with ``{key: joint, value: "random" | "paused <s>"}``, sent when it changes."""
        states = self.random_motion.states(self.clock(), self.servos) if self.mode("servos") else {}
        if states == getattr(self, "_servo_states", None):
            return
        self._servo_states = states
        host = self.cfg.get("wifi.hostname") or SIM_MCU_CLIENT
        self.publish("/diagnostics", {
            "header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""},
            "status": [{"level": 0, "name": "%s: random motion" % host, "message": "OK",
                        "hardware_id": host,
                        "values": [{"key": k, "value": v} for k, v in sorted(states.items())]}]})

    def publish_scan(self) -> None:
        if not self.mode("lidar"):
            return
        n = int(self.cfg.get("lidar.bins", 360)) or 360
        inc = 2.0 * math.pi / n
        rmin = self.cfg.get("lidar.range_min", 0.05)
        rmax = self.cfg.get("lidar.range_max", 12.0)
        ranges = self.engine.scan(np.arange(n) * inc, rmin, rmax)
        scan_time = 1.0 / max(self.cfg.get("sim.lidar_rate", 10.0), 1e-3)
        self.publish("/scan", {
            "header": {"stamp": ros_stamp(self.wall()), "frame_id": self.cfg.get("lidar.frame_id", "laser")},
            "angle_min": 0.0,
            "angle_max": inc * (n - 1),
            "angle_increment": inc,
            # the simulated lidar takes the whole turn at one instant: no per-ray
            # times (the board lists its rays in measuring order, time_increment apart)
            "time_increment": 0.0,
            "scan_time": scan_time,
            "range_min": rmin,
            "range_max": rmax,
            "ranges": [round(float(r), 4) if r > 0 else None for r in ranges],   # None: no return
            "intensities": [],
        })

    def _sensors(self) -> dict[str, dict]:
        """The distance sensors that are turned on (smabo-mcu/sensors.py)."""
        return {n: s for n, s in (self.cfg.get("sensors") or {}).items()
                if isinstance(s, dict) and s.get("driver") and s.get("enabled", True)}

    def publish_ranges(self) -> None:
        """What the distance sensors in the settings would see, on /range."""
        for name, spec in self._sensors().items():
            reach = float(spec.get("max_range", 2.0))
            yaw = math.radians(float(spec.get("yaw_deg", 0.0)))
            fov = math.radians(float(spec.get("fov_deg", 0.0)))
            angles = yaw + (np.linspace(-fov / 2, fov / 2, 15) if fov > 0 else np.zeros(1))
            r = self.engine.distance(float(spec.get("x", 0.0)), float(spec.get("y", 0.0)),
                                     float(spec.get("z", 0.05)), angles, reach)
            self.publish("/range", {
                "header": {"stamp": ros_stamp(self.wall()), "frame_id": name},
                "radiation_type": int(spec.get("radiation_type", 0)),
                "field_of_view": fov,
                "min_range": float(spec.get("min_range", 0.0)),
                "max_range": reach,
                "range": None if r is None else round(r, 4),   # None: nothing in reach
            })

    # ------------------------------------------------------------------ #
    # REST API (same contract as smabo-mcu/http_server.py → Robot)
    # ------------------------------------------------------------------ #
    def config_json(self) -> dict:
        """What smabo-mcu's REST /config holds: no simulator or phone keys
        (the phone's settings are on its own REST /config, phone/settings.py)."""
        data = {k: v for k, v in self.cfg.data.items() if k not in SIM_ONLY_KEYS}
        wifi = data.get("wifi")
        if isinstance(wifi, dict) and wifi.get("password"):
            data["wifi"] = {**wifi, "password": WIFI_PASSWORD_MASK}   # write-only, like the board
        return data

    def status_json(self) -> dict:
        """``GET /status`` like the board's: the simulated parts always answer."""
        on = self.mode("encoder_drive") or None
        return {"servo_driver": True, "lidar": self.mode("lidar") or None,
                "encoders": {"left": on, "right": on},
                "sensors": {n: True for n in self._sensors()}, "modes": self.cfg.get("modes") or {}}

    def set_config(self, patch: dict) -> None:
        patch = dict(patch or {})
        wifi = patch.get("wifi")
        if isinstance(wifi, dict) and wifi.get("password") == WIFI_PASSWORD_MASK:
            wifi = {k: v for k, v in wifi.items() if k != "password"}   # sent back unchanged
            if wifi:
                patch["wifi"] = wifi
            else:
                del patch["wifi"]
        patch = fit_servo_limits(patch, self.cfg.data)
        sim_only = [k for k in SIM_ONLY_KEYS if patch.pop(k, None) is not None]
        if sim_only:
            self.notice("smabo-sim: not smabo-mcu settings, ignored: " + ", ".join(sim_only)
                        + " (phone settings: the phone's REST /config)")
        if "servos" in patch:
            # keep servos where they are when their spec changes (firmware persists last_angle)
            current = {n: {"last_angle": a * 180.0 / math.pi} for n, a in self.servos.state().items()}
            self.cfg.update({"servos": {"joints": current}})
        self.cfg.update(patch)
        if "servos" in patch:
            self.servos = ServoFirmware(self.cfg.get("servos.joints") or {})
        hw = [k for k in ("i2c", "pca9685", "wifi") if k in patch]
        if hw:
            self.notice("smabo-sim: ignoring hardware settings (no effect in simulation): " + ", ".join(hw))
        if "server" in patch and self.on_server_settings_changed:
            self.on_server_settings_changed()
        self.sync_config_to_server()

    def apply_model(self, model: RobotModel) -> None:
        """Switch to a roadmap ``model``: its modes and servos (the caller swaps
        the engine). The server gets the new config, smabo-web a notice."""
        self.cfg.update(model.config_patch(self.cfg.get("servos.joints") or {}))
        self.servos = ServoFirmware(self.cfg.get("servos.joints") or {})
        self.drive.stop()
        self._last_wheel_pub = self.clock()
        self.odom = Odometry()      # another robot: start again from 0, as smabo-mcu's reboot
        self.wheel_angles = [0.0, 0.0]
        self.notice(f"smabo-sim: model → {model.name} ({model.label})")
        self.sync_config_to_server()

    def set_mode(self, partial: dict) -> None:
        modes = dict(self.cfg.get("modes") or {})
        modes.update(partial or {})
        if modes.get("encoder_drive") and modes.get("dc_drive"):
            modes["dc_drive"] = False      # firmware: encoder_drive wins
        self.cfg.update({"modes": modes})
        if not self.drive_enabled():
            self.drive.stop()
        self.sync_config_to_server()
