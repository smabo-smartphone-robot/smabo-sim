"""The simulator's firmware ports against the real smabo-mcu code.

``smabo_sim.firmware`` and ``smabo_sim.config.DEFAULTS`` are copies of the
board's ``dc_motors.py`` and ``config.py`` (MicroPython modules that CPython
cannot import as they are). These tests load the board's files from a
smabo-mcu checkout next to this repository, with a fake ``machine`` module,
and check that the copies still behave the same. They are skipped when that
checkout is not there, unless SMABO_MCU_DIR names one (CI sets it): then a
missing checkout fails instead.
"""

from __future__ import annotations

import importlib.util
import os
import sys
import types
from pathlib import Path

import pytest

from smabo_sim.config import DEFAULTS, Config
from smabo_sim.firmware import DiffKinematics, DriveFirmware, trimmed

_GIVEN = os.environ.get("SMABO_MCU_DIR")
MCU = Path(_GIVEN) if _GIVEN else Path(__file__).resolve().parents[2] / "smabo-mcu"

if _GIVEN:
    assert (MCU / "dc_motors.py").exists(), f"SMABO_MCU_DIR={_GIVEN} has no dc_motors.py"
pytestmark = pytest.mark.skipif(not (MCU / "dc_motors.py").exists(),
                                reason="smabo-mcu is not checked out next to smabo-sim")


class _Pin:
    OUT = 1

    def __init__(self, num, mode=None, pull=None):
        self._value = 0

    def value(self, v=None):
        if v is None:
            return self._value
        self._value = v


class _PWM:
    def __init__(self, pin, freq=None, duty=0):
        self._duty = duty

    def duty(self, d=None):
        if d is None:
            return self._duty
        self._duty = d


def _load(name: str, make=lambda module: module):
    """Import one of the board's modules under a private name; ``make`` gets it.

    The board's modules import each other flat (``import drivers``)
    and load the drivers when they are first used, so its folder is importable
    meanwhile; what that brought in is forgotten.
    """
    fake = types.ModuleType("machine")
    fake.Pin, fake.PWM = _Pin, _PWM
    fake.I2C = fake.UART = object  # only imported by the drivers whose SETTINGS are read
    saved = sys.modules.get("machine")
    before = set(sys.modules)
    sys.modules["machine"] = fake
    sys.path.insert(0, str(MCU))
    try:
        spec = importlib.util.spec_from_file_location(f"mcu_{name}", MCU / f"{name}.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return make(module)
    finally:
        sys.path.remove(str(MCU))
        for other in set(sys.modules) - before - {"machine"}:
            if str(getattr(sys.modules[other], "__file__", "")).startswith(str(MCU)):
                del sys.modules[other]
        if saved is None:
            del sys.modules["machine"]
        else:
            sys.modules["machine"] = saved


def _signed_duty(motor) -> float:
    """What a board motor is driving, in [-1, 1] (+ forward, 0 coast or brake)."""
    hw = getattr(motor, "hw", motor)         # before the drivers were split: the motor itself
    sign = hw.in1.value() - hw.in2.value()
    return sign * hw.pwm.duty() / 1023.0


DC_KEYS = ("max_linear", "max_angular", "wheel_radius", "wheel_separation", "min_duty", "trim",
           "start_duty", "kick_ms", "brake", "speed_control", "speed_kp", "speed_ki",
           "speed_i_max", "cmd_timeout")


def test_dc_defaults_match_the_board():
    board = _load("config").DEFAULTS
    for key in DC_KEYS:
        assert DEFAULTS["dc"][key] == board["dc"][key], key
    for key in ("cpr", "publish_rate"):
        assert DEFAULTS["encoder"][key] == board["encoder"][key], key


def test_distance_sensor_messages_match_the_board():
    board = _load("sensors")
    spec = {"driver": "x", "max_range": 3.0, "fov_deg": 20, "radiation_type": 1}
    from smabo_sim.engines import create_engine
    from smabo_sim.robot import SimRobot
    from smabo_sim.world import World
    cfg = Config(overrides={"sensors": {"front": spec}})
    world = World.from_dict({"shapes": [{"type": "room", "x": 0, "y": 0, "w": 4, "h": 4}]})
    robot = SimRobot(cfg, create_engine("kinematic", world, cfg), lambda s: None, wall=lambda: 0.0)
    sent = []
    robot.publish = lambda topic, msg: sent.append((topic, msg))
    robot.publish_ranges()
    expected = board.range_msg("front", spec, 2.0, 0)
    assert sent[0][0] == "/range"
    assert sent[0][1].keys() == expected.keys()
    for key, value in expected.items():
        assert sent[0][1][key] == (pytest.approx(value, abs=1e-3) if isinstance(value, float) else value), key


def test_driver_settings_match_the_board():
    """The SETTINGS of the board's own drivers, and GET /config/schema for the same settings."""
    from smabo_sim import config_schema as sim
    classes = {"motor": "Motors", "servo": "Servos", "encoder": "Encoder", "lidar": "Lidar", "sensor": "Sensor"}
    for kind, names in sim.DRIVERS.items():
        for name, items in names.items():
            board = _load(f"{kind}_{name}", lambda m, k=kind: getattr(m, classes[k]).SETTINGS)
            assert list(board) == items, (kind, name)
    files = sorted(p.name for p in MCU.iterdir() if p.suffix == ".py")
    own = {"servos": {"joints": {"head_pan": {"driver": "example", "pin": 13}}},
           "sensors": {"front": {"driver": "example", "pin": 4}}, "lidar": {"driver": "gone"}}
    for overrides in ({}, own):
        cfg = Config(overrides=overrides)
        assert sim.schema(cfg) == _load("config_schema", lambda m, c=cfg: m.schema(c, files)), overrides


# (linear, angular) per step, and the measured wheel speeds (m/s) the encoders report
SCENARIOS = {
    "forward, wheels lagging": ([(0.1, 0.0)] * 20, (0.05, 0.05)),
    "spin in place": ([(0.0, 0.6)] * 20, (-0.02, 0.02)),
    "reverse every step": ([(0.1, 0.0), (-0.1, 0.0)] * 10, (0.0, 0.0)),
    "stop and start again": ([(0.1, 0.0)] * 5 + [(0.0, 0.0)] * 3 + [(0.1, 0.0)] * 5, (0.08, 0.12)),
    "wheels too fast": ([(0.05, 0.0)] * 20, (0.2, 0.2)),
}


@pytest.mark.parametrize("cmds,meas", SCENARIOS.values(), ids=SCENARIOS.keys())
@pytest.mark.parametrize("closed_loop", [True, False], ids=["encoder_drive", "dc_drive"])
def test_drive_matches_the_board(cmds, meas, closed_loop):
    cfg = Config(None)
    cfg.update({"dc": {"kick_ms": 0}})       # the simulator does not model the kick-start
    board = _load("dc_motors", lambda m: m.WheelDrive(cfg))
    sim = DriveFirmware(cfg)
    board.set_closed_loop(closed_loop)
    sim.set_closed_loop(closed_loop)
    dt = 0.05
    for k, (lin, ang) in enumerate(cmds):
        now = k * dt
        board.set_cmd_vel(lin, ang)
        sim.set_cmd_vel(lin, ang, now)
        board.update_speed(*meas, dt)
        sim.update_speed(*meas, dt)
        expected = (_signed_duty(board.left), _signed_duty(board.right))
        assert sim.duty(now) == pytest.approx(expected, abs=1.5 / 1023), f"step {k}"


@pytest.mark.parametrize("closed_loop", [True, False], ids=["encoder_drive", "dc_drive"])
def test_trim_matches_the_board(closed_loop):
    cfg = Config(None)
    cfg.update({"dc": {"kick_ms": 0, "trim": 0.04}})
    board = _load("dc_motors", lambda m: m.WheelDrive(cfg))
    sim = DriveFirmware(cfg)
    board.set_closed_loop(closed_loop)
    sim.set_closed_loop(closed_loop)
    board_trim = _load("wheel_publisher").trimmed
    for k in range(20):
        now = k * 0.05
        board.set_cmd_vel(0.1, 0.0)
        sim.set_cmd_vel(0.1, 0.0, now)
        board.update_speed(*board_trim(0.06, 0.06, 0.04), 0.05)
        sim.update_speed(*trimmed(0.06, 0.06, 0.04), 0.05)
        assert sim.duty(now) == pytest.approx((_signed_duty(board.left), _signed_duty(board.right)),
                                              abs=1.5 / 1023), f"step {k}"


def test_the_kinematics_match():
    """drive_diff.Kinematics and DiffKinematics: same wheels and body speed."""
    cfg = Config(None)
    board = _load("drive_diff", lambda m: m.Kinematics(cfg))
    sim = DiffKinematics(cfg)
    assert board.WHEELS == sim.WHEELS
    for vx, wz in ((0.2, 0.0), (0.0, 1.2), (-0.1, -0.7)):
        assert board.wheels(vx, wz) == pytest.approx(sim.wheels(vx, wz))
        w = sim.wheels(vx, wz)
        assert board.body(w) == pytest.approx(sim.body(w))
    assert board.full_speed() == pytest.approx(sim.full_speed())
    assert board.trim((0.1, 0.1), 0.02) == pytest.approx(sim.trim((0.1, 0.1), 0.02))
