"""``GET /config/schema`` as smabo-mcu answers it (its config_schema.py).

The simulator loads no drivers, so the ``SETTINGS`` of smabo-mcu's own drivers
are copied here; tests/test_firmware_parity.py checks they are still the same.
A driver the simulator does not know tells nothing (``settings``: null).
"""

from __future__ import annotations

from typing import Any

_TB6612 = [{"key": "dc.pins.%s" % p, "type": "pin", "reboot": True}
           for p in ("stby", "ain1", "ain2", "pwma", "bin1", "bin2", "pwmb")] + [
    {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz", "help": "PWM frequency"}]

DRIVERS: dict[str, dict[str, list[dict[str, Any]]]] = {
    "motor": {
        "tb6612": _TB6612,
        "example": [
            {"key": "dc.left_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
            {"key": "dc.right_pins", "type": "pins", "help": "two GPIO numbers", "reboot": True},
            {"key": "dc.pwm_freq", "type": "int", "min": 100, "max": 40000, "unit": "Hz"},
        ],
    },
    "encoder": {
        "irq": [{"key": "encoder.%s.%s" % (side, ch), "type": "pin", "reboot": True}
                for side in ("left", "right") for ch in ("a", "b")],
        "example": [{"key": "encoder.%s.%s" % (side, p), "type": "pin", "reboot": True}
                    for side in ("left", "right") for p in ("pulse", "dir")],
    },
    "lidar": {
        "ld06": [
            {"key": "lidar.uart", "type": "int", "min": 0, "max": 2, "help": "UART number"},
            {"key": "lidar.rx", "type": "pin"},
            {"key": "lidar.tx", "type": "pin", "help": "-1: not used"},
            {"key": "lidar.baud", "type": "int", "min": 1200, "max": 2000000},
        ],
        "example": [],
    },
    "servo": {
        "pca9685": [
            {"key": "i2c.sda", "type": "pin", "reboot": True},
            {"key": "i2c.scl", "type": "pin", "reboot": True},
            {"key": "i2c.freq", "type": "int", "min": 10000, "max": 1000000, "unit": "Hz", "reboot": True},
            {"key": "pca9685.address", "type": "int", "min": 0, "max": 127, "help": "I2C address (64 = 0x40)",
             "reboot": True},
            {"key": "pca9685.freq", "type": "int", "min": 24, "max": 1526, "unit": "Hz", "reboot": True},
            {"key": "channel", "per": "joint", "type": "int", "min": 0, "max": 15},
            {"key": "min_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
            {"key": "max_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
            {"key": "actuation_range", "per": "joint", "type": "float", "min": 1, "max": 360, "unit": "°",
             "help": "How far the servo turns from min_us to max_us (default 180)"},
        ],
        "example": [
            {"key": "pin", "per": "joint", "type": "pin"},
            {"key": "min_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
            {"key": "max_us", "per": "joint", "type": "int", "min": 300, "max": 3000, "unit": "µs"},
            {"key": "actuation_range", "per": "joint", "type": "float", "min": 1, "max": 360, "unit": "°",
             "help": "How far the servo turns from min_us to max_us (default 180)"},
        ],
    },
    "sensor": {"example": [{"key": "pin", "type": "pin", "help": "the switch, to GND"}]},
}

_PARTS = (
    ("dc", "motor", "dc.driver", "tb6612"),
    ("encoder", "encoder", "encoder.driver", "irq"),
    ("lidar", "lidar", "lidar.driver", "ld06"),
    ("servos", "servo", "servos.driver", "pca9685"),
)


def _item(raw: dict, prefix: str = "") -> dict:
    item = {k: v for k, v in raw.items() if k != "per"}
    item["key"] = prefix + raw["key"]
    return item


def _part(part: str, kind: str, driver_key: str, name: str, prefix: str = "",
          joints: list[str] | None = None) -> dict:
    items = DRIVERS[kind].get(name)
    out: dict[str, Any] = {"part": part, "kind": kind, "driver_key": driver_key, "driver": name,
                           "drivers": sorted(DRIVERS[kind]), "settings": None}
    if items is None:
        return out
    settings = []
    for raw in items:
        if raw.get("per") == "joint":
            settings += [_item(raw, "servos.joints.%s." % j) for j in joints or ()]
        else:
            settings.append(_item(raw, prefix))
    out["settings"] = settings
    return out


def schema(cfg) -> dict:
    parts = []
    joints = cfg.get("servos.joints") or {}
    for part, kind, key, default in _PARTS:
        name = cfg.get(key) or default
        if part == "servos":
            mine = [j for j, s in joints.items() if not (isinstance(s, dict) and s.get("driver"))]
            parts.append(_part(part, kind, key, name, joints=mine))
            for j, s in joints.items():
                if isinstance(s, dict) and s.get("driver"):
                    parts.append(_part("servos.joints." + j, kind, "servos.joints.%s.driver" % j, s["driver"],
                                       joints=[j]))
        else:
            parts.append(_part(part, kind, key, name))
    for n, s in (cfg.get("sensors") or {}).items():
        if isinstance(s, dict) and s.get("driver"):
            prefix = "sensors.%s." % n
            parts.append(_part(prefix[:-1], "sensor", prefix + "driver", s["driver"], prefix=prefix))
    return {"version": 1, "parts": parts}
