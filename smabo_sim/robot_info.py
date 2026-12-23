"""What this robot is, in the words every robot uses, made from the settings.

The server and everything else that moves the robot or works out where it is
read these, not our settings (``config.py``), so they do not have to know how
those look. Units: m, rad, s.

    /joint_info         the joints and, when all of its joints are there, the arm
    /mobile_robot_info  how it drives, and what tells how far
    /sensor_info        where the distance sensors sit (not the ones that measure
                        other things: sensor drivers with ``UNITS``)

Pure functions (no hardware): they run on desktop Python too, and smabo-sim
has a copy of this file.
"""

from math import pi


def _rad(deg):
    return deg * pi / 180


def _map(v):
    return v if isinstance(v, dict) else {}


def _number(v):
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def _joint(name, s):
    """One servo; ``last_angle`` is where it was told to go last. A servo with
    ``"mode": "velocity"`` (a continuous-rotation one) turns round and round at
    the speed of ``/joint_command``: no limits, no position."""
    def rad(key, default=None):
        v = _number(s.get(key))
        return default if v is None else _rad(v)
    if s.get("mode") == "velocity":
        out = {"name": name, "type": "continuous", "command": "velocity",
               "enabled": s.get("enabled") is not False}
        speed = rad("max_speed")
        if speed:
            out["max_speed"] = speed
        return out
    out = {
        "name": name, "type": "revolute",
        "min": rad("min_angle", _rad(-90)), "max": rad("max_angle", _rad(90)),
        "enabled": s.get("enabled") is not False,
        "reads_position": s.get("reads_position") is True,
    }
    home, last, speed = rad("init_angle"), rad("last_angle"), rad("max_speed")
    if home is not None:
        out["has_home"], out["home"] = True, home
    if last is not None:
        out["has_last"], out["last"] = True, last
    if speed:                       # 0: as fast as it can
        out["max_speed"] = speed
    return out


def joint_info(cfg):
    """``/joint_info`` (smabo_interfaces/JointInfo)."""
    joints = _map(_map(cfg.get("servos")).get("joints"))
    out = {
        "enabled": _map(cfg.get("modes")).get("servos") is True,
        "joints": [_joint(n, s) for n, s in joints.items() if isinstance(s, dict)],
    }
    arms = []
    for a in cfg.get("arms") or ():
        needs = [s["joint"] for s in a.get("steps", ()) if s.get("joint")]
        if a.get("gripper_joint"):
            needs.append(a["gripper_joint"])
        if all(n in joints for n in needs):
            arms.append(a)
    if arms:
        out["arms"] = arms
    return out


def wheel_joint(wheel):
    """The joint of a wheel (a name in the drive's ``WHEELS``) in /joint_states and the URDF."""
    return wheel + "_wheel_joint"


def mobile_robot_info(cfg, lateral=False, wheels=("left", "right")):
    """``/mobile_robot_info`` (smabo_interfaces/MobileRobotInfo): measured when
    the wheels have encoders. ``lateral``: the drive (``drive_<name>.py``) moves
    sideways, so ``dc.max_lateral`` is told. ``wheels``: the drive's ``WHEELS``,
    told as ``wheel_joints`` when the encoders send them on /joint_states. What
    is not known is left out."""
    modes, dc, enc = _map(cfg.get("modes")), _map(cfg.get("dc")), _map(cfg.get("encoder"))
    encoders = modes.get("encoder_drive") is True
    out = {"enabled": encoders or modes.get("dc_drive") is True, "measured": encoders}
    if encoders and wheels:
        out["wheel_joints"] = [wheel_joint(w) for w in wheels]
    for k in ("max_linear", "max_angular", "wheel_separation", "wheel_radius"):
        v = _number(dc.get(k))
        if v is not None and v > 0:
            out[k] = v
    lat = _number(dc.get("max_lateral"))
    if lateral and lat is not None and lat > 0:
        out["max_lateral"] = lat
    turning = _number(dc.get("min_turning_radius"))
    if turning is not None and turning > 0:     # a car-like base: no turning on the spot
        out["min_turning_radius"] = turning
    for k in ("odom_frame", "base_frame"):
        if enc.get(k):
            out[k] = enc[k]
    if _map(enc.get("covariance")):
        out["covariance"] = enc["covariance"]
    body = _map(cfg.get("body"))    # how far the robot reaches; left out: smabo's size
    for k in ("front", "back", "left", "right"):
        v = _number(body.get(k))
        if v is not None:
            out[k] = v
    return out


def sensor_info(cfg, not_distance=()):
    """``/sensor_info`` (smabo_interfaces/SensorInfo): the lidar and the
    distance sensors that are turned on. ``not_distance``: the names of the
    sensors that measure something else (they send ``/sensor_values``)."""
    out, lidar = [], _map(cfg.get("lidar"))
    if _map(cfg.get("modes")).get("lidar") is True and lidar.get("frame_id"):
        out.append({"name": lidar["frame_id"], "x": lidar.get("x", 0.0), "y": lidar.get("y", 0.0),
                    "z": lidar.get("z", 0.0), "yaw": 0.0, "pitch": 0.0})
    for name, s in _map(cfg.get("sensors")).items():
        if (isinstance(s, dict) and s.get("driver") and s.get("enabled") is not False
                and name not in not_distance):
            out.append({"name": name, "x": s.get("x", 0.0), "y": s.get("y", 0.0), "z": s.get("z", 0.0),
                        "yaw": _rad(s.get("yaw_deg", 0.0)), "pitch": _rad(s.get("pitch_deg", 0.0))})
    return {"sensors": out}


def robot_info(cfg, lateral=False, not_distance=(), wheels=("left", "right")):
    """``[(topic, message)]``: all three. ``lateral`` and ``wheels``: as in
    mobile_robot_info; ``not_distance``: as in sensor_info."""
    return [("/joint_info", joint_info(cfg)),
            ("/mobile_robot_info", mobile_robot_info(cfg, lateral, wheels)),
            ("/sensor_info", sensor_info(cfg, not_distance))]
