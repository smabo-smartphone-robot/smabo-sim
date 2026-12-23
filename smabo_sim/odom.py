"""Odometry → /odom: the body speed integrated into where the robot is.

Every base sends its own ``/odom`` (wheel_publisher.py): a left and a right
wheel from the wheel separation, any other base (``dc.drive``) from its
kinematics' ``body()``. Done here, next to the encoders, as ROS 2's
diff_drive_controller does, so the pose stays right over a Wi-Fi reconnect.

Pure (no hardware). A copy of smabo-mcu's odom.py (tests/test_odom.py checks
they are the same).
"""

from math import atan2, cos, sin

_BIG = 1e6   # variance of what is not measured (z, roll, pitch)


class Odometry:
    """Where the robot is, from its body speed."""

    def __init__(self):
        self.x = self.y = self.theta = 0.0

    def integrate(self, vx, vy, wz, dt):
        """One step (m/s, rad/s, s): midpoint, as the server's. False if ``dt`` <= 0."""
        if dt <= 0:
            return False
        mid = self.theta + wz * dt / 2.0
        self.x += (vx * cos(mid) - vy * sin(mid)) * dt
        self.y += (vx * sin(mid) + vy * cos(mid)) * dt
        self.theta = atan2(sin(self.theta + wz * dt), cos(self.theta + wz * dt))
        return True


def _cov(cov, a, b, c):
    out = [0.0] * 36
    out[0], out[7], out[35] = a, b, c
    out[14] = out[21] = out[28] = _BIG
    return out


def odom_msg(enc, odo, vx, vy, wz, now_ms, lateral=False):
    """nav_msgs/Odometry; ``enc`` is the ``encoder`` settings (frames, covariance).
    Without ``lateral`` (a base that does not move sideways) the sideways speed
    is not measured, as the server and smabo-ros say (odometry_cases.json)."""
    cov = enc.get("covariance") or {}
    lin = cov.get("twist_vv", 0.001)
    return {
        "header": {"stamp": {"sec": now_ms // 1000, "nanosec": (now_ms % 1000) * 1000000},
                   "frame_id": enc.get("odom_frame") or "odom"},
        "child_frame_id": enc.get("base_frame") or "base_link",
        "pose": {"pose": {"position": {"x": odo.x, "y": odo.y, "z": 0.0},
                          "orientation": {"x": 0.0, "y": 0.0, "z": sin(odo.theta / 2.0),
                                          "w": cos(odo.theta / 2.0)}},
                 "covariance": _cov(cov, cov.get("pose_xx", 0.001), cov.get("pose_yy", 0.001),
                                    cov.get("pose_aa", 0.001))},
        "twist": {"twist": {"linear": {"x": vx, "y": vy, "z": 0.0},
                            "angular": {"x": 0.0, "y": 0.0, "z": wz}},
                  "covariance": _cov(cov, lin, lin if lateral else _BIG, cov.get("twist_ww", 0.001))},
    }
