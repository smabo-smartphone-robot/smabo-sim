"""Lifelike random servo motion, ported from ``smabo-mcu/random_motion.py``.

With ``servos.behavior = "random"``, the joints listed in each of
``servos.random_groups`` fire together on that group's own timer:

    {"name": "head", "joints": ["head_pan"], "interval": [1.0, 3.0],
     # optional tuning, same defaults as the firmware:
     "saccade_prob": 0.18, "drift": 0.07, "center_pull": 0.12,
     "drift_speed": 0.4, "long_pause_prob": 0.22}

Most fires are a slow, small drift pulled back toward the joint's rest angle;
now and then a quicker, larger "saccade". Hold times are usually short with
the odd long settle. The maths is the firmware's, step for step.

The firmware runs one asyncio task per group; here ``tick(now, servos)`` is
called every physics step and fires each group when its time comes, which
keeps it deterministic (seeded) and follows config changes (behaviour,
groups, joints, tuning) on the next fire without restarting anything.
"""

from __future__ import annotations

import math
import random


class RandomMotion:
    """Per-group random motion driving a ``firmware.ServoFirmware``."""

    def __init__(self, cfg, rng: random.Random | None = None) -> None:
        self.cfg = cfg
        self.rng = rng or random.Random()
        self._pos: dict[str, float] = {}     # joint -> last random target (random walk)
        self._next: dict[str, float] = {}    # group -> time of its next fire

    @property
    def active(self) -> bool:
        return self.cfg.get("servos.behavior", "manual") == "random"

    def tick(self, now: float, servos) -> None:
        if not self.active:
            self._next.clear()               # resume fresh when switched back on
            return
        groups = [g for g in (self.cfg.get("servos.random_groups") or []) if isinstance(g, dict)]
        names = {g.get("name", "") for g in groups}
        for name in list(self._next):
            if name not in names:
                del self._next[name]
        for g in groups:
            name = g.get("name", "")
            if now >= self._next.setdefault(name, now):   # a new group fires at once
                self._now = now
                self._next[name] = now + self._fire(g, servos)

    def states(self, now: float, servos) -> dict[str, str]:
        """``RandomMotion.states``: joint -> ``"random"`` or ``"paused <s>"`` (s left, rounded up)."""
        out: dict[str, str] = {}
        if not self.active:
            return out
        left_of = getattr(servos, "command_left", None)
        for g in self.cfg.get("servos.random_groups") or []:
            if not isinstance(g, dict):
                continue
            pause = _gp(g, "pause_on_command", 3.0)
            for jname in g.get("joints") or []:
                if jname not in servos.joints:
                    continue
                left = left_of(jname, pause, now) if left_of is not None else 0.0
                out[jname] = "paused %d" % math.ceil(left) if left > 0 else "random"
        return out

    # ------------------------------------------------------------------ #
    # one fire of one group (= one iteration of the firmware's run_group)
    # ------------------------------------------------------------------ #
    def _fire(self, g: dict, servos) -> float:
        """Move every joint of ``g`` and return how long to hold (s)."""
        rnd = self.rng
        saccade_prob = _gp(g, "saccade_prob", 0.18)
        drift_frac = _gp(g, "drift", 0.07)
        center_pull = _gp(g, "center_pull", 0.12)
        drift_speed = _gp(g, "drift_speed", 0.4)
        long_prob = _gp(g, "long_pause_prob", 0.22)
        spread = _gp(g, "saccade_spread", 0.76)
        pause = _gp(g, "pause_on_command", 3.0)

        saccade = rnd.random() < saccade_prob
        for jname in g.get("joints") or []:
            spec = servos.joints.get(jname)
            if spec is None:
                continue
            commanded = getattr(servos, "commanded_within", None)
            if commanded is not None and commanded(jname, pause, getattr(self, "_now", 0.0)):
                # left to the commands (vision, the Servo tab); resume from there
                cur_now = getattr(servos, "_current", {}).get(jname)
                if cur_now is not None:
                    self._pos[jname] = cur_now
                continue
            lo, hi = spec["min_angle"], spec["max_angle"]
            span = hi - lo
            if span <= 0:
                continue
            center = _center(spec)
            cur = self._pos.get(jname, center)
            base = spec.get("max_speed", 0)
            if base <= 0:
                base = 120.0                  # smooth default when configured "instant"
            if saccade:
                half = span * spread / 2.0
                target = rnd.uniform(center - half, center + half)
                speed = base
            else:
                target = (cur + self._gauss(span * drift_frac)
                          + center_pull * (center - cur)
                          + rnd.uniform(-1.0, 1.0) * span * 0.01)
                speed = base * drift_speed * rnd.uniform(0.7, 1.0)
            step = g.get("step")
            if isinstance(step, dict):            # per joint
                step = step.get(jname)
            target = limit_step(cur, target, lo, hi, step, rnd)
            self._pos[jname] = target
            duration = move_time(abs(target - cur), g.get("main_sequence"), base, 1.0 if saccade else drift_speed)
            if duration is None:
                servos.set_angle_deg(jname, target, speed=speed)
            else:
                servos.set_angle_deg(jname, target, duration=duration)

        lo_t, hi_t = g.get("interval") or [1.0, 3.0]
        t = rnd.uniform(float(lo_t), float(hi_t))
        if saccade:
            t *= 0.6
        elif rnd.random() < long_prob:
            t *= rnd.uniform(1.8, 3.5)
        return max(t, 0.05)

    def _gauss(self, sigma: float) -> float:
        """~N(0, sigma) as the firmware computes it (12 uniforms − 6)."""
        return (sum(self.rng.random() for _ in range(12)) - 6.0) * sigma


def _gp(g: dict, key: str, default: float) -> float:
    try:
        return float(g.get(key, default))
    except (TypeError, ValueError):
        return default


def _center(spec: dict) -> float:
    """Rest angle: ``init_angle`` if within limits, else the midpoint."""
    lo, hi = spec["min_angle"], spec["max_angle"]
    c = spec.get("init_angle", 0)
    if c < lo or c > hi:
        c = (lo + hi) / 2.0
    return c


def limit_step(cur: float, target: float, lo: float, hi: float, step=None, rnd=random) -> float:
    """smabo-mcu ``random_motion.limit_step``: within lo … hi and, with ``step``
    ([min, max] degrees for one move), moved by at least min and at most max."""
    if isinstance(step, (list, tuple)) and len(step) == 2:
        bounds: tuple[float, float] | None
        try:
            bounds = abs(float(step[0])), abs(float(step[1]))
        except (TypeError, ValueError):
            bounds = None
        if bounds is not None and bounds[0] <= bounds[1]:
            s_lo, s_hi = bounds
            d = target - cur
            sign = 1.0 if d > 0 or (d == 0 and rnd.random() < 0.5) else -1.0
            size = min(max(abs(d), s_lo), s_hi)
            if not lo <= cur + sign * size <= hi and lo <= cur - sign * size <= hi:
                sign = -sign
            target = cur + sign * size
    return min(max(target, lo), hi)


def move_time(amplitude: float, main_sequence, max_speed: float, slower: float = 1.0) -> float | None:
    """smabo-mcu ``random_motion.move_time``: seconds for one smooth move, or
    None (no ``main_sequence``: a constant speed)."""
    if not (isinstance(main_sequence, (list, tuple)) and len(main_sequence) == 2):
        return None
    try:
        a, b = float(main_sequence[0]), float(main_sequence[1])
    except (TypeError, ValueError):
        return None
    peak = (a + b * amplitude) * slower
    if max_speed > 0:
        peak = min(peak, max_speed)
    if peak <= 0 or amplitude <= 0:
        return 0.02
    return 1.875 * amplitude / peak
