"""Simulated smartphone: smabo-app's part of the robot.

smabo-sim's ``SimRobot`` replaces smabo-esp32; ``SimPhone`` replaces smabo-app,
the phone in the robot's front holder. It connects to the server as its own
client, as smabo-app does to the server running inside it (here the server is
smabo_hub on a PC):

  * subscribes ``/robot_face/expression`` (std_msgs/String, an expression name), ``/robot_face/look_at``
    (geometry_msgs/PoseStamped) and ``/speech/say`` (std_msgs/String), and
    animates the face (``face.Face``) on the phone screen in the MuJoCo world;
  * publishes ``/app/imu/data`` (sensor_msgs/Imu, frame ``imu_link``) at
    ``phone.imu_rate`` with the app's own maths: raw device-axis accelerometer
    and gyroscope plus its complementary-filter orientation
    (``SensorService._publishImu``). With MuJoCo the samples are evenly
    timed and stamped with when they were measured, like a phone's sensor
    (``tick_imu``), for visual-inertial odometry in a program outside the phone;
  * publishes ``/app/gps/fix`` (sensor_msgs/NavSatFix, frame ``gps``) at
    ``phone.gps.rate``: the robot's world position turned into latitude /
    longitude around ``phone.gps.origin`` (world x = east, y = north), with
    noise of the reported ``accuracy`` (``RosMessages.navSatFix``);
  * answers ``/camera/snapshot`` with one JPEG of the same camera (the LLM's ``look``);
  * reads ``/speech/say`` aloud with the host's synthesizer (``tts.Speaker``);
  * sends what was said like the app: typed text as recognized speech on
    ``/app/speech_to_text`` (the app recognizes on the phone), the host
    microphone as audio on ``/app/speech/audio`` (``voice``) for a program
    outside the phone to transcribe;
  * streams what the phone's front camera sees (MuJoCo engine) over WebRTC,
    like the app: to every smabo-web that shows it (``webrtc.WebPreviews``),
    and to a program outside the phone while one is connected and
    ``sensors.camera.send_video`` is on (``webrtc.CameraStreamer``; smabo-ros's
    webrtc_camera_node turns it into ``/camera/image_raw``). The same camera
    is also viewable on smabo-sim's HTTP page.

Not simulated: the app's image processing (``/vision/*``) and its wake word.

The phone's axes follow the device convention: z out of the screen (forward),
y toward the end with the front camera (``phone.camera_side``).
"""

from __future__ import annotations

import asyncio
import base64
import io
import json
import logging
import math
import time
from typing import Callable

import numpy as np

from .. import __version__
from ..protocol import (APP_ADVERTISE, APP_PREFIX, APP_SUBSCRIBE, SERVER_PATH, hello_msg,
                        parse_goal, result_msg, server_info_warning)
from ..world import Pose2D
from . import voice
from .face import Face
from .tts import Speaker, synth_wav
from .webrtc import CameraStreamer, WebPreviews

log = logging.getLogger(__name__)

SIM_APP_CLIENT = "smabo-sim (app)"

SNAPSHOT_MAX_SIDE = 768     # px, the longer side (smabo-app's)
GRAVITY = 9.81
EARTH_RADIUS = 6378137.0     # m, WGS-84 equatorial (local flat-earth approximation)


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w), same as the app's ``quaternionFromEuler``."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def device_axes(camera_side: str) -> np.ndarray:
    """Rows = device x, y, z expressed in base_link (see ``mujoco_model.phone_axes``)."""
    y = np.array([0.0, 1.0, 0.0]) if camera_side != "robot_right" else np.array([0.0, -1.0, 0.0])
    z = np.array([1.0, 0.0, 0.0])
    return np.stack([np.cross(y, z), y, z])


class SimPhone:
    """Owns the face and the phone sensors; talks to the server through ``send``."""

    def __init__(self, cfg, engine, send: Callable[[str], None],
                 wall: Callable[[], float] = time.time) -> None:
        self.cfg = cfg
        self.engine = engine
        self.send = send
        self.wall = wall
        self.face = Face(int(cfg.get("phone.screen.width", 512)),
                         int(cfg.get("phone.screen.height", 256)), seed=cfg.get("sim.seed"))
        self._axes = device_axes(cfg.get("phone.camera_side", "robot_left"))
        self._rpy = [0.0, 0.0, 0.0]
        self._imu_elapsed = 0.0          # s since the last IMU sample (tick_imu, no MuJoCo)
        self._imu_buf: list[tuple[float, np.ndarray]] = []   # (wall time, 6 values) per MuJoCo step
        self._imu_next: float | None = None                   # end of the next IMU period (wall)
        self._prev_pose: Pose2D | None = None
        self._prev_v = 0.0
        self.last_screen: np.ndarray | None = None
        self._rng = np.random.default_rng(cfg.get("sim.seed"))
        self.speaker = Speaker(cfg)
        self.camera: CameraStreamer | None = None        # to the program outside
        self.previews: WebPreviews | None = None          # to each smabo-web
        self.ext_connected = False                        # /server/info "ext"
        self.config_url = ""                  # our REST /config, announced on /app/phone/config_url
        self.settings_json: Callable[[], dict] | None = None   # set by PhoneSettings' owner
        self._last_said = ""
        self._say_goal: str | None = None        # the /speech/say command being read aloud
        self._protocol_warning: str | None = None
        if getattr(engine, "has_phone", False):
            render = lambda: self.engine.render_phone_camera()    # noqa: E731 (engine changes with the model)
            fps = float(cfg.get("phone.camera.fps", 10.0))
            cam = CameraStreamer(render, self.publish, fps=fps)
            if cam.available:
                self.camera = cam
                self.previews = WebPreviews(render, self.publish, fps=fps,
                                            enabled=lambda: bool(self.cfg.get("phone.camera.stream", True)))
            else:
                log.warning("aiortc is not installed: the phone camera is not streamed "
                            "(pip install 'smabo-sim[webrtc]'); it is still on the /phone page")

    # ------------------------------------------------------------------ #
    # connection
    # ------------------------------------------------------------------ #
    def ws_path(self) -> str:
        return self.cfg.get("server.path") or SERVER_PATH

    def on_server_connect(self) -> None:
        self.ext_connected = False                # until /server/info says otherwise
        self.apply_camera_route()
        for topic, typ in APP_ADVERTISE:
            self._frame({"op": "advertise", "topic": topic, "type": typ})
        for topic, typ in APP_SUBSCRIBE:
            self._frame({"op": "subscribe", "topic": topic, "type": typ})
        self.publish_config_url()
        self.publish_settings()
        self.publish("/hello", hello_msg(SIM_APP_CLIENT, __version__))

    # ------------------------------------------------------------------ #
    # settings (REST /config on the phone, like smabo-app)
    # ------------------------------------------------------------------ #
    def publish_config_url(self, _dt: float = 0.0) -> None:
        """Tell smabo-web where the phone's REST /config is (on connect and every 5 s)."""
        if self.config_url:
            self.publish("/phone/config_url", {"data": self.config_url})

    def publish_settings(self) -> None:
        """The whole settings tree, after every change: open smabo-web pages refresh."""
        if self.settings_json is not None:
            self.publish("/phone/config", {"data": json.dumps(self.settings_json())})

    def apply_camera_route(self) -> None:
        """Like smabo-app: the camera goes outside only while a program outside
        is connected and ``sensors.camera.send_video`` is on; turning the camera
        off also ends the smabo-web previews (they ask again later)."""
        on = bool(self.cfg.get("phone.camera.stream", True))
        if self.previews is not None and not on:
            asyncio.ensure_future(self.previews.close())
        if self.camera is None:
            return
        want = on and self.ext_connected and bool(self.cfg.get("phone.camera.send_video", False))
        if want and self.camera.state == "idle":
            asyncio.ensure_future(self.camera.start())
        elif not want and self.camera.state != "idle":
            asyncio.ensure_future(self.camera.close())

    def publish(self, topic: str, msg: dict) -> None:
        """Publish as the app (``/app`` source prefix)."""
        self._frame({"op": "publish", "topic": APP_PREFIX + topic, "msg": msg})

    def _frame(self, obj: dict) -> None:
        self.send(json.dumps(obj))

    def on_message(self, text: str) -> None:
        try:
            data = json.loads(text)
        except ValueError:
            return
        if data.get("op") == "publish":
            self.handle(data.get("topic"), data.get("msg") or {})

    def handle(self, topic: str | None, msg: dict) -> None:
        if topic == "/server/info":
            warning = server_info_warning(msg, SIM_APP_CLIENT)
            if warning and warning != self._protocol_warning:
                log.warning(warning)
            self._protocol_warning = warning
            ext = msg.get("ext") is True
            if ext != self.ext_connected:
                self.ext_connected = ext
                self.apply_camera_route()
            return
        if topic in ("/speech/say", "/robot_face/expression", "/camera/snapshot"):
            goal = parse_goal(msg)                  # {"id", <args>}; anything else is not a command
            if goal is None:
                return
            gid, args = goal
            if topic == "/speech/say":
                self._say(str(args.get("text", "")), gid)
            elif topic == "/camera/snapshot":
                self._snapshot(gid)
            else:
                self._set_expression(str(args.get("name", "")), gid)
        elif topic == "/robot_face/look_at":
            pose = msg.get("pose", msg) or {}
            p = pose.get("position") or {}
            self.face.look_at(float(p.get("x", 1.0)), float(p.get("y", 0.0)), float(p.get("z", 0.0)))
        elif topic == "/webrtc/answer" and self.camera is not None:
            asyncio.ensure_future(self.camera.handle_answer(msg))
        elif topic == "/webrtc/preview" and self.previews is not None:
            asyncio.ensure_future(self.previews.handle_preview(msg))
        elif topic == "/webrtc/preview/answer" and self.previews is not None:
            asyncio.ensure_future(self.previews.handle_answer(msg))
        elif topic == "/webrtc/preview/ice_candidate" and self.previews is not None:
            asyncio.ensure_future(self.previews.handle_ice(msg))

    def _result(self, topic: str, gid: str, status: str, reason: str | None = None) -> None:
        self.publish(topic, result_msg(gid, status, reason))

    def _snapshot(self, gid: str) -> None:
        """``/camera/snapshot``: one JPEG of the phone's camera, like smabo-app."""
        topic = "/camera/snapshot/result"
        if not (getattr(self.engine, "has_phone", False) and self.cfg.get("phone.camera.stream", True)):
            self._result(topic, gid, "rejected", "camera_off")       # no camera without --engine mujoco
            return
        from PIL import Image
        img = Image.fromarray(self.engine.render_phone_camera())
        img.thumbnail((SNAPSHOT_MAX_SIDE, SNAPSHOT_MAX_SIDE))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=80)
        self.publish(topic, {
            "id": gid, "status": "succeeded", "mime": "image/jpeg",
            "data": base64.b64encode(buf.getvalue()).decode()})

    def _set_expression(self, name: str, gid: str) -> None:
        """``/robot_face/expression``, answered on ``/robot_face/expression/result``, like smabo-app."""
        res = (lambda *a: self._result("/robot_face/expression/result", gid, *a))
        if not name.strip():
            res("rejected", "empty")
        elif self.face.set_expression_by_name(name):
            self.publish_settings()
            res("succeeded")
        else:
            log.warning("unknown expression %r (ignored)", name)
            res("rejected", "unknown_name")

    def _say(self, text: str, gid: str) -> None:
        """``/speech/say``, answered on ``/speech/say/result``, like smabo-app's _sayWithResult."""
        res = (lambda g, *a: self._result("/speech/say/result", g, *a))
        if not text.strip():
            res(gid, "rejected", "empty")
            return
        # app: drop a repeat of the previous text (e.g. vision saying the same QR every frame)
        if self.cfg.get("phone.speech.ignore_repeated", True) and text == self._last_said:
            res(gid, "rejected", "repeated")
            return
        self._last_said = text
        if self.cfg.get("phone.speech.bubble", True):
            self.face.say(text)
        if not (self.speaker.enabled and self.speaker.available):
            res(gid, "rejected", "tts_off")         # app: TTS off (here also: no synthesizer)
            return
        previous, self._say_goal = self._say_goal, gid
        if previous:
            res(previous, "aborted", "preempted")
        if not self.speaker.speak(text):
            self._say_goal = None
            res(gid, "aborted", "stopped")
            return
        res(gid, "accepted")
        proc = self.speaker.process
        try:
            asyncio.get_running_loop()
        except RuntimeError:                        # no loop (tests): nothing waits for the end
            return
        asyncio.ensure_future(self._await_said(gid, proc))

    async def _await_said(self, gid: str, proc) -> None:
        """Report the goal's end when the synthesizer process exits."""
        while proc is not None and proc.poll() is None:
            await asyncio.sleep(0.05)
        if self._say_goal == gid:
            self._say_goal = None
            ok = proc is not None and proc.poll() == 0
            self._result("/speech/say/result", gid, "succeeded" if ok else "aborted", None if ok else "stopped")

    # ------------------------------------------------------------------ #
    # periodic work
    # ------------------------------------------------------------------ #
    def update_screen(self, dt: float) -> None:
        """Advance the face animation and push the frame to the phone screen."""
        self.face.tick(dt)
        img = self.face.render()
        self.last_screen = img
        if getattr(self.engine, "has_phone", False):
            self.engine.set_screen_image(img)

    def read_imu(self, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """Accelerometer / gyroscope in device axes (MuJoCo sensors, else 2D motion)."""
        if getattr(self.engine, "has_phone", False):
            return self.engine.phone_imu()
        p = self.engine.pose()
        if self._prev_pose is None or dt <= 0:
            self._prev_pose = p
            acc_r, gyro_r = np.array([0.0, 0.0, GRAVITY]), np.zeros(3)
        else:
            q = self._prev_pose
            dyaw = math.atan2(math.sin(p.yaw - q.yaw), math.cos(p.yaw - q.yaw))
            wz = dyaw / dt
            dx, dy = p.x - q.x, p.y - q.y
            v = (dx * math.cos(p.yaw) + dy * math.sin(p.yaw)) / dt
            ax, ay = (v - self._prev_v) / dt, v * wz            # tangential, centripetal
            self._prev_pose, self._prev_v = p, v
            acc_r, gyro_r = np.array([ax, ay, GRAVITY]), np.array([0.0, 0.0, wz])
        return self._axes @ acc_r, self._axes @ gyro_r

    def tick_imu(self, dt: float) -> None:
        """Called after every physics step: publish the IMU samples now due.

        With MuJoCo the samples are evenly timed like a real phone's sensor,
        whatever the asyncio loop's timing: the accelerometer / gyro of every
        MuJoCo step (``drain_phone_imu``) is averaged over each IMU period and
        stamped with the end of that period. Otherwise one sample per period.
        """
        period = 1.0 / max(float(self.cfg.get("phone.imu_rate", 100.0)), 1e-3)
        drain = getattr(self.engine, "drain_phone_imu", None)
        if not (getattr(self.engine, "has_phone", False) and drain):
            self._imu_elapsed += dt
            if self._imu_elapsed + 1e-4 >= period:
                elapsed, self._imu_elapsed = self._imu_elapsed, 0.0
                self.publish_imu(elapsed)
            return
        now, t_end = self.wall(), self.engine.sim_time
        buf = self._imu_buf
        buf.extend((now - (t_end - t), v) for t, v in drain())   # simulation time -> wall clock
        if not buf:
            return
        if self._imu_next is None or buf[-1][0] - self._imu_next > 1.0:   # start / resync after a stall
            self._imu_next = buf[0][0] + period
        while buf and buf[-1][0] >= self._imu_next - 1e-6:
            k = 0
            while k < len(buf) and buf[k][0] <= self._imu_next + 1e-6:
                k += 1
            if k:
                mean = np.mean([v for _, v in buf[:k]], axis=0)
                del buf[:k]
                self.publish_imu(period, mean[:3], mean[3:], stamp=self._imu_next)
            self._imu_next += period

    def publish_imu(self, dt: float, acc: np.ndarray | None = None, gyro: np.ndarray | None = None,
                    stamp: float | None = None) -> None:
        if dt <= 0 or dt > 1 or not self.cfg.get("phone.imu_enabled", True):
            return
        if acc is None or gyro is None:
            acc, gyro = self.read_imu(dt)
        r = self._rpy
        r[0] += gyro[0] * dt
        r[1] += gyro[1] * dt
        r[2] += gyro[2] * dt
        ax, ay, az = acc
        alpha = 0.98
        r[0] = alpha * r[0] + (1 - alpha) * math.atan2(ay, az)
        r[1] = alpha * r[1] + (1 - alpha) * math.atan2(-ax, math.hypot(ay, az))
        qx, qy, qz, qw = quaternion_from_euler(*r)
        t = self.wall() if stamp is None else stamp
        sec = int(t)
        zeros = [0.0] * 9
        self.publish("/imu/data", {
            "header": {"stamp": {"sec": sec, "nanosec": int((t - sec) * 1e9)}, "frame_id": "imu_link"},
            "orientation": {"x": qx, "y": qy, "z": qz, "w": qw},
            "orientation_covariance": zeros,
            "angular_velocity": {"x": float(gyro[0]), "y": float(gyro[1]), "z": float(gyro[2])},
            "angular_velocity_covariance": zeros,
            "linear_acceleration": {"x": float(ax), "y": float(ay), "z": float(az)},
            "linear_acceleration_covariance": zeros,
        })

    def gps_fix(self, noise: bool = True) -> tuple[float, float, float]:
        """(latitude, longitude, altitude) of the robot, like the phone's GPS."""
        p = self.engine.pose()
        rot = math.radians(float(self.cfg.get("phone.gps.map_rotation_deg", 0.0)))
        east = p.x * math.cos(rot) - p.y * math.sin(rot)
        north = p.x * math.sin(rot) + p.y * math.cos(rot)
        if noise:
            sigma = float(self.cfg.get("phone.gps.accuracy", 3.0)) / math.sqrt(2.0)
            east += self._rng.normal(0.0, sigma)
            north += self._rng.normal(0.0, sigma)
        lat0 = float(self.cfg.get("phone.gps.origin.latitude", 35.681236))
        lon0 = float(self.cfg.get("phone.gps.origin.longitude", 139.767125))
        alt0 = float(self.cfg.get("phone.gps.origin.altitude", 0.0))
        lat = lat0 + math.degrees(north / EARTH_RADIUS)
        lon = lon0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(lat0))))
        return lat, lon, alt0

    def publish_gps(self, _dt: float = 0.0) -> None:
        if not self.cfg.get("phone.gps.enabled", True):
            return
        lat, lon, alt = self.gps_fix()
        acc = float(self.cfg.get("phone.gps.accuracy", 3.0))
        cov = acc * acc
        t = self.wall()
        sec = int(t)
        self.publish("/gps/fix", {
            "header": {"stamp": {"sec": sec, "nanosec": int((t - sec) * 1e9)}, "frame_id": "gps"},
            "status": {"status": 0, "service": 1},          # STATUS_FIX, SERVICE_GPS
            "latitude": lat, "longitude": lon, "altitude": alt,
            "position_covariance": [cov, 0.0, 0.0, 0.0, cov, 0.0, 0.0, 0.0, cov],
            "position_covariance_type": 1,                  # APPROXIMATED
        })

    # ------------------------------------------------------------------ #
    # voice input (the app: wake word → recognize on the phone → /speech_to_text)
    # ------------------------------------------------------------------ #
    def recognized(self, text: str) -> None:
        """What the phone recognized after the wake word: ``text`` as is."""
        if not self.cfg.get("phone.voice.enabled", True):
            raise RuntimeError("voice input is disabled (phone.voice.enabled)")
        self.publish("/speech_to_text", {"text": text})
        log.info("voice: recognized %r", text)

    def send_utterance(self, wav: bytes) -> None:
        """Send one recorded utterance (WAV bytes) as audio, for a program
        outside the phone to transcribe (the app's "send audio outside")."""
        if not self.cfg.get("phone.voice.enabled", True):
            raise RuntimeError("voice input is disabled (phone.voice.enabled)")
        wav = voice.resample_wav(wav, voice.SAMPLE_RATE)      # 16 kHz mono, like the app
        self.publish("/speech/audio", voice.audio_msg(wav))
        log.info("voice: sent %.1f s of audio", (len(wav) - 44) / 2 / voice.SAMPLE_RATE)

    async def talk(self, text: str) -> None:
        """Say ``text`` to the robot as audio: synthesize it and send it like a
        recording (to exercise a transcriber outside the phone)."""
        wav = await asyncio.get_running_loop().run_in_executor(None, synth_wav, text, self.cfg)
        if wav is None:
            raise RuntimeError("no speech synthesizer (macOS 'say' or espeak-ng) to turn text into audio")
        self.send_utterance(wav)

    async def listen(self) -> bool:
        """Record one utterance from the host microphone and send it.

        Returns False when nothing was said. Needs ``sounddevice``.
        """
        if not voice.have_microphone():
            raise RuntimeError("microphone input needs sounddevice (pip install 'smabo-sim[voice]')")
        wav = await voice.record_utterance(
            max_seconds=float(self.cfg.get("phone.voice.max_seconds", 10.0)),
            silence_ms=int(self.cfg.get("phone.voice.silence_ms", voice.SILENCE_MS)),
            silence_rms=float(self.cfg.get("phone.voice.silence_rms", voice.SILENCE_RMS)))
        if wav is None:
            return False
        self.send_utterance(wav)
        return True
