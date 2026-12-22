"""Stream the simulated phone camera over WebRTC, like smabo-app.

smabo-app (``services/webrtc_service.dart``) is the camera peer itself and
sends its camera as a WebRTC video track; all signalling rides the server.
This module is the same sending peer, with the MuJoCo phone camera as the
video source:

  * to smabo-web (``WebPreviews``, one connection per browser tab, keyed by
    its ``peer`` id)::

        web → /webrtc/preview                {"enabled": true, "peer": ...}
        sim → /webrtc/preview/offer      {"type": "offer", "sdp": ..., "peer": ...}
        web → /webrtc/preview/answer         {"type": "answer", "sdp": ..., "peer": ...}
        web → /webrtc/preview/ice_candidate  {"candidate": ..., "peer": ...}

  * to a program outside the phone (``CameraStreamer``; smabo-ros's
    webrtc_camera_node turns it into ``/camera/image_raw``), only while one is
    connected and the video is chosen to be sent outside::

        sim → /webrtc/offer    {"type": "offer", "sdp": ...}
        ext → /webrtc/answer       {"type": "answer", "sdp": ...}

aiortc gathers ICE while setting the local description, so our candidates go
inside the offer SDP and nothing is trickled (smabo-app waits for gathering
too).

If the connection to the program outside drops (e.g. ICE consent expires), a
new offer follows after ``RETRY_DELAY``; an offer nobody answers is repeated
after ``ANSWER_TIMEOUT``.

aiortc is optional (``pip install 'smabo-sim[webrtc]'``); without it the camera
is still viewable over smabo-sim's HTTP page.
"""

from __future__ import annotations

import asyncio
import fractions
import logging
import time
from typing import Any, Callable

import numpy as np

log = logging.getLogger(__name__)

VIDEO_CLOCK = 90000
RETRY_DELAY = 1.0   # s before re-offering after the connection failed or closed
ANSWER_TIMEOUT = 10.0   # s to wait for an answer before offering again


def have_aiortc() -> bool:
    """aiortc (and PyAV) installed? Checked without importing them.

    They are imported only when the first stream starts: loading FFmpeg before
    the MuJoCo viewer has opened its window is avoided on purpose.
    """
    import importlib.util
    return all(importlib.util.find_spec(m) is not None for m in ("aiortc", "av"))


def _make_track(render: Callable[[], np.ndarray], fps: float):
    from aiortc import VideoStreamTrack
    from av import VideoFrame

    class SimCameraTrack(VideoStreamTrack):
        """A video track whose frames are rendered on demand at ``fps``."""

        kind = "video"

        def __init__(self) -> None:
            super().__init__()
            self._period = 1.0 / max(fps, 1.0)
            self._t0: float | None = None
            self._next = 0.0
            self.frames = 0

        async def recv(self):
            now = time.monotonic()
            if self._t0 is None:
                self._t0 = self._next = now
            wait = self._next - now
            if wait > 0:
                await asyncio.sleep(wait)
            self._next = max(self._next + self._period, time.monotonic())
            # pts = when the scene is captured (before rendering it), like a
            # phone camera's capture time: the receiver stamps images from it
            captured = time.monotonic()
            frame = VideoFrame.from_ndarray(render(), format="rgb24")
            frame.pts = int((captured - self._t0) * VIDEO_CLOCK)
            frame.time_base = fractions.Fraction(1, VIDEO_CLOCK)
            self.frames += 1
            return frame

    return SimCameraTrack()


class CameraStreamer:
    """One send-only peer connection to the program outside, re-offered when it drops.

    Parameters
    ----------
    render : callable() -> (H, W, 3) uint8 RGB
        Renders one camera frame (called on the asyncio thread).
    publish : callable(topic, msg)
        Publishes a rosbridge message as the app.
    fps : float
        Camera frame rate.
    """

    def __init__(self, render: Callable[[], np.ndarray], publish: Callable[[str, dict], None],
                 fps: float = 15.0) -> None:
        self._render = render
        self._publish = publish
        self._fps = fps
        self._pc: Any = None
        self._track: Any = None
        self._retry: asyncio.TimerHandle | None = None
        self.state = "idle"

    @property
    def available(self) -> bool:
        return have_aiortc()

    @property
    def frames_sent(self) -> int:
        return self._track.frames if self._track else 0

    async def start(self) -> None:
        """(Re)create the peer connection and send a fresh offer."""
        if not self.available:
            return
        from aiortc import RTCConfiguration, RTCPeerConnection

        await self.close()
        # like smabo-app: no STUN/TURN, the peer is on the local network. (With
        # aiortc's default Google STUN the pair can end up hair-pinning through
        # the router's public address, and ICE consent then expires.)
        pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        self._pc = pc
        self._track = _make_track(self._render, self._fps)
        pc.addTrack(self._track)

        @pc.on("connectionstatechange")
        async def _on_state() -> None:
            if pc is not self._pc:
                return
            self.state = pc.connectionState
            log.info("WebRTC camera: %s", pc.connectionState)
            if pc.connectionState in ("failed", "closed"):
                self._schedule_retry()

        offer = await pc.createOffer()
        await pc.setLocalDescription(offer)            # gathers ICE into the SDP
        self.state = "offered"
        self._publish("/webrtc/offer", {
            "type": pc.localDescription.type, "sdp": pc.localDescription.sdp})
        log.info("WebRTC camera: offer sent outside")

        def unanswered() -> None:
            if pc is self._pc and pc.signalingState == "have-local-offer":
                log.info("WebRTC camera: no answer, offering again")
                self._schedule_retry(0.0)

        asyncio.get_running_loop().call_later(ANSWER_TIMEOUT, unanswered)

    async def handle_answer(self, msg: dict) -> None:
        if self._pc is None or self._pc.signalingState != "have-local-offer":
            return
        from aiortc import RTCSessionDescription

        try:
            await self._pc.setRemoteDescription(RTCSessionDescription(msg["sdp"], msg["type"]))
            log.info("WebRTC camera: answer applied")
        except Exception as e:  # malformed answer: keep waiting / retry later
            log.warning("WebRTC camera: bad answer (%s)", e)

    def _schedule_retry(self, delay: float = RETRY_DELAY) -> None:
        if self._retry is not None:
            return
        loop = asyncio.get_running_loop()

        def fire() -> None:
            self._retry = None
            asyncio.ensure_future(self.start())

        self._retry = loop.call_later(delay, fire)

    async def close(self) -> None:
        if self._retry is not None:
            self._retry.cancel()
            self._retry = None
        pc, self._pc = self._pc, None
        if pc is not None:
            await pc.close()
        self.state = "idle"



class WebPreviews:
    """The camera to each smabo-web that shows it, one peer connection per ``peer`` id.

    Parameters
    ----------
    render, publish, fps :
        As for ``CameraStreamer``.
    enabled : callable() -> bool
        Whether the camera is on (the "camera" switch). Off: requests are
        ignored, like smabo-app with its camera closed (smabo-web asks again).
    """

    def __init__(self, render: Callable[[], np.ndarray], publish: Callable[[str, dict], None],
                 fps: float = 15.0, enabled: Callable[[], bool] = lambda: True) -> None:
        self._render = render
        self._publish = publish
        self._fps = fps
        self._enabled = enabled
        self._pcs: dict[str, Any] = {}

    @property
    def available(self) -> bool:
        return have_aiortc()

    @property
    def count(self) -> int:
        return len(self._pcs)

    async def handle_preview(self, msg: dict) -> None:
        peer = msg.get("peer")
        if not isinstance(peer, str):
            return
        old = self._pcs.pop(peer, None)
        if old is not None:
            await old.close()
        if msg.get("enabled") is not True or not self.available or not self._enabled():
            return
        from aiortc import RTCConfiguration, RTCPeerConnection

        pc: Any = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        self._pcs[peer] = pc
        pc.addTrack(_make_track(self._render, self._fps))

        @pc.on("connectionstatechange")
        async def _on_state() -> None:
            if pc.connectionState in ("failed", "closed") and peer in self._pcs and self._pcs[peer] is pc:
                del self._pcs[peer]
                await pc.close()

        offer = await pc.createOffer()
        await pc.setLocalDescription(offer)            # gathers ICE into the SDP
        if peer not in self._pcs or self._pcs[peer] is not pc:
            return                                     # superseded meanwhile
        self._publish("/webrtc/preview/offer", {
            "type": pc.localDescription.type, "sdp": pc.localDescription.sdp, "peer": peer})
        log.info("WebRTC camera: offer sent to smabo-web (%s)", peer)

    async def handle_answer(self, msg: dict) -> None:
        pc = self._pcs.get(str(msg.get("peer")))
        if pc is None or pc.signalingState != "have-local-offer":
            return
        from aiortc import RTCSessionDescription

        try:
            await pc.setRemoteDescription(RTCSessionDescription(msg["sdp"], msg["type"]))
        except Exception as e:
            log.warning("WebRTC camera: bad answer from smabo-web (%s)", e)

    async def handle_ice(self, msg: dict) -> None:
        pc = self._pcs.get(str(msg.get("peer")))
        cand = msg.get("candidate")
        if pc is None or not isinstance(cand, str) or not cand.strip():
            return
        from aiortc.sdp import candidate_from_sdp

        try:
            c = candidate_from_sdp(cand.split(":", 1)[1] if cand.startswith("candidate:") else cand)
            c.sdpMid = msg.get("sdp_mid")
            c.sdpMLineIndex = msg.get("sdp_mline_index")
            await pc.addIceCandidate(c)
        except Exception as e:
            log.debug("WebRTC camera: ICE candidate from smabo-web ignored (%s)", e)

    async def close(self) -> None:
        pcs, self._pcs = list(self._pcs.values()), {}
        for pc in pcs:
            await pc.close()
