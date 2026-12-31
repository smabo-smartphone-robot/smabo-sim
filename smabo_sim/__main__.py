"""smabo-sim command line.

    smabo-sim                         # connect to the server at ws://localhost:9090 (smabo_server on this PC)
    smabo-sim run --host 192.168.1.20 --config my-mcu-config.json
    smabo-sim --engine mujoco --viewer   # MuJoCo physics + 3D viewer (macOS: run with mjpython)
    smabo-sim --engine mujoco --model hand   # the robot at a roadmap step (see smabo_sim/models.py)
    smabo-sim export-map smabo_sim/worlds/room.yaml -o maps/sim_room
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import math
import sys

from aiohttp import web

from .config import Config
from .engines import create_engine
from . import __version__
from .http_api import build_app, build_phone_app, build_sim_app
from .link import ServerLink
from .models import MODELS, RobotModel, get_model
from .phone import SimPhone
from .phone.expressions import FaceRest
from .phone.settings import DEFAULT_PORT as PHONE_PORT, PhoneSettings
from .robot import SimRobot
from .world import World

log = logging.getLogger("smabo_sim")


async def _every(period, fn) -> None:
    """Call ``fn(dt)`` at a fixed rate, passing the measured interval.

    ``period`` may be a callable, read again after every call (a rate that
    can be changed while running, e.g. the phone's IMU rate)."""
    get = period if callable(period) else (lambda: period)
    loop = asyncio.get_running_loop()
    last = loop.time()
    nxt = last + get()
    while True:
        period = get()
        await asyncio.sleep(max(0.0, nxt - loop.time()))
        now = loop.time()
        fn(min(now - last, 0.1))
        last = now
        nxt += period
        if nxt < now:              # fell behind (e.g. laptop slept): resync
            nxt = now + period


async def _serve(app: web.Application, port: int) -> web.AppRunner:
    """Serve ``app`` on every address at ``port``; OSError if the port is taken."""
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    try:
        await web.TCPSite(runner, "0.0.0.0", port).start()
    except OSError:
        await runner.cleanup()
        raise
    return runner


async def _serve_or_exit(app: web.Application, port: int, what: str, option: str) -> web.AppRunner:
    try:
        return await _serve(app, port)
    except OSError as e:
        raise SystemExit(f"smabo-sim: can't open {what} {port}: {e} (use {option})") from e


async def _serve_rest(cfg: Config, robot: SimRobot, http_port_given: bool) -> tuple[web.AppRunner, int]:
    """Like the board: the REST config API alone on http.port (80), or 8080 when 80
    cannot be opened and no port was asked for."""
    port = int(cfg.get("http.port", 80))
    try:
        return await _serve(build_app(robot), port), port
    except OSError as e:
        if port != 80 or http_port_given:
            raise SystemExit(f"smabo-sim: can't open the REST port {port}: {e}") from e
        # Linux without root, or taken: the usual unprivileged stand-in
        log.warning("port 80 unavailable (%s); REST config API on 8080 instead", e.strerror or e)
    return await _serve_or_exit(build_app(robot), 8080, "the REST port 80 or", "--http-port"), 8080


async def _serve_phone(cfg: Config, phone: SimPhone) -> tuple[web.AppRunner, int]:
    """The phone's own REST /config (smabo-app serves the same on 8081)."""
    port = int(cfg.get("phone.http_port", PHONE_PORT))

    def changed(paths: set[str]) -> None:
        if paths & {"sensors.camera.enabled", "sensors.camera.send_video"}:
            phone.apply_camera_route()
        phone.publish_settings()           # (cfg.update already saved it with --save)

    settings = PhoneSettings(cfg, phone, port, on_change=changed, version=__version__)
    phone.settings_json = settings.to_json
    face_rest = FaceRest(cfg, phone.face, on_change=phone.publish_settings)
    runner = await _serve_or_exit(build_phone_app(settings, face_rest), port, "the phone's REST port", "--phone-port")
    return runner, port


def _status_line(robot: SimRobot, phone: SimPhone | None, connected: bool) -> str:
    """One line on the console every 2 s: the link, the pose, the duty, the phone."""
    p = robot.engine.pose()
    left, right = robot.drive.duty(robot.clock())
    face = ""
    if phone is not None:
        fs = phone.face.state
        face = (f" | face {phone.face.expression.name} gaze {fs.gaze[0]:+.2f},{fs.gaze[1]:+.2f}"
                f"{' (look_at)' if phone.face.following else ''}"
                f"{' says: ' + fs.bubble if fs.bubble else ''}")
        if phone.speaker.speaking:
            face += " (speaking)"
        if phone.camera is not None:
            face += f" | camera {phone.camera.state} ({phone.camera.frames_sent} frames)"
        if phone.previews is not None and phone.previews.count:
            face += f" | {phone.previews.count} smabo-web preview(s)"
    return ("%s | pose x=%+.2f y=%+.2f yaw=%+4.0f° | duty L=%+.2f R=%+.2f%s%s" % (
        "connected" if connected else "waiting for the server",
        p.x, p.y, math.degrees(p.yaw), left, right,
        " | BLOCKED by wall" if getattr(robot.engine, "blocked", False) else "", face))


def _rate(cfg: Config, key: str, default: float) -> float:
    """The period (s) for a rate setting (Hz)."""
    return 1.0 / max(cfg.get(key, default), 1e-3)


def _jobs(cfg: Config, robot: SimRobot, link: ServerLink,
          phone: SimPhone | None, phone_link: ServerLink | None) -> list:
    """The loops that run for as long as the simulator does."""
    def physics_step(dt: float) -> None:
        robot.physics_step(dt)
        if phone is not None:
            phone.tick_imu(dt)        # IMU samples follow the physics (see SimPhone.tick_imu)

    jobs = [
        link.run(),
        _every(1.0 / cfg.get("sim.physics_rate", 100.0), physics_step),
        _every(_rate(cfg, "encoder.publish_rate", 20.0), lambda _dt: robot.publish_wheels()),
        _every(_rate(cfg, "servos.joint_states_rate", 20.0), lambda _dt: robot.publish_joint_states()),
        _every(0.25, lambda _dt: robot.publish_servo_states()),
        _every(_rate(cfg, "sim.lidar_rate", 10.0), lambda _dt: robot.publish_scan()),
        _every(0.1, lambda _dt: robot.publish_ranges()),
        _every(2.0, lambda _dt: log.info("%s", _status_line(robot, phone, link.connected))),
    ]
    if phone is not None and phone_link is not None:
        jobs += [
            phone_link.run(),
            _every(_rate(cfg, "phone.screen.fps", 30.0), phone.update_screen),
            _every(_rate(cfg, "phone.gps.rate", 1.0), phone.publish_gps),
        ]
    return jobs


async def run(cfg: Config, world: World, viewer: bool = False, http_port_given: bool = False) -> None:
    engine = create_engine(cfg.get("sim.engine", "kinematic"), world, cfg)
    view = _open_viewer(engine) if viewer else None
    link: ServerLink | None = None

    def url() -> str:
        return f"ws://{cfg.get('server.host')}:{cfg.get('server.port')}"

    robot = SimRobot(cfg, engine, lambda text: link.send(text) if link else None)
    link = ServerLink(url, robot.on_message, robot.on_server_connect)

    # the phone (smabo-app's part) is a separate client of the server, as smabo-app
    # is a client of the server inside it (here the server is smabo_server on a PC)
    phone: SimPhone | None = None
    phone_link: ServerLink | None = None
    if cfg.get("phone.enabled", True):
        phone = SimPhone(cfg, engine, lambda text: phone_link.send(text) if phone_link else None)
        phone_link = ServerLink(url, phone.on_message, phone.on_server_connect)

    def switch_model(name: str) -> RobotModel:
        """Rebuild the robot as another roadmap model (from /view or POST /view/model)."""
        model = get_model(name)
        if view is not None:
            raise RuntimeError("the model cannot be switched while --viewer is open "
                               "(restart with --model, or use the browser view)")
        robot.apply_model(model)
        old = robot.engine
        new = create_engine(cfg.get("sim.engine", "kinematic"), world, cfg)
        robot.engine = new
        if phone is not None:
            phone.engine = new
        old.close()
        log.info("model: %s (%s)", model.name, model.label)
        return model

    def restart_links() -> None:
        link.restart()
        if phone_link is not None:
            phone_link.restart()

    robot.on_server_settings_changed = restart_links

    rest, port = await _serve_rest(cfg, robot, http_port_given)
    robot.http_port = port
    robot.say_hello()
    phone_rest: web.AppRunner | None = None
    if phone is not None:
        phone_rest, phone_port = await _serve_phone(cfg, phone)
        phone.http_port = phone_port
        phone.say_hello()
    # the simulator's own pages (/view, /phone) get a port of their own
    view_port = int(cfg.get("sim.view_port", 8090))
    sim_pages = await _serve_or_exit(build_sim_app(robot, phone, switch_model), view_port, "the view port", "--view-port")

    log.info("world '%s' (%d segments), engine '%s', model '%s'", world.name, len(world.segments),
             cfg.get("sim.engine"), get_model(cfg.get("sim.model")).name)
    log.info("REST config API (as on smabo-mcu) on http://localhost:%d", port)
    log.info("server: %s", url())
    if hasattr(robot.engine, "render_view"):
        log.info("3D view in the browser: http://localhost:%d/view", view_port)
    if phone is not None:
        log.info("phone (smabo-app part): screen + camera on http://localhost:%d/phone", view_port)
        log.info("phone settings REST API (as smabo-app) on http://localhost:%d/config", phone_port)

    jobs = _jobs(cfg, robot, link, phone, phone_link)
    if view is not None:
        jobs.append(_run_viewer(view, engine))
    tasks = [asyncio.ensure_future(j) for j in jobs]
    try:
        # the viewer task ends when its window is closed; anything else ending is an error
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for t in done:
            t.result()
    finally:
        for t in tasks:
            t.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        for runner in (rest, phone_rest, sim_pages):
            if runner is not None:
                await runner.cleanup()
        if view is not None:
            view.close()


class ViewerError(RuntimeError):
    pass


def _open_viewer(engine):
    """Open MuJoCo's passive viewer on the engine's model (MuJoCo engine only)."""
    if not hasattr(engine, "model"):
        raise ViewerError("--viewer needs the MuJoCo engine: add --engine mujoco")
    import mujoco
    import mujoco.viewer
    try:
        view = mujoco.viewer.launch_passive(engine.model, engine.data,
                                            show_left_ui=False, show_right_ui=False)
    except RuntimeError as e:
        if sys.platform == "darwin":
            raise ViewerError("on macOS the MuJoCo viewer must be started with mjpython:\n"
                              "  .venv/bin/mjpython -m smabo_sim --engine mujoco --viewer") from e
        raise
    engine.lock = view.lock
    with view.lock():
        view.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        view.cam.trackbodyid = engine.model.body("base_link").id
        view.cam.distance = 1.2
        view.cam.elevation = -30
        view.cam.azimuth = -140
    log.info("MuJoCo viewer open (double-click to select, ctrl+drag to push, Tab/Shift+Tab for panels)")
    return view


async def _run_viewer(view, engine, rate: float = 30.0) -> None:
    """Redraw at ``rate`` Hz with the latest lidar hits as dots; return when closed."""
    import mujoco
    import numpy as np

    eye = np.eye(3).ravel()
    size = np.array([0.012, 0.0, 0.0])
    rgba = np.array([1.0, 0.25, 0.2, 0.9], dtype=np.float32)
    shown = -1
    while view.is_running():
        version = getattr(engine, "screen_version", 0)
        if version != shown and getattr(engine, "has_phone", False):
            view.update_texture(engine.screen_tex)
            shown = version
        with view.lock():
            scn = view.user_scn
            pts = engine.last_scan_points
            n = min(len(pts), scn.maxgeom)
            for i in range(n):
                mujoco.mjv_initGeom(scn.geoms[i], mujoco.mjtGeom.mjGEOM_SPHERE, size, pts[i], eye, rgba)
            scn.ngeom = n
        view.sync()
        await asyncio.sleep(1.0 / rate)
    log.info("viewer closed")


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0].startswith("-"):
        argv.insert(0, "run")

    ap = argparse.ArgumentParser(prog="smabo-sim", description="Simulated smabo-mcu.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("run", help="run the simulated robot (default)")
    r.add_argument("--config", help="smabo-mcu-format config.json merged over the defaults")
    r.add_argument("--save", action="store_true", help="write REST config changes back to --config")
    r.add_argument("--world", help="world YAML (default: bundled room)")
    r.add_argument("--host", help="server host: smabo-app, or smabo_server on a PC (default: localhost)")
    r.add_argument("--port", type=int, help="server port (default: 9090)")
    r.add_argument("--http-port", type=int, help="REST config API port (default: 80 like smabo-mcu; 8080 if 80 can't be opened)")
    r.add_argument("--phone-port", type=int, help="the phone's settings REST API, as smabo-app (default: 8081)")
    r.add_argument("--view-port", type=int, help="simulator-only pages: /view, /phone (default: 8090)")
    r.add_argument("--engine", help="simulation engine: kinematic (default) or mujoco")
    r.add_argument("--model", help="robot for a roadmap step: " + " | ".join(MODELS)
                   + " (default: nav; switchable at /view)")
    r.add_argument("--viewer", action="store_true", help="open the MuJoCo 3D viewer (needs --engine mujoco)")
    r.add_argument("--no-phone", action="store_true",
                   help="do not simulate the phone (e.g. a real smabo-app is connected)")
    r.add_argument("--mute", action="store_true", help="do not read /speech/say aloud (phone.tts.enabled = false)")
    r.add_argument("--seed", type=int, help="random seed for sensor noise")
    r.add_argument("-v", "--verbose", action="store_true")

    e = sub.add_parser("export-map", help="write a Nav2 map (pgm + yaml) for a world")
    e.add_argument("world", help="world YAML")
    e.add_argument("-o", "--out", required=True, help="output path without extension, e.g. maps/sim_room")
    e.add_argument("--resolution", type=float, default=0.05)

    args = ap.parse_args(argv)

    if args.cmd == "export-map":
        pgm, yml = World.load(args.world).export_map(args.out, args.resolution)
        print(f"wrote {pgm}\nwrote {yml}")
        return 0

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s: %(message)s", datefmt="%H:%M:%S")
    overrides: dict = {"server": {}, "sim": {}, "http": {}, "phone": {}}
    if args.no_phone:
        overrides["phone"]["enabled"] = False
    if args.mute:
        overrides["phone"]["tts"] = {"enabled": False}
    if args.host:
        overrides["server"]["host"] = args.host
    if args.port:
        overrides["server"]["port"] = args.port
    if args.http_port:
        overrides["http"]["port"] = args.http_port
    if args.phone_port:
        overrides["phone"]["http_port"] = args.phone_port
    if args.view_port:
        overrides["sim"]["view_port"] = args.view_port
    if args.engine:
        overrides["sim"]["engine"] = args.engine
    if args.world:
        overrides["sim"]["world"] = args.world
    if args.seed is not None:
        overrides["sim"]["seed"] = args.seed

    cfg = Config(args.config, persist=args.save, overrides=overrides)
    if args.model:
        try:
            model = get_model(args.model)
        except ValueError as e:
            print(f"smabo-sim: {e}", file=sys.stderr)
            return 2
        cfg.update(model.config_patch(cfg.get("servos.joints") or {}))
    world = World.load(cfg.get("sim.world") or None)
    try:
        asyncio.run(run(cfg, world, viewer=args.viewer, http_port_given=bool(args.http_port)))
    except KeyboardInterrupt:
        pass
    except ViewerError as e:
        print(f"smabo-sim: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
