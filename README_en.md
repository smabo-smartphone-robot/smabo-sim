# smabo-sim

*English / [日本語](./README.md)*

<p align="center">
  <img src="docs/images/hero.gif" alt="smabo driving, moving its arm and talking in the simulator" width="880"><br>
  <b>Drive smabo, move its arm and make it talk, without the robot</b>
</p>

> **smabo** is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together like blocks without tools.
> This repository is the simulator that stands in for smabo-mcu, so you can try smabo without the hardware. Guides: [smabo-smartphone-robot.github.io/en](https://smabo-smartphone-robot.github.io/en/). Other repositories: [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot).

A simulator that is a drop-in replacement for smabo-mcu. It talks **the same protocol to the same peers** as smabo-mcu, so the server (smabo-app) and smabo-web work without any changes.

## What it looks like

| **Driving** | **LiDAR** |
|---|---|
| ![Driving](docs/images/drive.gif)<br/>DC motors and wheel friction are simulated (`mobile`, `encmobile`, `nav`) | ![LiDAR](docs/images/lidar.gif)<br/>Red dots are where the LD06's rays hit (`nav`) |
| **Robot arm** | **Neck** |
| ![Robot arm](docs/images/arm.gif)<br/>Position control within the SG90's torque limit (`arm`) | ![Neck](docs/images/neck.gif)<br/>The pan-tilt base's servos, `head_pan` and `head_tilt` (`neck`) |
| **Hands** | **Face and speech** |
| ![Hands](docs/images/hand.gif)<br/>The two hand servos, `left_hand` and `right_hand` (`hand`) | ![Face and speech](docs/images/face.gif)<br/>Expressions, blinks and speech bubbles on the phone's screen (every model) |
| **Front camera** | **Mapping (smabo-ros)** |
| ![Front camera](docs/images/camera.gif)<br/>The phone's front camera, with the image processing targets (every model) | ![Mapping (smabo-ros)](https://raw.githubusercontent.com/smabo-smartphone-robot/smabo-ros/main/docs/images/slam.gif)<br/>With smabo-ros connected you can also try SLAM, navigation and motion planning |

Recorded from `/view` and `/phone` with the MuJoCo engine (LiDAR and mapping are sped up).

## Where it fits

```mermaid
flowchart LR
  web["🖥️ smabo-web"]
  subgraph sim["smabo-sim（PC）"]
    fw["in place of smabo-mcu<br/>REST :80"]
    ph["in place of the phone (face, IMU, GPS, camera)<br/>REST :8081"]
    view["simulator views :8090<br/>/view・/phone"]
  end
  server["server :9090<br/>smabo-app, or smabo_server run on a PC"]
  fw <-->|"WebSocket<br/>↑ /odom・joint_states (servos, wheels)・scan・pong<br/>↓ /cmd_vel・/joint_trajectory・/ping"| server
  ph <-->|"WebSocket<br/>↑ /imu/data・gps/fix …<br/>↓ /robot_face/expression・/robot_face/look_at・/speech/say"| server
  web <-->|WebSocket| server
  web -->|"REST /config /mode"| fw
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class sim here
```

It runs on Ubuntu, Windows and macOS (Python 3.10 or later). ROS is not needed. It also reproduces the phone in the front holder (smabo-app): its face, IMU and camera (see "The phone" below).

## Usage

First run the server to connect to on the PC. It is the same server that runs inside smabo-app (`packages/smabo_server`), and it serves smabo-web too.

```bash
cd ../smabo-app/packages/smabo_server
dart run smabo_server --port 9090 --web ../../assets/web/smabo-web.zip
```

Then start the simulator.

```bash
python3 -m venv .venv
.venv/bin/pip install -e '.[dev]'          # Windows: .venv\Scripts\pip install -e ".[dev]"
.venv/bin/smabo-sim                        # connects to the server at ws://localhost:9090
```

Open `http://localhost:9090/` in a browser to get smabo-web. The simulator tells the port of smabo-mcu settings (REST) when it connects, so there is nothing to enter.

- To try the phone part with the real smabo-app, connect to the server in smabo-app instead of smabo_server (the iOS Simulator works too). Add `--no-phone` and give the phone's address with `--host` / `--port`.
- To try navigation or motion planning, connect smabo-ros to the server (`server_url:=ws://localhost:9090`, or `ws://host.docker.internal:9090` from Docker). Give it the same map as the simulator's world and you can navigate right away. Start smabo-ros with the robot configuration that has the drive base and an LD19, `SMABO_ROBOT=mobile` (`mount: dg01d_e`).

```bash
cd ../smabo-ros
SMABO_ROBOT=mobile SMABO_SERVER_URL=ws://host.docker.internal:9090 \
  SMABO_MAP=/opt/smabo_ws/src/smabo-ros/smabo_navigation/maps/sim_room.yaml docker compose up
```

If you start it without `SMABO_MAP`, pressing "Start Navigation" in the "Navigation" tab of smabo-ros's control screen gets you to the same state.

The ports are the same as on the real robot.

| Port | Contents | Real robot |
|---|---|---|
| 80 (`--http-port`) | Only the REST settings API (`GET/POST /config`, `POST /mode`, `GET /status`) | Same as smabo-mcu |
| 8081 (`--phone-port`) | The phone's settings REST API (`GET/POST /config`) | Same as smabo-app |
| 8090 (`--view-port`) | Simulator-only pages: the 3D view `/view`, the phone's screen and camera `/phone` | None |

If port 80 cannot be opened (not root on Linux, or another program uses it), 8080 is used instead. Either way the number is announced in `/hello`, so smabo-web needs no setting.

### MuJoCo (physics and 3D viewer)

```bash
.venv/bin/pip install -e '.[mujoco,webrtc]'
.venv/bin/mjpython -m smabo_sim --engine mujoco --viewer   # macOS (the viewer needs mjpython)
.venv/bin/smabo-sim --engine mujoco --viewer               # Ubuntu / Windows
```

- The robot is drawn with the meshes of `smabo_description` in smabo-ros (found automatically if it is checked out next to this repository; otherwise set `sim.description` or the environment variable `SMABO_DESCRIPTION`). Without them it is drawn with simple shapes.
- The wheels turn with the characteristics of a DC motor (maximum torque at standstill, top speed at full duty) and move the robot through friction with the floor. Pushing against a wall makes them spin in place while the encoders keep counting.
- The caster is a frictionless ball, and the arm uses position-controlled servos with the SG90's torque limit. The arm stops when it hits a shelf or the floor.
- The LiDAR casts 360 rays from the laser's position to the obstacles. The viewer shows the hit points as red dots.
- The `sensors` in smabo-mcu settings (distance sensors you add) are measured too, from their place, direction, `max_range` and `fov_deg`, and sent on `/range`. No driver file is needed (`driver` can be any name). `z` (m, default 0.05) sets the height.
- Closing the viewer also ends the simulator.

### Viewing in a browser (no window)

Start MuJoCo without `--viewer` and open `http://localhost:8090/view` in a browser (`http://localhost:8090/` is the same).

```bash
.venv/bin/python -m smabo_sim --engine mujoco      # no mjpython needed, even on macOS
```

- The frames MuJoCo renders off screen are streamed as MJPEG. It renders only while the page is open (several browsers share one render).
- Drag to rotate, Shift+drag or right-drag to pan, wheel to zoom. The buttons at the top switch the robot model (see "Models for each roadmap step" below). There are also "follow the robot", "top view", "reset view" and "LiDAR points" buttons. The view is shared by everyone with the page open.
- The robot's true position (in the simulator) is shown at the top left.
- From another PC or a phone, open `http://<IP of the simulator PC>:8090/view`.
- Resolution and frame rate are `view.width` / `view.height` (default 960×600) and `view.fps` (default 15); image quality is `view.jpeg_quality` (default 80).
- The `kinematic` engine has nothing to draw, and the page says so.

### Models for each roadmap step

You can choose the robot setup to match the step of the roadmap. Use `--model` at start, or after starting, the "Model" buttons on the `/view` page (or `POST /view/model {"name": "hand"}`).

```bash
.venv/bin/python -m smabo_sim --engine mujoco --model hand
```

![The eight models](docs/images/models.jpg)

| Model | Roadmap step | Setup | smabo-mcu modes |
|---|---|---|---|
| `phone` | (before the base) | The phone only (standing on a small stand) | none |
| `base` | app, web, face, phone sensors, audio processing, image processing, base parts, mcu | Base + phone (on the floor) | none |
| `hand` | Hand | Base + both hands (`left_hand` / `right_hand`) + breadboard | servos |
| `neck` | Head rotation | Base + breadboard on the pan-tilt stand (`head_pan` and `head_tilt`, MG996R) | servos |
| `mobile` | Mobile robot | TT motor drive base + breadboard, no encoders | dc_drive |
| `encmobile` | With encoders | Drive base + encoders | encoder_drive |
| `arm` | Robot arm, motion planning | Base + arm (`arm_joint_1` to `4`) | servos |
| `nav` (default) | Navigation, smabo-ros | Drive base + encoders + LiDAR | encoder_drive, lidar |

- The setups are the same combinations as the xacro arguments of smabo_description (`arm` / `hand` / `breadboard` / `mount`), with the same joint names and axes.
- Choosing a model sets `sim.model` and smabo-mcu's `modes` to match the setup and enables only the servos it has (the same settings you would make on the real robot at that step). A new config is sent to the server, and smabo-web shows a notice.
- Models without a drive base are fixed to the floor (head rotation: to its stand) and do not move on driving commands. Models without a LiDAR do not publish `/scan`.
- Switching puts the robot back at the start position, and the odometry the simulator sends (`/odom`) starts again from 0.
- You cannot switch while `--viewer` is open (restart with `--model`, or use `/view` in a browser).
- `GET /view/models` returns the list. The models are defined in `smabo_sim/models.py`.

### Image processing targets

The MuJoCo world has targets for the four image processing modes (aruco / qr / face / color), lined up 0.9 m in front of the start position. You can see them in the phone's front camera video (the `/phone` page, smabo-web's camera view).

| Target | Mode | What it is |
|---|---|---|
| `face` | face | A drawn face (detected by OpenCV's Haar cascade) |
| `aruco_0` | aruco | An ArUco marker (DICT_4X4_50, ID 0) |
| `qr` | qr | A QR code that reads "smabo" |
| `red_ball` | color (red) | A red ball |

- Image processing is done by smabo-app inside the phone; the simulator's phone does not reproduce it (smabo-web's Vision tab shows no detections).
- The "sway targets" button on `/view` moves the targets left and right.
- The targets are not obstacles (the LiDAR does not see them and the robot passes through them).
- Change their position and sway with `POST /view/targets/<name> {"x": 1.2, "y": 0, "sway": {"on": true, "amplitude": 0.2, "period": 6}}`. `GET /view/targets` lists them.
- In another world, write them under `targets:` with `image` (PNG) or `color` (a color name or `[r, g, b]`, `shape: sphere | box`) (see the notes in `smabo_sim/world.py`).
- The ArUco, QR and face images can be regenerated with `scripts/make_vision_targets.py` (needs OpenCV). The sim itself only reads the PNGs and does not need OpenCV.
- The targets appear only in MuJoCo (`kinematic` has no camera).

### The phone (the smabo-app part)

smabo-sim reproduces not only smabo-mcu but also the phone in the front holder (smabo-app). As smabo-app connects as a client to the server inside it, the simulated phone connects to the server on the PC (smabo_server) as a separate client.

| smabo-app | smabo-sim |
|---|---|
| Draws the face from `/robot_face/expression`, `/robot_face/look_at` and `/speech/say` | Receives the same topics and draws the face on the phone's screen in the MuJoCo world. Expressions are chosen by name (`/robot_face/expression` is a String, case-insensitive). It starts with the app's 8 templates; gaze tracking, blinking and speech bubbles use the same calculations as the app |
| Sends `/imu/data` at 100 Hz | Sends the same format with the same complementary filter. The values come from MuJoCo accelerometer and gyro sensors at the phone's position (in the device's frame) |
| Sends the camera video to smabo-web over WebRTC (`/webrtc/preview` → `/webrtc/preview/offer` → `/webrtc/preview/answer`). While a program outside is connected and "video" is set to be sent outside, it sends there too (`/webrtc/offer` → `/webrtc/answer`) | Sends the MuJoCo front camera's video with the same steps. smabo-ros's `webrtc_camera_node` turns it into `/camera/image_raw`. It can also be seen at `http://localhost:8090/phone` |
| Sends `/gps/fix` whenever the position changes | Sends the same format (`sensor_msgs/NavSatFix`, frame `gps`) every `phone.gps.rate` (default 1 Hz). With the world's x as east and y as north, the distance from `phone.gps.origin` (default: Tokyo Station) becomes latitude and longitude, plus noise of `phone.gps.accuracy` (default 3 m). `phone.gps.enabled: false` stops it |
| Reads `/speech/say` aloud with flutter_tts | Reads it aloud with the host's speech synthesis (`say` on macOS, `espeak-ng` on Linux). The language is `phone.tts.language` (default `ja-JP` → Kyoko); voice and speed are `phone.tts.voice` and `phone.tts.rate`. A new utterance stops the current one (same as the app). `--mute` or `phone.tts.enabled: false` leaves only the speech bubble |
| Serves its settings over REST (`GET/POST /config`, port 8081) telling the port in `/hello` and every change on `/phone/config` | Same API and shape (edit them in the Phone section of smabo-web's Config tab). IMU on/off and rate, camera on/off, whether video goes outside, whether text or audio goes outside, speech bubbles, ignoring repeated sentences, speech on/off and expressions take effect at once. Wake word, recognition language, auto-hiding the face and whether image processing results go outside are only stored |
| Expressions can be edited over REST (`/face/schema`, `/face/expressions`, `/face/preview.png`) | Same API and schema (`smabo_sim/phone/expressions.py`; a test checks it matches smabo-app's `test/face_schema.json`). It also draws size, rotation, eyelid tilt and highlights. The preview is a PNG rendered by the sim. Edited expressions go into `phone.face.expressions` and are saved with `--save` |
| After the wake word, recognizes speech on the phone and sends the text on `/speech_to_text`. When set to send audio outside, sends the recorded 16 kHz WAV on `/speech/audio` instead (a program outside transcribes it) | Text entered on the `/phone` page or with `POST /phone/speech {"text": "..."}` is sent as recognized text on `/speech_to_text`. A recording from the host's microphone with `{"listen": true}` (ends after 1.5 s of silence like the app; needs `pip install -e '.[voice]'`) and a WAV posted as `audio/wav` are sent on `/speech/audio`. Wake word detection is not reproduced |

- The phone's position follows the CAD: it sits sideways in the holder on the front of the body (an 11 mm slot), screen facing forward.
- The front camera is at the phone's top edge. Which side is set with `phone.camera_side` (`robot_left` (default) or `robot_right`). This also sets the IMU axes (z out of the screen, y toward the camera).
- The camera's field of view is `phone.camera.hfov_deg` (default 60°); the resolution is `phone.camera.width` and `phone.camera.height`.
- The face also works with `kinematic` (`/phone/screen.png`). The phone screen and front camera view are MuJoCo only.
- If you also connect a real smabo-app, add `--no-phone`.
- Sending camera video needs aiortc (`pip install -e '.[webrtc]'`). Without it nothing is sent, and the video is only shown on the `/phone` page. The frame rate sent is `phone.camera.fps` (default 10). `phone.camera.stream: false` (the "camera" setting) stops sending. Video goes to a program outside only with `phone.camera.send_video: true` (the "video" setting).
- For the video to a program outside: **when the connection drops**, it offers again after 1 s; when no answer comes for 10 s (for example while the receiver restarts), after 10 s. smabo-ros's docker-compose prefers Docker Desktop's direct VM↔Mac network (`SMABO_ICE_PREFER=192.168.64.0/24`).
- Expressions and images edited in smabo-app exist only on the phone, so the simulator uses the initial templates. Unknown numbers become 1 (Normal), as in the app.

### Main options

| Option | What it does |
|---|---|
| `--host` / `--port` | Where the server is: smabo-app, or smabo_server on a PC (default `localhost:9090`) |
| `--config my.json` | Overlays settings in the same format as smabo-mcu's `config.json`, so you can use your real robot's dimensions and servo settings |
| `--save` | Writes settings changed over REST back to the `--config` file (like smabo-mcu saving to flash) |
| `--world w.yaml` | The world (default: the bundled `smabo_sim/worlds/room.yaml`) |
| `--http-port` | Port of the REST API (default 80, same as smabo-mcu; 8080 if it cannot be opened) |
| `--view-port` | Port of the simulator-only pages (`/view`, `/phone`) (default 8090) |
| `--engine` | `kinematic` (default) or `mujoco` |
| `--model` | The robot setup (roadmap step, default `nav`). See "Models for each roadmap step" above |
| `--viewer` | Opens the MuJoCo 3D viewer (needs `--engine mujoco`). Not needed to view in a browser (`/view`) |
| `--no-phone` | Does not reproduce the phone (face, IMU, GPS, camera, speech) |
| `--mute` | Does not read `/speech/say` aloud (speech bubble only) |
| `--seed` | Random seed for sensor noise |

## Structure

| Layer | Files | Role |
|---|---|---|
| Firmware | `firmware.py`, `robot.py`, `robot_info.py`, `http_api.py`, `link.py` | A port of smabo-mcu's logic: converting cmd_vel to left/right duty (open loop in `dc_drive` with the `dc.min_duty` floor; in `encoder_drive`, PI speed control on the wheel speeds measured by the encoders; including the 0.5 s stop timeout), servo trajectory following and speed limits, random motion with `servos.behavior: "random"` (`random_motion.py`, moving each group in `servos.random_groups` with the same calculation as the real robot), enabling and disabling by mode, publish rates, the REST API (only smabo-mcu's endpoints), reconnecting. `/view` and `/phone` are `build_sim_app` on a separate port |
| Engine | `engines/` | What actually happens: wheel motion, encoders, LiDAR. Replaceable |
| Models | `models.py` | The setup for each roadmap step (which parts there are, smabo-mcu's modes, the enabled servos). The MJCF builder and the engines read it |
| View | `view.py` | The 3D view for browsers (`/view`). Streams MuJoCo's off-screen rendering as MJPEG; the view is controlled by dragging |
| World | `world.py`, `worlds/*.yaml`, `worlds/targets/*.png` | Outlines of walls and obstacles (used for LiDAR ray casting and for exporting the Nav2 map) and the image processing targets |

There are two engines: `kinematic` (kinematics, the default) and `mujoco` (physics). `kinematic` works like this:
- Wheel speeds approach their targets with a first-order lag (`sim.motor_time_constant`).
- When the base hits a wall, it does not move but the wheels keep turning. The encoders keep counting, so odom drifts as on the real robot.
- The LD06 casts 360 rays into the world and returns them with noise. Directions with no return are `null` (same as the LD06 driver).
- Servos go straight to the commanded angle (arm collisions are not handled).

`mujoco` is `engines/mujoco_model.py` (builds the MJCF with the same dimensions and joints as the URDF) and `engines/mujoco_engine.py`. Other engines can be added by implementing `Engine` in `engines/base.py` and registering it in `engines/__init__.py`.

### Differences from smabo-mcu (intentional)
- Header timestamps use the host's real time (smabo-mcu uses milliseconds since boot).
- Hardware settings (pins, I2C, Wi-Fi) are kept but have no effect. Changing them returns a notice.
- The default settings are changed so it works right away (server at `localhost`, encoder driving and LiDAR on). The settings use smabo-mcu's names, `server.*`. The HTTP port is 80 like smabo-mcu, but 8080 where 80 cannot be opened.
- The simulator-only pages (`/view`, `/phone`) are on a separate port (8090) from REST. The REST port has only smabo-mcu's endpoints.
- `/config` on port 80 contains only smabo-mcu's settings. The simulator's settings (`sim.*`, `view.*`) and the phone's settings (`phone.*`) are not shown, and if POSTed they are ignored with a notice. Change the phone's settings through the phone's REST API (8081).

## Worlds and maps

Walls, boxes and cylinders can also have a `height` (for MuJoCo; defaults: walls 0.5 m, boxes 0.4 m, cylinders 0.5 m).

```yaml
name: room
start: {x: 0.0, y: 0.0, yaw_deg: 0}
shapes:
  - {type: room,     x: 0, y: 0, w: 6, h: 5}            # outer walls (center and size)
  - {type: box,      x: 2.6, y: 1.2, w: 0.3, h: 0.8}    # box (rotate with yaw_deg)
  - {type: wall,     x1: -1, y1: 2.5, x2: -1, y2: 0.9}  # line segment
  - {type: cylinder, x: 1.0, y: -1.3, r: 0.12}          # cylinder
```

Coordinates are in the `map` frame. When you change a world, export the Nav2 map again from the same world.

```bash
smabo-sim export-map smabo_sim/worlds/room.yaml -o ../smabo-ros/smabo_navigation/maps/sim_room
```

## Tests

```bash
.venv/bin/pytest
.venv/bin/ruff check .       # lint (rules in ruff.toml)
.venv/bin/mypy smabo_sim     # type check (settings in pyproject.toml)
```

## Versions and compatibility

Combine smabo repositories that speak the same protocol number; their version numbers need not match. The rule is in
[smabo-protocol's README](https://github.com/smabo-smartphone-robot/smabo-protocol/blob/main/README_en.md#versions-and-compatibility).
