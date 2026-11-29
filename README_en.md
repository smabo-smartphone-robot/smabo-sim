# smabo-sim

*English / [日本語](./README.md)*

> **smabo** is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together like blocks without tools.
> This repository is the simulator that stands in for the ESP32, so you can try smabo without the hardware. Guides: [smabo-smartphone-robot.github.io/en](https://smabo-smartphone-robot.github.io/en/). Other repositories: [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot).

A simulator that is a drop-in replacement for smabo-esp32. It talks **the same protocol to the same peers** as the ESP32, so smabo-brain(-ros) and smabo-web work without any changes.

```
smabo-web ──REST /config /mode──▶ smabo-sim (in place of the ESP32)
                                     │ WebSocket (rosbridge JSON)
                                     │  ↑ /esp32/wheel_vel, /esp32/joint_states, /esp32/scan, /esp32/pong
                                     │  ↓ /cmd_vel, /servo/command, /ping
                                     ▼
                              smabo-brain-ros (:9090) or smabo-brain (old relay /esp32)
```

It runs on Ubuntu, Windows and macOS (Python 3.10 or later). ROS is not needed. It also reproduces the phone in the front holder (smabo-app): its face, IMU and camera (see "The phone" below).

## Usage

```bash
python3 -m venv .venv
.venv/bin/pip install -e '.[dev]'          # Windows: .venv\Scripts\pip install -e ".[dev]"
.venv/bin/smabo-sim                        # connects to ws://localhost:9090 (smabo-brain or smabo-brain-ros)
```

Start brain-ros in navigation mode (`mode:=nav`) and give it the same map as the simulator's world. Navigation mode switches automatically to the robot setup with the drive base and an LD19 (`mount:=dg01d_e`).

```bash
cd ../smabo-brain-ros
docker compose run --rm smabo-ros ros2 launch smabo_bringup bringup.launch.py \
  mode:=nav map:=/opt/smabo_ws/src/smabo-brain-ros/smabo_navigation/maps/sim_room.yaml
```

If you start it without `mode:=nav`, pressing "Start Navigation" in smabo-web's "Navigation" tab gets you to the same state.

In smabo-web, set the brain address to `localhost:9090`. The ESP32 address (REST) is announced by the simulator on `/esp32/config_url`, so it becomes `http://localhost:80` automatically. The driving and servo tabs and the settings tab (REST) all reach the simulator through the brain (with smabo-brain-ros the settings tab connects to the simulator directly).

The ports are the same as on the real robot.

| Port | Contents | Real robot |
|---|---|---|
| 80 (`--http-port`) | Only the REST settings API (`GET/POST /config`, `POST /mode`) | Same as the ESP32 |
| 8081 (`--phone-port`) | The phone's settings REST API (`GET/POST /config`) | Same as smabo-app |
| 8090 (`--view-port`) | Simulator-only pages: the 3D view `/view`, the phone's screen and camera `/phone` | None |

If port 80 cannot be opened (not root on Linux, or another program uses it), 8080 is used instead. Either way the number is announced on `/esp32/config_url`, so smabo-web needs no setting.

### MuJoCo (physics and 3D viewer)

```bash
.venv/bin/pip install -e '.[mujoco,webrtc]'
.venv/bin/mjpython -m smabo_sim --engine mujoco --viewer   # macOS (the viewer needs mjpython)
.venv/bin/smabo-sim --engine mujoco --viewer               # Ubuntu / Windows
```

- The robot is drawn with the meshes of `smabo_description` in smabo-brain-ros (found automatically if it is checked out next to this repository; otherwise set `sim.description` or the environment variable `SMABO_DESCRIPTION`). Without them it is drawn with simple shapes.
- The wheels turn with the characteristics of a DC motor (maximum torque at standstill, top speed at full duty) and move the robot through friction with the floor. Pushing against a wall makes them spin in place while the encoders keep counting.
- The caster is a frictionless ball, and the arm uses position-controlled servos with the SG90's torque limit. The arm stops when it hits a shelf or the floor.
- The LiDAR casts 360 rays from the laser's position to the obstacles. The viewer shows the hit points as red dots.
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

| Model | Roadmap step | Setup | ESP32 modes |
|---|---|---|---|
| `phone` | (before the base) | The phone only (standing on a small stand) | none |
| `base` | brain, web, app, face, phone sensors, audio processing, image processing, base parts, esp32 | Base + phone (on the floor) | none |
| `hand` | Hand | Base + both hands (`left_hand` / `right_hand`) + breadboard | servos |
| `neck` | Head rotation | Base + breadboard on the pan stand (`head_pan`, MG996R) | servos |
| `mobile` | Mobile robot | TT motor drive base + breadboard, no encoders | dc_drive |
| `encmobile` | With encoders | Drive base + encoders | encoder_drive |
| `arm` | Robot arm, motion planning | Base + arm (`arm_joint_1` to `4`) | servos |
| `nav` | Navigation, brain-ros | Drive base + encoders + LiDAR | encoder_drive, lidar |
| `full` | (default) | Drive base + encoders + LiDAR + arm | servos, encoder_drive, lidar |

- The setups are the same combinations as the xacro arguments of smabo_description (`arm` / `hand` / `breadboard` / `mount`), with the same joint names and axes.
- Choosing a model sets `sim.model` and the ESP32's `modes` to match the setup and enables only the servos it has (the same settings you would make on the real robot at that step). A new config is sent to the brain, and smabo-web shows a notice.
- Models without a drive base are fixed to the floor (head rotation: to its stand) and do not move on driving commands. Models without a LiDAR do not publish `/scan`.
- Switching puts the robot back at the start position. smabo-brain's odometry continues counting from where it was, so restart the brain if the offset bothers you.
- You cannot switch while `--viewer` is open (restart with `--model`, or use `/view` in a browser).
- `GET /view/models` returns the list. The models are defined in `smabo_sim/models.py`.

### Trying image processing (smabo-web's Vision tab)

The MuJoCo world has targets for the four modes of the brain's image processing (aruco / qr / face / color), lined up 0.9 m in front of the start position. The phone's front camera video is sent to the brain over WebRTC, so you can check the Vision tab with the same steps as on the real robot.

| Target | Mode | What it is |
|---|---|---|
| `face` | face | A drawn face (detected by OpenCV's Haar cascade) |
| `aruco_0` | aruco | An ArUco marker (DICT_4X4_50, ID 0) |
| `qr` | qr | A QR code that reads "smabo" |
| `red_ball` | color (red) | A red ball |

1. Start the sim with `--engine mujoco`, with aiortc installed (`pip install -e '.[webrtc]'`). The brain also needs aiortc and OpenCV (smabo-brain's `requirements.txt`).
2. In smabo-web's Vision tab, turn on "Enabled", choose a Mode and press "Preview". The detection boxes are drawn over the video.
3. To try tracking (gaze, head rotation, driving), use the "sway targets" button on `/view` to move the targets left and right. Try head rotation with `--model neck` and driving with a model such as `--model encmobile`.

- The targets are not obstacles (the LiDAR does not see them and the robot passes through them).
- Change their position and sway with `POST /view/targets/<name> {"x": 1.2, "y": 0, "sway": {"on": true, "amplitude": 0.2, "period": 6}}`. `GET /view/targets` lists them.
- In another world, write them under `targets:` with `image` (PNG) or `color` (a color name or `[r, g, b]`, `shape: sphere | box`) (see the notes in `smabo_sim/world.py`).
- The ArUco, QR and face images can be regenerated with `scripts/make_vision_targets.py` (needs OpenCV; smabo-brain's venv works). The sim itself only reads the PNGs and does not need OpenCV.
- The targets appear only in MuJoCo (`kinematic` has no camera).

### The phone (the smabo-app part)

smabo-sim reproduces not only the ESP32 but also the phone in the front holder (smabo-app). Like smabo-app, it connects to the brain as a separate client.

| smabo-app | smabo-sim |
|---|---|
| Draws the face from `/expression`, `/look_at` and `/speech/say` | Receives the same topics and draws the face on the phone's screen in the MuJoCo world. Expressions are chosen by name (`/expression` is a String, case-insensitive). It starts with the app's 8 templates; gaze tracking, blinking and speech bubbles use the same calculations as the app |
| Sends `/app/imu/data` at 20 Hz | Sends the same format with the same complementary filter. The values come from MuJoCo accelerometer and gyro sensors at the phone's position (in the device's frame) |
| Sends the camera video to the brain over WebRTC | Sends the MuJoCo front camera's video with the same steps (`/app/webrtc/offer` → `/webrtc/answer`). brain-ros's `webrtc_camera` turns it into `/camera/image_raw`. It can also be seen at `http://localhost:8090/phone` |
| Sends `/app/gps/fix` whenever the position changes | Sends the same format (`sensor_msgs/NavSatFix`, frame `gps`) every `phone.gps.rate` (default 1 Hz). With the world's x as east and y as north, the distance from `phone.gps.origin` (default: Tokyo Station) becomes latitude and longitude, plus noise of `phone.gps.accuracy` (default 3 m). `phone.gps.enabled: false` stops it |
| Reads `/speech/say` aloud with flutter_tts | Reads it aloud with the host's speech synthesis (`say` on macOS, `espeak-ng` on Linux). The language is `phone.tts.language` (default `ja-JP` → Kyoko); voice and speed are `phone.tts.voice` and `phone.tts.rate`. A new utterance stops the current one (same as the app). `--mute` or `phone.tts.enabled: false` leaves only the speech bubble |
| Serves its settings over REST (`GET/POST /config`, port 8081) and announces them on `/app/phone/config_url` (every 5 s) and `/app/phone/config` (on every change) | Same API and shape (edit them in the Phone section of smabo-web's Config tab). IMU on/off and rate, camera streaming on/off, speech bubbles, ignoring repeated sentences, speech on/off and expressions take effect at once. Wake word, recognition language and auto-hiding the face are only stored |
| Expressions can be edited over REST (`/face/schema`, `/face/expressions`, `/face/preview.png`) | Same API and schema (`smabo_sim/phone/expressions.py`; a test checks it matches smabo-app's `test/face_schema.json`). It also draws size, rotation, eyelid tilt and highlights. The preview is a PNG rendered by the sim. Edited expressions go into `phone.face.expressions` and are saved with `--save` |
| After the wake word, records speech and sends a 16 kHz WAV on `/app/speech/audio` (the brain transcribes it) | Sends the same format. Speech comes three ways: text entered on the `/phone` page or with `POST /phone/speech {"text": "..."}`, synthesized (no microphone needed); recorded from the host's microphone with `{"listen": true}` (ends after 1.5 s of silence like the app; needs `pip install -e '.[voice]'`); or a WAV posted as `audio/wav`. Wake word detection is not reproduced; it records at once, as when you tap the face |

- The phone's position follows the CAD: it sits sideways in the holder on the front of the body (an 11 mm slot), screen facing forward.
- The front camera is at the phone's top edge. Which side is set with `phone.camera_side` (`robot_left` (default) or `robot_right`). This also sets the IMU axes (z out of the screen, y toward the camera).
- The camera's field of view is `phone.camera.hfov_deg` (default 60°, same as the brain's vision settings); the resolution is `phone.camera.width` and `phone.camera.height`.
- The face also works with `kinematic` (`/phone/screen.png`). The phone screen and front camera view are MuJoCo only.
- If you also connect a real smabo-app, add `--no-phone`.
- Sending camera video needs aiortc (`pip install -e '.[webrtc]'`). Without it nothing is sent, and the video is only shown on the `/phone` page. The frame rate sent is `phone.camera.fps` (default 10); the brain thins it further with vision's `capture_fps`. `phone.camera.stream: false` stops sending.
- **When the connection drops**, it offers again after 1 s; when the brain gives no answer for 10 s (for example while the brain restarts), after 10 s. The drops about every 30 s that used to happen on Docker Desktop came from brain-ros's event loop stalling for seconds while publishing images, so it could not answer ICE consent checks; this is fixed in brain-ros. docker-compose prefers Docker Desktop's direct VM↔Mac network (`SMABO_ICE_PREFER=192.168.64.0/24`).
- Expressions and images edited in smabo-app exist only on the phone, so the simulator uses the initial templates. Unknown numbers become 1 (Normal), as in the app.

### Main options

| Option | What it does |
|---|---|
| `--host` / `--port` | Where the brain is (default `localhost:9090`) |
| `--config my.json` | Overlays settings in the same format as the ESP32's `config.json`, so you can use your real robot's dimensions and servo settings |
| `--save` | Writes settings changed over REST back to the `--config` file (like the ESP32 saving to flash) |
| `--world w.yaml` | The world (default: the bundled `smabo_sim/worlds/room.yaml`) |
| `--http-port` | Port of the REST API (default 80, same as the ESP32; 8080 if it cannot be opened) |
| `--view-port` | Port of the simulator-only pages (`/view`, `/phone`) (default 8090) |
| `--engine` | `kinematic` (default) or `mujoco` |
| `--model` | The robot setup (roadmap step, default `full`). See "Models for each roadmap step" above |
| `--viewer` | Opens the MuJoCo 3D viewer (needs `--engine mujoco`). Not needed to view in a browser (`/view`) |
| `--no-phone` | Does not reproduce the phone (face, IMU, GPS, camera, speech) |
| `--mute` | Does not read `/speech/say` aloud (speech bubble only) |
| `--seed` | Random seed for sensor noise |
| `--invite` / `--phone-invite` | Invite codes for pairing with the brain (the ESP32 part / the phone part), created in smabo-web's "Devices" |
| `--credentials-dir` | Where the tokens received when pairing are saved (default `~/.smabo/sim`) |

### Pairing with the brain

By default smabo-brain has no pairing, and the simulator just connects. A brain started with `--pairing` accepts only paired clients. In that case the simulator's ESP32 and phone pair separately, as on the real robot.

1. In smabo-web's "Devices", press "Add ESP32" and "Add phone" to create invite codes
2. Start with `--invite ABCD-EFGH --phone-invite WXYZ-2345`. If it is already running, you can instead send `POST /config {"brain": {"invite": "ABCD-EFGH"}}` to each REST API (smabo-web sends this directly to devices that are not yet paired)
3. The tokens are saved in `~/.smabo/sim/esp32.json` and `app.json`, and it connects automatically from then on. If you remove it in smabo-web (or reset the brain with `--reset-pairing`), it drops the token when the brain next refuses it, and the REST API accepts invite codes again

After pairing, the REST APIs (80, 8081) refuse requests without the relay key the brain adds (`X-Smabo-Relay-Key`) with 401 and send no CORS headers. smabo-web's settings go through the brain's `/devices/…`. The simulator-only pages (`/view` and `/phone` on 8090) are unchanged.

## Structure

| Layer | Files | Role |
|---|---|---|
| Firmware | `firmware.py`, `robot.py`, `http_api.py`, `link.py`, `pairing.py` | A port of the ESP32's logic: converting cmd_vel to left/right duty (open loop in `dc_drive` with the `dc.min_duty` floor; in `encoder_drive`, PI speed control on the wheel speeds measured by the encoders; including the 0.5 s stop timeout), servo trajectory following and speed limits, random motion with `servos.behavior: "random"` (`random_motion.py`, moving each group in `servos.random_groups` with the same calculation as the real robot), enabling and disabling by mode, publish rates, the REST API (only the ESP32's endpoints), reconnecting. `/view` and `/phone` are `build_sim_app` on a separate port |
| Engine | `engines/` | What actually happens: wheel motion, encoders, LiDAR. Replaceable |
| Models | `models.py` | The setup for each roadmap step (which parts there are, the ESP32's modes, the enabled servos). The MJCF builder and the engines read it |
| View | `view.py` | The 3D view for browsers (`/view`). Streams MuJoCo's off-screen rendering as MJPEG; the view is controlled by dragging |
| World | `world.py`, `worlds/*.yaml`, `worlds/targets/*.png` | Outlines of walls and obstacles (used for LiDAR ray casting and for exporting the Nav2 map) and the image processing targets |

There are two engines: `kinematic` (kinematics, the default) and `mujoco` (physics). `kinematic` works like this:
- Wheel speeds approach their targets with a first-order lag (`sim.motor_time_constant`).
- When the base hits a wall, it does not move but the wheels keep turning. The encoders keep counting, so odom drifts as on the real robot.
- The LD06 casts 360 rays into the world and returns them with noise. Directions with no return are 0.0 (same as the LD06 driver).
- Servos go straight to the commanded angle (arm collisions are not handled).

`mujoco` is `engines/mujoco_model.py` (builds the MJCF with the same dimensions and joints as the URDF) and `engines/mujoco_engine.py`. Other engines can be added by implementing `Engine` in `engines/base.py` and registering it in `engines/__init__.py`.

### Differences from the ESP32 (intentional)
- Header timestamps use the host's real time (the ESP32 uses milliseconds since boot).
- Hardware settings (pins, I2C, Wi-Fi) are kept but have no effect. Changing them returns a notice.
- The default settings are changed so it works right away (brain at `localhost`, encoder driving and LiDAR on). The HTTP port is 80 like the ESP32, but 8080 where 80 cannot be opened.
- The simulator-only pages (`/view`, `/phone`) are on a separate port (8090) from REST. The REST port has only the ESP32's endpoints.
- `/config` on port 80 contains only the ESP32's settings. The simulator's settings (`sim.*`, `view.*`) and the phone's settings (`phone.*`) are not shown, and if POSTed they are ignored with a notice. Change the phone's settings through the phone's REST API (8081).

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
smabo-sim export-map smabo_sim/worlds/room.yaml -o ../smabo-brain-ros/smabo_navigation/maps/sim_room
```

## Tests

```bash
.venv/bin/pytest
```

## Versions and compatibility

Combine smabo repositories with the same minor number (`0.2.x`, etc.). The table is in
[smabo-brain's README](https://github.com/smabo-smartphone-robot/smabo-brain/blob/main/README_en.md#versions-and-compatibility).
