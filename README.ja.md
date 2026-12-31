# smabo-sim

*[English](./README.md) / 日本語*

<p align="center">
  <img src="docs/images/hero.gif" alt="シミュレーターの中で走り、アームを動かし、話す smabo" width="880"><br>
  <b>実機がなくても、smabo を走らせ、腕を動かし、話させられる</b>
</p>

> **smabo（スマボ）** は、手のひらサイズのスマホロボット（スマートフォンロボット）です。手持ちのスマホが顔とセンサーになり、工具なしでブロックのように組み立てられます。
> このリポジトリは smabo のシミュレータ（マイコンの代わりに動く）です。使い方は [公式サイト](https://smabo-smartphone-robot.github.io/ja/)、ほかのリポジトリは [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot) を見てください。
>
> *smabo is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together without tools. This repository is the simulator that stands in for smabo-mcu. Guides: [smabo-smartphone-robot.github.io](https://smabo-smartphone-robot.github.io/ja/)*

smabo-mcu をそのまま置き換えるシミュレータです。マイコンと**同じプロトコルで、同じ相手**とやり取りするので、サーバー（smabo-app）と smabo-web は何も変えずに使えます。

## 動いている様子

| **走行** | **LiDAR** |
|---|---|
| ![走行](docs/images/drive.gif)<br/>DC モーターと車輪の摩擦を計算して走る（`mobile`・`encmobile`・`nav`） | ![LiDAR](docs/images/lidar.gif)<br/>赤い点が、LD06 の光線が当たった所（`nav`） |
| **ロボットアーム** | **首振り** |
| ![ロボットアーム](docs/images/arm.gif)<br/>SG90 のトルク上限つきの位置制御（`arm`） | ![首振り](docs/images/neck.gif)<br/>首振り台のサーボ `head_pan`・`head_tilt`（`neck`） |
| **ハンド** | **顔と発話** |
| ![ハンド](docs/images/hand.gif)<br/>両手のサーボ `left_hand`・`right_hand`（`hand`） | ![顔と発話](docs/images/face.gif)<br/>スマホの画面に、表情・まばたき・吹き出しを描く（全モデル） |
| **前面カメラ** | **地図作成（smabo-ros）** |
| ![前面カメラ](docs/images/camera.gif)<br/>スマホの前面カメラの映像。画像処理のターゲットも写る（全モデル） | ![地図作成（smabo-ros）](https://raw.githubusercontent.com/smabo-smartphone-robot/smabo-ros/main/docs/images/slam.gif)<br/>smabo-ros をつなぐと、SLAM・ナビゲーション・動作計画も試せる |

MuJoCo エンジンの `/view`・`/phone` を録画したものです（LiDAR と地図作成は早送り）。

## 全体の中での位置

```mermaid
flowchart LR
  web["🖥️ smabo-web"]
  subgraph sim["smabo-sim（PC）"]
    fw["マイコンの代わり<br/>REST :80"]
    ph["スマホの代わり（顔・IMU・GPS・カメラ）<br/>REST :8081"]
    view["シミュレータの画面 :8090<br/>/view・/phone"]
  end
  server["サーバー :9090<br/>smabo-app、または PC で動かす smabo_server"]
  fw <-->|"WebSocket<br/>↑ /odom・joint_states（サーボ・車輪）・scan・pong<br/>↓ /cmd_vel・/joint_trajectory・/ping"| server
  ph <-->|"WebSocket<br/>↑ /imu/data・gps/fix …<br/>↓ /robot_face/expression・/robot_face/look_at・/speech/say"| server
  web <-->|WebSocket| server
  web -->|"REST /config /mode"| fw
  classDef here fill:#fde7c8,stroke:#d9822b,stroke-width:3px,color:#222
  class sim here
```

Ubuntu・Windows・macOS で動きます（Python 3.10 以上）。ROS は不要です。前面ホルダーのスマホ（smabo-app）の顔・IMU・カメラも再現します（下の「スマホ」）。

## 使い方

まず、つなぐ先のサーバーを PC で動かします。サーバーは smabo-app の中にあるもの（`packages/smabo_server`）と同じで、smabo-web も配ります。

```bash
cd ../smabo-app/packages/smabo_server
dart run smabo_server --port 9090 --web ../../assets/web/smabo-web.zip
```

次に、シミュレータを起動します。

```bash
python3 -m venv .venv
.venv/bin/pip install -e '.[dev]'          # Windows: .venv\Scripts\pip install -e ".[dev]"
.venv/bin/smabo-sim                        # ws://localhost:9090 のサーバーへ接続
```

ブラウザで `http://localhost:9090/` を開くと smabo-web が出ます。マイコンの設定（REST）の番号は、シミュレータがつないだときに知らせるので、入力は要りません。

- スマホの部分も本物の smabo-app で試すときは、smabo_server の代わりに smabo-app のサーバーにつなぎます（iOS シミュレータでも可）。`--no-phone` を付け、スマホの場所を `--host` / `--port` で指定します。
- ナビゲーションや動作計画を試すときは、smabo-ros をサーバーにつなぎます（`server_url:=ws://localhost:9090`、Docker では `ws://host.docker.internal:9090`）。シミュレータのワールドと同じ地図を渡すと、すぐにナビゲーションできます。smabo-ros は、台車と LD19 があるロボットの構成 `SMABO_ROBOT=mobile`（`mount: dg01d_e`）で起動します。

```bash
cd ../smabo-ros
SMABO_ROBOT=mobile SMABO_SERVER_URL=ws://host.docker.internal:9090 \
  SMABO_MAP=/opt/smabo_ws/src/smabo-ros/smabo_navigation/maps/sim_room.yaml docker compose up
```

`SMABO_MAP` を付けずに起動した場合は、smabo-ros の操作画面の「Navigation」タブで「Start Navigation」を押すと同じ状態になります。

ポートは実機と同じ構成です。

| ポート | 中身 | 実機 |
|---|---|---|
| 80（`--http-port`） | REST の設定 API（`GET/POST /config`・`POST /mode`・`GET /status`）だけ | マイコンと同じ |
| 8081（`--phone-port`） | スマホの設定 REST API（`GET/POST /config`） | smabo-app と同じ |
| 8090（`--view-port`） | シミュレータだけの画面：3D 表示 `/view`、スマホの画面とカメラ `/phone` | なし |

80 番を開けないとき（Linux で root でない、ほかのプログラムが使っている）は、自動で 8080 にします。どちらの番号になっても `/hello` で知らせるので、smabo-web の設定は要りません。

### MuJoCo（物理演算と 3D ビューアー）

```bash
.venv/bin/pip install -e '.[mujoco,webrtc]'
.venv/bin/mjpython -m smabo_sim --engine mujoco --viewer   # macOS（ビューアーは mjpython が必要）
.venv/bin/smabo-sim --engine mujoco --viewer               # Ubuntu / Windows
```

- ロボットの見た目は smabo-ros の `smabo_description` のメッシュを使います（隣にチェックアウトしてあれば自動で見つけます。別の場所なら `sim.description` か環境変数 `SMABO_DESCRIPTION`）。見つからないときは単純な形で描きます。
- 車輪は DC モーターの特性（止まっているときに最大トルク、全開で最高速度）で回り、床との摩擦で進みます。壁を押すと空転して、エンコーダーが数え続けます。
- キャスターは摩擦のない球、アームは SG90 のトルク上限つきの位置制御サーボです。アームは棚や床に当たると止まります。
- LiDAR は laser の位置から 360 本の光線を障害物に飛ばします。ビューアーでは、当たった点を赤い点で表示します。
- マイコンの設定の `sensors`（自分で足した距離センサー）も、位置・向き・`max_range`・`fov_deg` のとおりに測って `/range` で送ります。ドライバーのファイルは要りません（`driver` は空でない名前なら何でもよい）。高さは `z`（m、既定 0.05）で変えられます。
- ビューアーを閉じるとシミュレータも終了します。

### ブラウザで見る（ウィンドウなし）

`--viewer` を付けずに MuJoCo で起動し、ブラウザで `http://localhost:8090/view` を開きます（`http://localhost:8090/` でも同じ）。

```bash
.venv/bin/python -m smabo_sim --engine mujoco      # macOS でも mjpython は不要
```

- MuJoCo が画面に出さずに描いた映像を MJPEG で流します。ページを開いている間だけ描画します（複数のブラウザで開いても描画は 1 回分）。
- ドラッグで回転、Shift＋ドラッグか右ドラッグで移動、ホイールでズームです。上段のボタンでロボットのモデルを切り替えられます（下の「ロードマップごとのモデル」）。「ロボットを追う」「真上」「視点リセット」「LiDAR点」のボタンがあります。視点はページを開いている全員で共有です。
- 左上にロボットの実際の位置（シミュレータ内の真値）を出します。
- 別の PC やスマホからは `http://<シミュレータのPCのIP>:8090/view` で見られます。
- 解像度とフレームレートは `view.width` / `view.height`（既定 960×600）、`view.fps`（既定 15）、画質は `view.jpeg_quality`（既定 80）です。
- `kinematic` エンジンでは描くものがないので、ページにその旨を表示します。

### ロードマップごとのモデル

ロボットの構成を、ロードマップの段階に合わせて選べます。起動時は `--model`、起動後は `/view` ページの「モデル」のボタン（または `POST /view/model {"name": "hand"}`）で切り替えます。

```bash
.venv/bin/python -m smabo_sim --engine mujoco --model hand
```

![8 つのモデル](docs/images/models.jpg)

| モデル | ロードマップ | 構成 | マイコンのモード |
|---|---|---|---|
| `phone` | （ベースの前） | スマホだけ（小さなスタンドに立てる） | なし |
| `base` | app・web・顔・スマホセンサ・音声処理・画像処理・ベースパーツ・mcu | ベース＋スマホ（床に置く） | なし |
| `hand` | ハンド | ベース＋両手（`left_hand` / `right_hand`）＋ブレッドボード | servos |
| `neck` | 首振り | パン・チルトの首振り台（`head_pan`・`head_tilt`、MG996R）の上にベース＋ブレッドボード | servos |
| `mobile` | 移動ロボット | TT モーター台車＋ブレッドボード、エンコーダなし | dc_drive |
| `encmobile` | エンコーダ付 | 台車＋エンコーダ | encoder_drive |
| `arm` | ロボットアーム・動作計画 | ベース＋アーム（`arm_joint_1`〜`4`） | servos |
| `nav`（既定） | ナビゲーション・smabo-ros | 台車＋エンコーダ＋LiDAR | encoder_drive, lidar |

- 構成は smabo_description の xacro 引数（`arm` / `hand` / `breadboard` / `mount`）と同じ組み合わせで、関節名と軸も同じです。
- モデルを選ぶと、`sim.model` とマイコンの `modes` をその構成に合わせ、その構成にあるサーボだけを有効にします（実機でその段階に設定する内容と同じ）。サーバーには新しい config を送り、smabo-web には通知が出ます。
- 台車のないモデルは床（首振りは台）に固定で、走行の指令では動きません。LiDAR のないモデルは `/scan` を出しません。
- 切り替えるとロボットはスタート位置に戻り、シミュレーターが送るオドメトリ（`/odom`）も 0 から数え直します。
- `--viewer` を開いているときは切り替えられません（`--model` で起動し直すか、ブラウザの `/view` を使ってください）。
- 一覧は `GET /view/models` で取れます。モデルの定義は `smabo_sim/models.py` です。

### 画像処理のターゲット

MuJoCo のワールドには、画像処理の 4 つのモード（aruco / qr / face / color）で見つかるターゲットが、スタート位置の 0.9 m 前に並んでいます。スマホの前面カメラの映像（`/phone` ページ、smabo-web のカメラ表示）で見られます。

| ターゲット | モード | 中身 |
|---|---|---|
| `face` | face | 絵の顔（OpenCV の Haar で検出される） |
| `aruco_0` | aruco | ArUco マーカー（DICT_4X4_50、ID 0） |
| `qr` | qr | 「smabo」と読める QR コード |
| `red_ball` | color（red） | 赤いボール |

- 画像処理は smabo-app がスマホの中で行うもので、シミュレータのスマホは再現しません（smabo-web の Vision タブの検出結果は出ません）。
- `/view` の「ターゲットを揺らす」のボタンで、ターゲットを左右に動かせます。
- ターゲットは障害物ではありません（LiDAR には映らず、ロボットもすり抜けます）。
- 位置や揺れ方は `POST /view/targets/<name> {"x": 1.2, "y": 0, "sway": {"on": true, "amplitude": 0.2, "period": 6}}` で変えられます。一覧は `GET /view/targets` です。
- 別のワールドでは `targets:` に `image`（PNG）か `color`（色の名前か `[r, g, b]`、`shape: sphere | box`）で書きます（`smabo_sim/world.py` の説明を参照）。
- ArUco・QR・顔の画像は `scripts/make_vision_targets.py` で作り直せます（OpenCV が必要）。sim 自体は PNG を読むだけなので OpenCV は不要です。
- ターゲットは MuJoCo だけで表示されます（`kinematic` にはカメラがありません）。

### スマホ（smabo-app の部分）

smabo-sim はマイコンだけでなく、前面ホルダーに挿したスマホ（smabo-app）も再現します。smabo-app が自分の中のサーバーにクライアントとしてつながるのと同じく、PC のサーバー（smabo_server）に別のクライアントとしてつながります。

| smabo-app | smabo-sim |
|---|---|
| `/robot_face/expression`・`/robot_face/look_at`・`/speech/say` を受けて顔を描く | 同じトピックを受けて、MuJoCo の世界のスマホ画面に顔を描く。表情は名前で選ぶ（`/robot_face/expression` は String、大文字小文字は区別しない）。初期はアプリのテンプレート 8 種、視線の追従・まばたき・吹き出しもアプリと同じ計算 |
| `/imu/data` を 100 Hz で送る | 同じ形式・同じ相補フィルタで送る。値はスマホの位置にある MuJoCo の加速度・ジャイロセンサー（端末の座標系） |
| カメラ映像を WebRTC で smabo-web に送る（`/webrtc/preview` → `/webrtc/preview/offer` → `/webrtc/preview/answer`）。外部のプログラムがつながっていて「映像」を外部に送る設定のときは、そちらにも送る（`/webrtc/offer` → `/webrtc/answer`） | 同じ手順で、MuJoCo の前面カメラの映像を送る。smabo-ros の `webrtc_camera_node` が `/camera/image_raw` にする。`http://localhost:8090/phone` でも見られる |
| `/gps/fix` を位置が変わるたびに送る | 同じ形式（`sensor_msgs/NavSatFix`、frame `gps`）で `phone.gps.rate`（既定 1 Hz）ごとに送る。ワールドの x を東、y を北として、`phone.gps.origin`（既定は東京駅）からの距離を緯度経度に直し、`phone.gps.accuracy`（既定 3 m）ぶんのノイズを加える。`phone.gps.enabled: false` で止まる |
| `/speech/say` を flutter_tts で読み上げる | ホストの音声合成で読み上げる（macOS は `say`、Linux は `espeak-ng`）。言語は `phone.tts.language`（既定 `ja-JP` → Kyoko）、声と速さは `phone.tts.voice`・`phone.tts.rate`。新しい発話は今の発話を止める（アプリと同じ）。`--mute` か `phone.tts.enabled: false` で吹き出しだけになる |
| 設定を REST（`GET/POST /config`、ポート 8081）で公開し、番号を `/hello` で、変わったことを `/phone/config` で知らせる | 同じ API・同じ形（smabo-web の Config タブの Phone 欄で編集）。IMU のオン/オフと周期、カメラのオン/オフ、映像を外部に送るか、文字と音声のどちらを外部に送るか、吹き出し、同じ文の読み上げを無視、読み上げのオン/オフ、表情がその場で効く。ウェイクワード・認識言語・顔の自動非表示・画像処理の結果を外部に送るかは値を持つだけ |
| 表情を REST（`/face/schema`・`/face/expressions`・`/face/preview.png`）で編集できる | 同じ API・同じスキーマ（`smabo_sim/phone/expressions.py`。smabo-app の `test/face_schema.json` と一致することをテストで確認）。大きさ・回転・まぶたの傾き・ハイライトの有無も描く。プレビューは sim の描画で PNG にしたもの。編集した表情は `phone.face.expressions` に入り、`--save` で保存される |
| ウェイクワードのあと発話をスマホで認識し、文字を `/speech_to_text` で送る。音声を外部に送る設定のときは、録音した 16 kHz の WAV を `/speech/audio` で送る（文字起こしは外部のプログラム） | `/phone` ページか `POST /phone/speech {"text": "..."}` で入力した文を、認識した文字として `/speech_to_text` で送る。`{"listen": true}` でホストのマイクから録音したもの（アプリと同じく無音 1.5 秒で終了、`pip install -e '.[voice]'` が必要）と、`audio/wav` で送った WAV は `/speech/audio` で送る。ウェイクワードの検出は再現しない |

- スマホの位置は CAD に合わせています。本体前面のホルダー（11 mm の溝）に横向きで挿し、画面は前向きです。
- 前面カメラはスマホの上端にあります。どちら側かは `phone.camera_side`（`robot_left`（既定）か `robot_right`）で指定します。IMU の軸もこれで決まります（z は画面の外向き、y はカメラ側）。
- カメラの画角は `phone.camera.hfov_deg`（既定 60°）、解像度は `phone.camera.width` と `phone.camera.height` で決まります。
- 顔は `kinematic` でも動きます（`/phone/screen.png`）。スマホの画面と前面カメラの表示は MuJoCo だけです。
- 本物の smabo-app も同時につなぐときは `--no-phone` を付けてください。
- カメラ映像の送信には aiortc が必要です（`pip install -e '.[webrtc]'`）。ないときは送信せず、`/phone` ページでの表示だけになります。送るフレームレートは `phone.camera.fps`（既定 10）です。`phone.camera.stream: false`（設定の「カメラ」）で送信を止められます。外部のプログラムへは `phone.camera.send_video: true`（設定の「映像」）のときだけ送ります。
- 外部のプログラムへの映像は、**接続が切れたとき**は 1 秒後に、answer が 10 秒返らないとき（受け手の再起動中など）は 10 秒後に、自動で offer し直します。smabo-ros の docker-compose は Docker Desktop の VM↔Mac 直結ネットワーク（`SMABO_ICE_PREFER=192.168.64.0/24`）を優先する設定にしています。
- smabo-app で編集した表情や画像はスマホの中にしかないので、シミュレータでは初期テンプレートを使います。知らない番号は 1（Normal）になります（アプリと同じ）。

### おもなオプション

| オプション | 内容 |
|---|---|
| `--host` / `--port` | サーバー（smabo-app、または PC の smabo_server）の場所（既定 `localhost:9090`） |
| `--config my.json` | マイコンの `config.json` と同じ形式の設定を重ねる。実機の寸法やサーボ設定をそのまま使える |
| `--save` | REST で変えた設定を `--config` のファイルに書き戻す（マイコンのフラッシュ保存と同じ） |
| `--world w.yaml` | ワールド（既定は同梱の `smabo_sim/worlds/room.yaml`） |
| `--http-port` | REST API のポート（既定 80、マイコンと同じ。開けないときは 8080） |
| `--view-port` | シミュレータだけの画面（`/view`・`/phone`）のポート（既定 8090） |
| `--engine` | `kinematic`（既定）または `mujoco` |
| `--model` | ロボットの構成（ロードマップの段階、既定 `nav`）。上の「ロードマップごとのモデル」を参照 |
| `--viewer` | MuJoCo の 3D ビューアーを開く（`--engine mujoco` が必要）。ブラウザで見るだけなら不要（`/view`） |
| `--no-phone` | スマホ（顔・IMU・GPS・カメラ・音声）を再現しない |
| `--mute` | `/speech/say` を読み上げない（吹き出しだけ） |
| `--seed` | センサーノイズの乱数シード |

## 構成

| 層 | ファイル | 役割 |
|---|---|---|
| ファームウェア | `firmware.py`, `robot.py`, `robot_info.py`, `http_api.py`, `link.py` | マイコンの処理を移植したもの。cmd_vel から左右の duty への変換（`dc_drive` の開ループは `dc.min_duty` の床上げ、`encoder_drive` はエンコーダで測った車輪速度による PI 速度制御。0.5 秒で止まるタイムアウトを含む）、サーボの軌道追従と速度制限、`servos.behavior: "random"` のランダム動作（`random_motion.py`、`servos.random_groups` のグループごとに実機と同じ計算で動かす）、モードによる有効・無効、送信周期、REST API（マイコンと同じエンドポイントだけ）、再接続。`/view`・`/phone` は別ポートの `build_sim_app` |
| エンジン | `engines/` | 実際に起きること。車輪の動き、エンコーダ、LiDAR。差し替え可能 |
| モデル | `models.py` | ロードマップの段階ごとの構成（どの部品があるか、マイコンのモード、有効なサーボ）。MJCF の組み立てとエンジンがこれを見る |
| 表示 | `view.py` | ブラウザ用の 3D 表示（`/view`）。MuJoCo の画面外描画を MJPEG で配信し、視点はドラッグで操作 |
| ワールド | `world.py`, `worlds/*.yaml`, `worlds/targets/*.png` | 壁や障害物の輪郭（LiDAR の光線計算と、Nav2 用地図の書き出しに使う）と、画像処理のターゲット |

エンジンは `kinematic`（運動学、既定）と `mujoco`（物理演算）の 2 つです。`kinematic` は次のとおりです。
- 車輪の速度は一次遅れ（`sim.motor_time_constant`）で目標に近づきます。
- 壁にぶつかると、台車は進まずに車輪だけが回ります。エンコーダは回転を数え続けるので、実機と同じように odom がずれます。
- LD06 は 360 本の光線をワールドに飛ばし、ノイズを加えて返します。反射がない方向は `null` にします（LD06 ドライバと同じ）。
- サーボは指令した角度にそのままなります（アームの干渉は扱いません）。

`mujoco` は `engines/mujoco_model.py`（URDF と同じ寸法・関節で MJCF を組み立てる）と `engines/mujoco_engine.py` です。ほかのエンジンも、`engines/base.py` の `Engine` を実装して `engines/__init__.py` に登録すれば追加できます。

### マイコンとの違い（意図的なもの）
- ヘッダーの時刻は、ホストの実時間を使います（マイコンは起動からのミリ秒）。
- ハードウェア設定（ピン、I2C、Wi-Fi）は保持しますが、効果はありません。変更すると notice を返します。
- 既定の設定は、すぐ使えるように変えてあります（サーバーは `localhost`、エンコーダ走行と LiDAR を有効）。設定の名前はマイコンと同じ `server.*` です。HTTP ポートはマイコンと同じ 80 ですが、開けない環境では 8080 にします。
- シミュレータだけの画面（`/view`・`/phone`）は REST とは別のポート（8090）にあります。REST のポートにはマイコンと同じエンドポイントしかありません。
- 80 番の `/config` にはマイコンの設定だけが入ります。シミュレータの設定（`sim.*`・`view.*`）とスマホの設定（`phone.*`）は出さず、POST されても無視して notice を返します。スマホの設定はスマホ側の REST（8081）で変えます。

## ワールドと地図

壁・箱・円柱には `height` も書けます（MuJoCo 用。既定は壁 0.5 m、箱 0.4 m、円柱 0.5 m）。

```yaml
name: room
start: {x: 0.0, y: 0.0, yaw_deg: 0}
shapes:
  - {type: room,     x: 0, y: 0, w: 6, h: 5}            # 外壁（中心と大きさ）
  - {type: box,      x: 2.6, y: 1.2, w: 0.3, h: 0.8}    # 箱（yaw_deg で回転）
  - {type: wall,     x1: -1, y1: 2.5, x2: -1, y2: 0.9}  # 線分
  - {type: cylinder, x: 1.0, y: -1.3, r: 0.12}          # 円柱
```

座標は `map` フレームです。ワールドを変えたら、同じワールドから Nav2 用の地図を書き出し直してください。

```bash
smabo-sim export-map smabo_sim/worlds/room.yaml -o ../smabo-ros/smabo_navigation/maps/sim_room
```

## テスト

```bash
.venv/bin/pytest
.venv/bin/ruff check .       # 書き方の検査（決まりは ruff.toml）
.venv/bin/mypy smabo_sim     # 型の検査（設定は pyproject.toml）
```

## バージョンと互換性

ほかの smabo リポジトリとは、プロトコル番号が同じものどうしで組み合わせます。版の番号がそろっている必要はありません。決まりは
[smabo-protocol の README](https://github.com/smabo-smartphone-robot/smabo-protocol/blob/main/README.ja.md#バージョンと互換性) にあります。
